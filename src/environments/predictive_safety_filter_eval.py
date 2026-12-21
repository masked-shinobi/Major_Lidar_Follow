"""Frozen V1/V2 comparison. Episode definitions follow Lesson 14H."""
from contextlib import closing
from dataclasses import asdict
from itertools import combinations
import time
import json

import gymnasium as gym
import numpy as np
import pandas as pd

from . import randomized_generalization as h
from .randomized_generalization import (ROOT, HORIZON, LOW_SPEED, SHIELD, COMMON, TimedHybrid,
                                       MovingTargetFollowingEnvV4, target_path, DT)
from .predictive_safety_filter import PredictiveEnv, target_state

OLD = ROOT/"results/metrics/generalization_20261219_204827_d2ef3d5d"
DIAG = ROOT/"results/metrics/generalization_safety_analysis_20261219_205811_fe70a856"
POLICIES = ("ClassicalV1","HybridV1","ClassicalV2","HybridV2")
TOL = 1e-6


def archive():
    assert h.digest(OLD/"scenario_manifest.json") in (DIAG/"experimental_report.txt").read_text(encoding="utf8")
    return json.loads((OLD/"scenario_manifest.json").read_text())["scenes"]


def diagnostics():
    failures=set(pd.read_csv(DIAG/"failure_summary.csv").scenario)
    scenes=[s for s in archive() if s["scenario"] in failures]
    assert len(scenes)==9
    for s in scenes:
        assert h.digest(OLD/s["file"])==s["sha256"]
    return scenes


def signature(scene):
    return (tuple(scene["target"]),tuple(scene["follower"]),tuple(sorted(map(tuple,scene["obstacles"]))))


def independent(folder,design):
    old=archive()
    scenes=h.manifest(folder,design)
    keys={signature(s) for s in scenes}
    assert len(keys)==len(scenes) and keys.isdisjoint(map(signature,old))
    assert set(s["seed"] for s in scenes).isdisjoint(s["seed"] for s in old)
    return scenes


def frozen():
    config=json.loads((OLD/"config.json").read_text())
    assert config["shield"]==asdict(SHIELD) and config["reward"]==asdict(COMMON)
    path=h.FILES[h.HYBRID]
    assert h.digest(path)==config["models"][h.HYBRID]["sha256"]
    model=h.SAC.load(str(path),device="cpu")
    assert model.num_timesteps==80000 and model.observation_space.shape==(50,)
    return lambda obs:model.predict(obs,deterministic=True)[0]


FLAGS = ("collision", "target_collision", "follower_obstacle_collision", "target_obstacle_collision",
         "robot_to_robot_collision", "boundary_violation", "follower_boundary_violation",
         "target_boundary_violation", "target_lost")

def position(info):
    x, y = np.ravel(info["follower_state"])[:2]
    tx, ty = np.ravel(info["target_state"])[:2]
    return dict(x=x, y=y, tx=tx, ty=ty, distance=info["distance"],
                obstacle=info["obstacle_clearance"], boundary=info["boundary_clearance"])

class Stopwatch(gym.Wrapper):
    """Timestamp immediately before simulation, excluding physics and next observation."""
    def step(self,action):
        self.entered=time.perf_counter_ns()
        return self.env.step(action)


def rollout(label, action_fn, path, scene, forecast, limit=HORIZON):
    identity = dict(policy=label, **{k:scene[k] for k in ("scenario","category","seed")})
    v2 = label.endswith("V2")
    direct = MovingTargetFollowingEnvV4(world_path=str(path), render_mode=None,
                                           max_episode_steps=HORIZON, reward_config=COMMON)
    with closing(direct):
        clock = Stopwatch(direct)
        env = PredictiveEnv(clock,forecast) if v2 else TimedHybrid(clock,SHIELD)
        obs, info = env.reset(seed=scene["seed"])
        records = [dict(**identity, step=0, **position(info))]
        prev_v = prev_w = 0.0
        for step in range(1, limit+1):
            assert env.observation_space.contains(obs)
            nominal_us = getattr(env,"nominal_us",0.0)
            start = time.perf_counter_ns()
            action = np.asarray(action_fn(obs), dtype=np.float32)
            infer = (time.perf_counter_ns()-start)/1000 + nominal_us
            assert env.action_space.contains(action)
            pos,vel = target_state(obs)
            entry=time.perf_counter_ns()
            obs, r, term, trunc, info = env.step(action)
            gate_us=(clock.entered-entry)/1000
            elapsed = (time.perf_counter_ns()-start)/1000
            assert np.isfinite(r) and np.isclose(r, sum(info["reward_terms"].values()))
            assert env.observation_space.contains(obs)
            v, w = info["commanded_linear_velocity"], info["commanded_angular_velocity"]
            records.append(dict(**identity, step=step, **position(info), reward=r,
                                v_cmd=v, w_cmd=w, dv=abs(v-prev_v), dw=abs(w-prev_w),
                                v=info["measured_linear_velocity"], w=info["measured_angular_velocity"]))
            rec = records[-1]
            rec["inference_us"] = infer
            rec["step_us"] = elapsed
            rec.update(gate_us=gate_us,actual_gap=info["distance"]-.45,
                       evasive=info.get("evasive",False), unresolved=info.get("unresolved",np.nan),
                       target_rejection="moving_target" in info["intervention_reason"],
                       nominal_target_rejection="moving_target" in info["nominal_rejection"])
            # Independent one-step shadow estimate for V1, never fed to a policy.
            rec["forecast_next"]=info.get("forecast_next",np.linalg.norm(pos+vel*DT-[v*DT,0])-.45)
            rec["prediction_error"]=rec["forecast_next"]-rec["actual_gap"]
            if v2:
                for k in ("forecast_min","candidate_min","nominal_min","target_slack","stop_rejection","filter_us"):
                    rec[k]=info[k]
            for key in ("candidate_command","nominal_command","executed_command","proposed_residual","applied_residual"):
                rec[key+"_v"],rec[key+"_w"] = info[key]
            rec.update(mode=info["mode"],reason=info["intervention_reason"],
                       nominal_rejection=info["nominal_rejection"],
                       proposed_norm=np.linalg.norm(info["proposed_residual"]),
                       applied_v_abs=abs(info["applied_residual"][0]),
                       applied_w_abs=abs(info["applied_residual"][1]))
            prev_v, prev_w = v, w
            if term or trunc:
                break
        flags = {key: bool(info[key]) for key in FLAGS}
        reason = info["termination_reason"]
    trace = pd.DataFrame(records)
    d = trace.iloc[1:]
    error = (d.distance-1.0).abs()
    unsafe = any(flags.values())
    if limit == HORIZON:
        assert (term or trunc) and bool(term) == unsafe and not (term and trunc)
    row = dict(**identity, steps=len(d), **flags, unsafe=unsafe, reason=reason,
               completed=bool(trunc and not unsafe and len(d) == HORIZON),
               following_pct=100*(error <= COMMON.following_tolerance).mean(), mae=error.mean(),
               min_obstacle=trace.obstacle.min() if trace.obstacle.notna().any() else np.nan,
               min_boundary=trace.boundary.min(), mean_dw=d.dw.mean(), mean_dv=d.dv.mean(),
               mean_abs_w=d.w.abs().mean(), mean_v=d.v.mean(), mean_abs_w_cmd=d.w_cmd.abs().mean(),
               mean_v_cmd=d.v_cmd.mean(), low_translation_pct=100*(d.v.abs() <= LOW_SPEED).mean(),
               common_reward=d.reward.sum(), discounted_return=np.dot(
                   0.99 ** np.arange(len(d)), d.reward.to_numpy()))
    row["step_us"] = d.step_us.mean()
    for key in ("interventions","classical_fallbacks","emergency_stops"):
        row[key] = info[key]
        row[key+"_pct"] = 100*info[key]/len(d)
    for key in ("proposed_norm","applied_v_abs","applied_w_abs"):
        row[key] = d[key].mean()
    row.update(inference_us=d.inference_us.mean(),
               physical_collision=flags["collision"] or flags["target_collision"],
               horizon_following_pct=row["following_pct"]*len(d)/HORIZON)
    if "target" in scene:
        np.testing.assert_allclose(trace.loc[0,["x","y"]].to_numpy(float),scene["follower"][:2],atol=1e-6)
        expected = target_path(scene["target"])[:len(trace)]
        # Terminal contact can alter the final position.
        stop = -1 if row["physical_collision"] else None
        np.testing.assert_allclose(trace[["tx","ty"]].to_numpy()[:stop],expected[:stop],atol=1e-5)
    row.update(min_target_gap=min(trace.distance)-.45, gate_us=d.gate_us.mean(),
               evasions=int(d.evasive.sum()), evasive_pct=100*d.evasive.mean(),
               moving_rejections=int(d.target_rejection.sum()) if v2 else np.nan,
               unresolved_count=int(d.unresolved.sum()) if v2 else np.nan,
               min_predicted=d.forecast_min.min() if v2 else np.nan,
               prediction_mae=d.prediction_error.abs().mean(),
               predicted_next_mean=d.forecast_next.mean(), actual_gap_mean=d.actual_gap.mean(),
               filter_us=d.filter_us.mean() if v2 else np.nan)
    return row, trace




METRICS = ["following_pct","mae","completed","physical_collision","boundary_violation","target_lost",
           "steps","horizon_following_pct","min_obstacle","min_boundary","mean_dv","mean_dw",
           "mean_v","mean_abs_w","low_translation_pct","common_reward","discounted_return",
           "interventions_pct","classical_fallbacks_pct","emergency_stops_pct","proposed_norm",
           "applied_v_abs","applied_w_abs","inference_us","step_us"]


METRICS += ["min_target_gap","gate_us","evasions","evasive_pct","moving_rejections","unresolved_count",
            "min_predicted","prediction_mae","predicted_next_mean","actual_gap_mean","filter_us"]


def analyze(e,seed=149988,draws=5000):
    """Stratified resampling of intact paired scenarios, conditional on frozen policies."""
    if (e.duplicated(["scenario","policy"]).any() or set(e.policy)!=set(POLICIES)
            or not e.groupby("scenario").size().eq(4).all()
            or not e.groupby("scenario").category.nunique().eq(1).all()):
        raise ValueError("Each scenario requires exactly four paired policies")
    rng = np.random.default_rng(seed)
    summaries,pairs,decisions = [],[],{}
    for category,g in [("overall",e),*e.groupby("category")]:
        for label,frame in g.groupby("policy"):
            item = dict(category=category,policy=label,n=len(frame),
                        failures=int((~frame.completed).sum()),
                        worst_obstacle=frame.min_obstacle.min(),worst_boundary=frame.min_boundary.min())
            for key in METRICS:
                a = frame[key].dropna().astype(float)
                item[key] = a.mean()
                item[key+"_sd"] = a.std()
            summaries.append(item)
        index = g[["scenario","category"]].drop_duplicates().sort_values("scenario").reset_index(drop=True)
        groups = index.groupby("category").indices.values()
        samples = np.hstack([rng.choice(ix,(draws,len(ix))) for ix in groups])
        data = {k:v.set_index("scenario").loc[index.scenario] for k,v in g.groupby("policy")}
        for left,right in combinations(reversed(POLICIES),2):
            for metric in METRICS:
                diff = (data[left][metric].astype(float)-data[right][metric].astype(float)).to_numpy()
                if not np.isfinite(diff).any():
                    continue
                values = diff[samples]
                counts = np.isfinite(values).sum(axis=1)
                means = np.nansum(values,axis=1)[counts>0]/counts[counts>0]
                lo,hi = np.percentile(means,[2.5,97.5])
                d = diff[np.isfinite(diff)]
                pairs.append(dict(category=category,left=left,right=right,metric=metric,n=len(d),
                                  mean=d.mean(),sd=d.std(ddof=1) if len(d)>1 else np.nan,
                                  lower=lo,upper=hi))
        v2 = data["HybridV2"]
        def delta(metric,ref):
            return float((v2[metric]-data[ref][metric]).mean())
        df,dm = delta("following_pct","ClassicalV2"),delta("mae","ClassicalV2")
        checks = dict(no_collision=not v2.physical_collision.any(),
                      no_boundary=not v2.boundary_violation.any(),
                      completion=bool(v2.completed.sum()>=data["ClassicalV2"].completed.sum()),
                      tracking=df>=-TOL and dm<=TOL and (df>TOL or dm< -TOL))
        preservation=dict(following=delta("following_pct","HybridV1")>=-5-TOL,
                          mae=delta("mae","HybridV1")<=.05+TOL)
        decisions[category]=dict(primary=all(checks.values()),checks=checks,
            preservation=preservation,tracking_preserved=all(preservation.values()),
            failures=v2.index[~v2.completed].tolist())
    return pd.DataFrame(summaries),pd.DataFrame(pairs),decisions


def evaluate(scenes,folder,policy,forecast,limit=HORIZON):
    rows,traces=[],[]
    for scene in scenes:
        path=folder/scene["file"]
        if h.digest(path)!=scene["sha256"]:
            raise ValueError(f"Scene changed: {path}")
        for label in POLICIES:
            fn=policy if label.startswith("Hybrid") else lambda obs:np.zeros(2,np.float32)
            row,t=rollout(label,fn,path,scene,forecast,limit)
            rows.append(row)
            traces.append(t)
    return pd.DataFrame(rows),pd.concat(traces,ignore_index=True)


def fixed():
    return [dict(scenario=f"world_{k}",category="fixed",seed=42,file=str(p),sha256=h.digest(p))
            for k,p in h.WORLD_PATHS.items()]


def verify(e,fixed_world=False):
    path=h.PRIOR if fixed_world else OLD
    previous=pd.read_csv(path/"episodes.csv")
    if fixed_world:
        previous["scenario"]=previous.world.map(lambda x:f"world_{x}")
    for row in e[e.policy.str.endswith("V1")].itertuples():
        name=h.HYBRID if row.policy=="HybridV1" else "Shielded"
        ref=previous[(previous.policy==name)&(previous.scenario==row.scenario)].iloc[0]
        for metric in ("steps","following_pct","mae","common_reward","completed","unsafe"):
            np.testing.assert_allclose(float(getattr(row,metric)),float(ref[metric]),rtol=0,atol=TOL)
    v2=e[e.policy.str.endswith("V2")]
    return bool(len(e)==(12 if fixed_world else 36) and v2.completed.all() and not v2.unsafe.any())
