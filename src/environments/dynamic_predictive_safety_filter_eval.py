"""Lesson 15A paired replay. Rollout schema and stratified bootstrap adapted from Lesson 15."""
from contextlib import closing
from dataclasses import dataclass, asdict
from itertools import combinations
from pathlib import Path
from time import perf_counter_ns
import json

import numpy as np
import pandas as pd
import yaml

from . import predictive_safety_filter_eval as ev
from . import randomized_generalization as h
from .moving_target_following_env_v3 import MovingTargetFollowingEnvV3
from .moving_target_following_env_v4 import _V4Task
from .predictive_safety_filter import Prediction, PredictiveEnv, target_state

from .predictive_safety_filter_eval import (TOL, Stopwatch, FLAGS, position,
                                             SHIELD, COMMON, TimedHybrid, LOW_SPEED)

from . import dynamic_environment_evaluation as archive
from .dynamic_environment_evaluation import ScheduledV3, recovery, HORIZON, DT, N
from .dynamic_predictive_safety_filter import Forecast, DynamicEnv

POLICIES=("ClassicalV2","HybridV2","ClassicalV3","HybridV3")
OLD=h.ROOT/"results/metrics/dynamic_environment_evaluation_20261219_213222_7a499ec0"
DESIGN=archive.Design(seed_a=1511000,seed_b=1512000)


def rollout(label, action_fn, path, scene, forecast, limit=HORIZON):
    identity = dict(policy=label, **{k:scene[k] for k in ("scenario","category","seed","phase")})
    v2 = label.endswith("V2")
    with closing(ScheduledV3(path,scene)) as child:
        direct=_V4Task(child,COMMON)
        clock = Stopwatch(direct)
        env = PredictiveEnv(clock,forecast) if v2 else DynamicEnv(clock)
        obs, info = env.reset(seed=scene["seed"])
        records = [dict(**identity, step=0, **position(info))]
        prev_v = prev_w = 0.0
        for step in range(1, limit+1):
            assert env.observation_space.contains(obs)
            nominal_us = getattr(env,"nominal_us",0.0)
            start = perf_counter_ns()
            action = np.asarray(action_fn(obs), dtype=np.float32)
            infer = (perf_counter_ns()-start)/1000 + nominal_us
            assert env.action_space.contains(action)
            scan=obs[:36].copy()
            entry=perf_counter_ns()
            obs, r, term, trunc, info = env.step(action)
            gate_us=(clock.entered-entry)/1000
            elapsed = (perf_counter_ns()-start)/1000
            assert np.isfinite(r) and np.isclose(r, sum(info["reward_terms"].values()))
            assert env.observation_space.contains(obs)
            v, w = info["commanded_linear_velocity"], info["commanded_angular_velocity"]
            records.append(dict(**identity, step=step, **position(info), reward=r,
                                v_cmd=v, w_cmd=w, dv=abs(v-prev_v), dw=abs(w-prev_w),
                                v=info["measured_linear_velocity"], w=info["measured_angular_velocity"]))
            rec = records[-1]
            rec.update({k:v for k,v in info.items() if k.startswith("obs") and k.endswith(("_x","_y"))})
            rec.update(target_v=scene["commands"][step-1][0],target_w=scene["commands"][step-1][1],
                       event=scene["events"].get(str(step),""),bearing=info["bearing"],
                       follower_heading=info["follower_state"][2],target_heading=info["target_state"][2],
                       target_contact=info["target_contact"],dynamic_collision=info["dynamic_collision"],
                       static_collision=info["static_collision"],boundary_violation=info["boundary_violation"],
                       target_lost=info["target_lost"],termination_reason=info["termination_reason"])
            rec["inference_us"] = infer
            rec["step_us"] = elapsed
            rec.update(gate_us=gate_us,actual_gap=info["distance"]-.45,
                       evasive=info.get("evasive",False), unresolved=info.get("unresolved",np.nan),
                       target_rejection="moving_target" in info["intervention_reason"],
                       nominal_target_rejection="moving_target" in info["nominal_rejection"])
            rec["forecast_next"]=info["forecast_next"]
            rec["prediction_error"]=rec["forecast_next"]-rec["actual_gap"]
            for k in ("forecast_min","candidate_min","nominal_min","target_slack","stop_rejection","filter_us"):
                rec[k]=info[k]
            for key in ("track_count","turn_estimate","uncertain_tracks","obstacle_slack",
                        "candidate_obstacle_slack","max_speed_estimate"):
                rec[key]=info.get(key,np.nan)
            rec["partners"]=str(info["follower_collision_partner_ids"])
            rec["beam_hits"]=int((scan<1).sum())
            rec["ranges_m"]=json.dumps((scan*6).round(5).tolist())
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
    row.update(min_target_gap=min(trace.distance)-.45, gate_us=d.gate_us.mean(),
               evasions=int(d.evasive.sum()), evasive_pct=100*d.evasive.mean(),
               moving_rejections=int(d.target_rejection.sum()),
               unresolved_count=int(d.unresolved.sum()),
               min_predicted=d.forecast_min.min(),
               prediction_mae=d.prediction_error.abs().mean(),
               predicted_next_mean=d.forecast_next.mean(), actual_gap_mean=d.actual_gap.mean(),
               filter_us=d.filter_us.mean())
    changes=[dict(**identity,**item) for item in recovery(scene,trace)]
    times=[item["recovery_s"] for item in changes if item["status"]=="recovered"]
    reached=sum(item["status"]!="not_reached" for item in changes)
    row.update(target_contact=info["target_contact"],static_collision=info["static_collision"],
               dynamic_collision=info["dynamic_collision"],events_reached=reached,
               recovered=len(times),recovery_s=np.mean(times) if times else np.nan,
               recovery_rate=len(times)/reached if reached else np.nan)
    assert row["physical_collision"]==any(row[k] for k in ("target_contact","dynamic_collision","static_collision"))
    return row,trace,changes






METRICS=ev.METRICS+["target_contact","static_collision","dynamic_collision",
                    "recovery_s","recovery_rate","interventions","classical_fallbacks","emergency_stops"]

def analyze(e,seed=150555,draws=5000):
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
        hybrid = data["HybridV3"]
        def delta(metric,ref):
            return float((hybrid[metric]-data[ref][metric]).mean())
        df,dm = delta("following_pct","ClassicalV3"),delta("mae","ClassicalV3")
        checks = dict(no_collision=not hybrid.physical_collision.any(),
                      no_boundary=not hybrid.boundary_violation.any(),
                      completion=bool(hybrid.completed.sum()>=data["ClassicalV3"].completed.sum()),
                      tracking=df>=-TOL and dm<=TOL and (df>TOL or dm< -TOL))

        df2,dm2=delta("following_pct","HybridV2"),delta("mae","HybridV2")
        preserve=df2>=-5-TOL and dm2<=.05+TOL
        decisions[category]=dict(primary=all(checks.values()),checks=checks,
            preservation=bool(preserve),passed=bool(all(checks.values()) and preserve),
            vs_hybrid_v2_pp=df2,vs_hybrid_v2_mae=dm2,
            safety_passed=checks["no_collision"] and checks["no_boundary"] and checks["completion"],
            tracking_passed=checks["tracking"],following_delta_pp=df,mae_delta_m=dm,
            failed_scenarios=hybrid.index[~hybrid.completed].tolist())
    return pd.DataFrame(summaries),pd.DataFrame(pairs),decisions


def evaluate(folder,scenes,policy,limit=N):
    rows,frames,events=[],[],[]
    forecast=Prediction()
    for i,s in enumerate(scenes,1):
        path=folder/s["file"]
        if h.digest(path)!=s["sha256"]:
            raise ValueError(path)
        for label in POLICIES:
            fn=policy if label.startswith("Hybrid") else lambda obs:np.zeros(2,np.float32)
            row,trace,changes=rollout(label,fn,path,s,forecast,limit)
            rows.append(row)
            frames.append(trace)
            events.extend(changes)
        if i%10==0:
            print(i,"scenes finished",flush=True)
    return pd.DataFrame(rows),pd.concat(frames,ignore_index=True),pd.DataFrame(events)


def tables(e,t,events,draws=5000):
    summaries,pairs,decision=[],[],{}
    for phase,g in e.groupby("phase"):
        stats,diffs,gates=analyze(g,seed=150555+ord(phase),draws=draws)
        decision[phase]=gates
        summaries.append(stats.assign(phase=phase))
        pairs.append(diffs.assign(phase=phase))
    s=pd.concat(summaries,ignore_index=True)
    fail=e[e.unsafe].copy()
    failures=fail[["scenario","policy","steps"]]
    windows=t.merge(failures,on=["scenario","policy"])
    windows=windows[(windows.step>0)&(windows.step>windows.steps-15)]
    data=dict(episodes=e,trajectories=t,recovery_events=events,summary=s[s.category=="overall"],
              category_summary=s[s.category!="overall"],paired_comparisons=pd.concat(pairs,ignore_index=True),
              failure_summary=fail,failure_windows=windows,
              safety_interventions=t[t["mode"].notna()&(t["mode"]!="candidate")])
    return data,decision


def save_data(folder,data,decision):
    for name,frame in data.items():
        frame.to_csv(folder/f"{name}.csv",index=False,mode="x")
    h.save(folder/"acceptance.json",decision)

def fixed():
    scenes=ev.fixed()
    for s in scenes:
        cfg=yaml.safe_load(Path(s["file"]).read_text())
        objects=[dict(xy=o["state"][:2],radius=o["shape"]["radius"],velocity=[0.,0.],moving=False)
                 for o in cfg.get("obstacle",[])]
        s.update(phase="F",objects=objects,commands=[[.25,.2]]*N,events={},
                 follower=cfg["robot"][0]["state"],target=cfg["robot"][1]["state"])
    return scenes


def archived():
    return json.loads((OLD/"scenario_manifest.json").read_text())["scenes"]


def diagnostics():
    e=pd.read_csv(OLD/"episodes.csv")
    failures=e[(e.policy=="HybridV2") & e.unsafe]
    assert len(failures)==10
    successes=e[e.policy.isin(POLICIES)].groupby("scenario").completed.all()
    controls=e[(e.policy=="HybridV2") & e.scenario.isin(successes[successes].index)]
    names=set(failures.scenario)|set(controls.groupby(["phase","category"]).scenario.min())
    return [s for s in archived() if s["scenario"] in names]+fixed()


def check_replay(e):
    ref=pd.concat([pd.read_csv(OLD/"episodes.csv"),pd.read_csv(archive.PRIOR/"fixed/episodes.csv")])
    ref=ref.set_index(["scenario","policy"])
    for r in e[e.policy.str.endswith("V2")].itertuples():
        old=ref.loc[(r.scenario,r.policy)]
        for key in ("steps","unsafe","completed","following_pct","mae","common_reward"):
            np.testing.assert_allclose(float(getattr(r,key)),float(old[key]),atol=TOL,rtol=0)
    return bool(e[e.policy.str.endswith("V3")].completed.all())

def signature(s):
    return json.dumps([s["follower"],s["target"],sorted(s["objects"],key=lambda o:o["xy"]),
                       s["commands"]],sort_keys=True)


def independent(folder):
    seen={signature(s) for s in archived()}
    seeds={s["seed"] for s in archived()}
    scenes=archive.manifest(folder,DESIGN)
    for s in scenes:
        key=signature(s)
        if key in seen or s["seed"] in seeds:
            raise ValueError("Duplicate configuration or seed. Evaluation blocked.")
        seen.add(key)
        seeds.add(s["seed"])
    return scenes


def lock():
    return dict(v2=archive.verify_lock(),v3=asdict(Forecast()),design=asdict(DESIGN),
                policies=POLICIES,common=asdict(COMMON),shield=asdict(SHIELD),
                source={str(p):h.digest(p) for p in (Path(__file__),Path(__file__).with_name(
                    "dynamic_predictive_safety_filter.py"), Path(archive.__file__),OLD/"episodes.csv",
                    OLD/"scenario_manifest.json",OLD/"trajectories.csv",OLD/"failure_windows.csv",
                    OLD/"safety_interventions.csv",OLD/"target_motion_schedules.csv",
                    OLD/"dynamic_obstacle_schedules.csv")})


def diagnosis(e,t):
    rows=[]
    for s in diagnostics():
        key=s["scenario"]
        sub=e[e.scenario==key].set_index("policy")
        if sub.at["HybridV2","completed"]:
            continue
        tr=t[(t.scenario==key)&(t.policy=="HybridV2")]
        end=tr.iloc[-1]
        still=(tr.v_cmd.abs()<1e-6).iloc[::-1].cumprod().sum()
        # Offline attribution from replay geometry. Never passed to tracker.
        target=bool(end.target_contact)
        before=tr.iloc[-2]
        partner=["tx","ty"] if target else ["obs0_x","obs0_y"]
        radius=.25 if target else s["objects"][0]["radius"]
        from .predictive_safety_filter import BEAM_DIRECTIONS
        from .dynamic_predictive_safety_filter import rotation
        delta=before[partner].to_numpy(float)-before[["x","y"]].to_numpy(float)
        hits=BEAM_DIRECTIONS*np.array(json.loads(end.ranges_m))[:,None]
        beams=int((abs(np.linalg.norm(hits-rotation(-before.follower_heading)@delta,axis=1)-radius)<.015).sum())
        future=archive.robot_path(s["target"],np.asarray(s["commands"]))
        k=len(tr)-16
        cv_error=np.linalg.norm(future[k]+15*(future[k]-future[k-1])-future[k+15])
        rows.append(dict(scenario=key,partner="target" if target else "moving obstacle",
                    partner_ids=end.partners,step=int(end.step),stationary_tail=int(still),
                    partner_beams=beams,mode=end["mode"],unresolved=end.unresolved,
                    cv_target_error_15_ticks_m=cv_error,
                    **{label:sub.at[label,"reason"] for label in POLICIES}))
    return pd.DataFrame(rows)


def plots(folder,data):
    import matplotlib.pyplot as plt
    out=folder/"plots"
    out.mkdir()
    for phase,g in data["summary"].groupby("phase"):
        fig,axes=plt.subplots(1,3,figsize=(11,4))
        for ax,key in zip(axes,["following_pct","mae","completed"]):
            g.set_index("policy")[key].plot.bar(ax=ax,rot=30,title=key,color=["#468792","#78b7ad","#bd6833","#eab552"])
        fig.tight_layout()
        fig.savefig(out/f"{phase}_performance.png")
        plt.close(fig)
    traces=data["trajectories"]
    cases=set(data["failure_summary"].scenario)|set(data["episodes"].groupby("category").scenario.min())
    for name in sorted(cases):
        g=traces[traces.scenario==name]
        fig,(ax,bx)=plt.subplots(1,2,figsize=(10,4))
        ref=g[g.policy==g.groupby("policy").size().idxmax()]
        ax.plot(ref.tx,ref.ty,"k--",label="Target")
        for col in ref.columns:
            if col.startswith("obs") and col.endswith("_x") and ref[col].notna().any():
                ax.plot(ref[col],ref[col[:-1]+"y"],"r:",marker=".",ms=2)
        for label,q in g.groupby("policy"):
            ax.plot(q.x,q.y,label=label)
            bx.plot(q.step,np.fmin(q.distance-.45,q.obstacle.astype(float)),label=label)
        ax.axis("equal")
        ax.set_title(name+" - metres")
        bx.axhline(0,color="k",lw=.7)
        bx.set(xlabel="Step",ylabel="Nearest target or obstacle gap (m)")
        bx.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(out/(name+".png"))
        plt.close(fig)


def report(folder,parts,passed,start,initial):
    from time import perf_counter
    if initial!=lock():
        raise RuntimeError("Frozen inputs changed")
    h.save(folder/"integrity.json",dict(unchanged=True,verified=initial))
    decision=dict(diagnostics_passed=passed,held_out="held_out" in parts,accepted=None)
    lines=["Lesson 15A | "+str(folder),
           "Stationary tails end in target or moving obstacle contact. See diagnosis.csv.",
           "V2 projected fixed LiDAR points and constant target velocity. Stops left no escape in the sampled search.",
           "V3 estimates turning and associates circular fits in measured body axes. Unknown returns retain static guards.",
           "Sparse beams, occlusion, ambiguous associations and motion changes can invalidate forecasts.",
           "Unresolved counts mark lack of a feasible sampled plan. Completion does not prove safety.",
           "Following and MAE use executed steps. Horizon following counts missed steps as outside the zone.",
           "Paired intervals resample scenarios within categories, conditional on frozen policies.",
           "Diagnostic comparisons are selected cases and cannot establish generalization.",
           pd.read_csv(folder/"diagnosis.csv").to_string(index=False)]
    for name,(data,gates) in parts.items():
        lines.extend([name,data["summary"][["phase","policy","n","failures","following_pct",
            "horizon_following_pct","mae","physical_collision","boundary_violation","target_lost",
            "unresolved_count","interventions_pct","filter_us","step_us"]].to_string(index=False),
            data["category_summary"][["category","policy","failures","following_pct","mae"]].to_string(index=False)])
        if name=="held_out":
            decision["phases"]={p:gates[p]["overall"] for p in ("A","B")}
            decision["accepted"]=all(g["passed"] for g in decision["phases"].values())
            pairs=data["paired_comparisons"]
            lines.append(pairs[(pairs.category=="overall")&(pairs.left=="HybridV3")&
                pairs.metric.isin(["completed","following_pct","mae","physical_collision"])].to_string(index=False))
        failed=data["failure_summary"]
        if len(failed):
            lines.append(failed[["scenario","policy","steps","reason","target_contact","dynamic_collision",
                                "static_collision","boundary_violation","target_lost"]].to_string(index=False))
    decision["seconds"]=perf_counter()-start
    h.save(folder/"acceptance.json",decision)
    lines.extend([json.dumps(decision,indent=2),"No automatic promotion. Preserve failures for diagnosis and use fresh seeds for corrections."])
    with (folder/"experimental_report.txt").open("x",encoding="utf8") as f:
        f.write("\n\n".join(lines))
    return decision
