"""Frozen-policy dynamic evaluation. Schedules are private to the simulator adapter."""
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

from .predictive_safety_filter_eval import (POLICIES, TOL, Stopwatch, FLAGS, position,
                                             SHIELD, COMMON, TimedHybrid, LOW_SPEED)

PRIOR = h.ROOT/"results/metrics/predictive_safety_filter_20261219_211456_d2f3e20a"
GROUPS = {"A": ("constant","gradual","stop_resume","sudden","direction"),
          "B": ("single","crossing","multiple","mixed")}
N, DT = h.HORIZON, h.DT


def verify_lock():
    lock = json.loads((PRIOR/"frozen_filter.json").read_text())
    paths = {"config_sha256": PRIOR/"config.json", "module": Path(__file__).with_name("predictive_safety_filter.py"),
             "model": h.FILES[h.HYBRID]}
    for key, file in paths.items():
        if h.digest(file) != lock[key]:
            raise ValueError(f"Frozen input changed: {file}")
    config = json.loads(paths["config_sha256"].read_text())
    assert config["forecast"] == lock["forecast"] == json.loads(json.dumps(asdict(Prediction())))
    assert config["common"] == asdict(h.COMMON) and config["shield"] == asdict(h.SHIELD)
    return lock


@dataclass(frozen=True)
class Design:
    per_a: int = 12
    per_b: int = 15
    seed_a: int = 1501000
    seed_b: int = 1502000
    mover_min: float = .10
    mover_max: float = .20
    slow: float = .12
    fast: float = .38
    turn: float = .45
    attempts: int = 4000

    def __post_init__(self):
        if not (0 < self.per_a and 0 < self.per_b and self.seed_a > 42
                and self.seed_b >= self.seed_a+5*self.per_a
                and 0 < self.mover_min < self.mover_max <= .3
                and 0 < self.slow < .25 < self.fast <= .45 and .2 < self.turn <= .8):
            raise ValueError("Invalid counts, seed ranges or motion limits")


def schedule(group, seed, design=Design()):
    rng = np.random.default_rng(seed)
    commands = np.tile([.25,.2],(N,1))
    changes = {}
    k = int(rng.integers(30,41))
    if group == "gradual":
        commands[:,0] = np.interp(np.arange(N),[0,k,k+30,k+75,N-1],
                                  [.25,.25,design.fast,design.slow,.25])
        changes = {k+1:"accelerate", k+31:"decelerate", k+76:"accelerate"}
    elif group == "stop_resume":
        commands[k:k+30] = 0
        changes = {k+1:"stop",k+31:"resume"}
    elif group == "sudden":
        commands[k:k+35,0] = design.fast
        commands[k+35:k+70,0] = design.slow
        changes = {k+1:"speed_up",k+36:"slow_down",k+71:"speed_up"}
    elif group == "direction":
        commands[k:k+35,1] = -design.turn
        commands[k+35:k+70,1] = design.turn
        changes = {k+1:"turn_right",k+36:"turn_left",k+71:"turn_change"}
    elif group not in ("constant",*GROUPS["B"]):
        raise ValueError(group)
    return commands,changes


def robot_path(state, commands):
    yaw = state[2] + np.r_[0.,np.cumsum(commands[:-1,1])]*DT
    delta = commands[:,0,None]*DT*np.column_stack((np.cos(yaw),np.sin(yaw)))
    return state[:2]+np.vstack(([0.,0.],delta.cumsum(0)))


def object_path(obj):
    return np.array(obj["xy"])+np.arange(N+1)[:,None]*DT*np.array(obj["velocity"])


def separation(a,b):
    """Minimum synchronized segment distance, including pauses."""
    rel = a-b
    start,delta = rel[:-1],np.diff(rel,axis=0)
    u = np.clip(-(start*delta).sum(1)/np.maximum((delta*delta).sum(1),1e-15),0,1)
    return np.linalg.norm(start+u[:,None]*delta,axis=1).min()


def inside(path, clearance):
    return np.all((path>=clearance)&(path<=10-clearance))


def valid(f,t,objects):
    if not inside(f,.55) or not inside(t,.55) or separation(t,f)<.7:
        return False
    if not 1.45 <= np.linalg.norm(t[0]-f) <= 3.05:
        return False
    for i,obj in enumerate(objects):
        r = obj["radius"]
        p = object_path(obj)
        if (not inside(p,r+.45) or separation(p,t)<r+.48
                or np.linalg.norm(p[0]-f)<r+.60
                or h.gap(p[0],np.stack([f,t[0]]))<r+.23):
            return False
        for other in objects[:i]:
            if separation(p,object_path(other))<r+other["radius"]+.5:
                return False
    return True


def generate(design=Design()):
    for phase,groups in GROUPS.items():
        count,first = (design.per_a,design.seed_a) if phase=="A" else (design.per_b,design.seed_b)
        for j,group in enumerate(groups):
            for i in range(count):
                seed = first+j*count+i
                rng = np.random.default_rng(seed)
                commands,events = schedule(group,seed,design)
                moving,static = (0,(0,1,3)[i%3]) if phase=="A" else {
                    "single":(1,0),"crossing":(1,0),"multiple":(3,0),"mixed":(2,1)}[group]
                for attempt in range(design.attempts):
                    angle,theta,yaw = rng.uniform(-np.pi,np.pi,3)
                    direction = np.array([np.cos(angle),np.sin(angle)])
                    target = [*rng.uniform(1,9,2),theta]
                    f = target[:2]-rng.uniform(1.5,3.)*direction
                    t = robot_path(target,commands)
                    objects = []
                    if not valid(f,t,objects):
                        continue
                    for _ in range(120):
                        if len(objects)==moving+static:
                            break
                        is_moving = len(objects)<moving
                        a = rng.uniform(-np.pi,np.pi)
                        v = rng.uniform(design.mover_min,design.mover_max)*np.array([np.cos(a),np.sin(a)])
                        start = (f+t[0])/2+rng.uniform(-2.8,2.8,2)
                        if group=="crossing":
                            v = direction[::-1]*[1,-1]*rng.choice([-1,1])*np.linalg.norm(v)
                            start = f+rng.uniform(.35,.65)*(t[0]-f)-v*rng.uniform(5,9)
                        obj = dict(xy=start.tolist(),radius=float(rng.uniform(.25,.4)),
                                   velocity=v.tolist() if is_moving else [0.,0.],moving=is_moving)
                        if valid(f,t,objects+[obj]):
                            objects.append(obj)
                    if len(objects)==moving+static:
                        yield dict(scenario=f"{phase}_{group}_{i:03}",phase=phase,category=group,seed=seed,
                                   follower=[*f.tolist(),float(yaw)],target=list(map(float,target)),
                                   objects=objects,commands=commands.tolist(),events={str(k):v for k,v in events.items()})
                        break
                else:
                    raise RuntimeError(f"Geometry sampling exhausted for {seed}")


def manifest(folder,design):
    worlds=folder/"worlds"
    worlds.mkdir()
    scenes=list(generate(design))
    targets,objects=[],[]
    for s in scenes:
        world=yaml.safe_load(h.WORLD_PATHS[5].read_text())
        for robot,key in zip(world["robot"],("follower","target")):
            robot["state"]=s[key]
        key=s["scenario"]
        track=robot_path(s["target"],np.array(s["commands"]))
        for k,(v,w) in enumerate(s["commands"],1):
            targets.append((key,k,v,w,*track[k],s["events"].get(str(k),"")))
        for i,o in enumerate(s["objects"]):
            obj=dict(kinematics=dict(name="omni" if o["moving"] else "static"),
                     state=[*o["xy"],0.],shape=dict(name="circle",radius=o["radius"]))
            if o["moving"]:
                obj.update(vel_min=[-.3,-.3],vel_max=[.3,.3],static=False)
                for k,point in enumerate(object_path(o)[1:],1):
                    objects.append((key,i,k,*o["velocity"],*point))
            world.setdefault("obstacle",[]).append(obj)
        path=worlds/(key+".yaml")
        with path.open("x",encoding="utf8") as stream:
            yaml.safe_dump(world,stream,sort_keys=False)
        s.update(file=path.relative_to(folder).as_posix(),sha256=h.digest(path))
    pd.DataFrame(targets,columns="scenario step v w x y event".split()).to_csv(folder/"target_motion_schedules.csv",index=False)
    pd.DataFrame(objects,columns="scenario object step vx vy x y".split()).to_csv(folder/"dynamic_obstacle_schedules.csv",index=False)
    h.save(folder/"scenario_manifest.json",dict(design=asdict(design),dt=DT,scenes=scenes))
    return scenes


class ScheduledSimulator:
    """Intercept V2's one step call. Route actions by IR-SIM object ID."""
    def __init__(self,sim,scene):
        self.sim=sim
        self.scene=scene
        self.tick=0
        self.target_xy=robot_path(scene["target"],np.asarray(scene["commands"]))
        self.tracks=[object_path(o) for o in scene["objects"]]

    def __getattr__(self,key):
        return getattr(self.sim,key)

    def reset(self,**kwargs):
        self.tick=0
        return self.sim.reset(**kwargs)

    def step(self,action,action_id):
        actions=[action[0],np.array(self.scene["commands"][self.tick])[:,None]]
        ids=list(action_id)
        for obj,spec in zip(self.obstacle_list,self.scene["objects"],strict=True):
            if spec["moving"]:
                ids.append(obj.id)
                actions.append(np.array(spec["velocity"])[:,None])
        self.sim.step(action=actions,action_id=ids)
        self.tick+=1


def classify(info,dynamic,static):
    partners=set(info["follower_collision_partner_ids"]) | set(info["target_collision_partner_ids"])
    return dict(dynamic_collision=bool(partners & dynamic),static_collision=bool(partners & static),
                target_contact=bool(info["robot_to_robot_collision"]))


class ScheduledV3(MovingTargetFollowingEnvV3):
    @staticmethod
    def _validate_obstacle(obj):
        if obj.shape!="circle" or not np.isfinite(obj.radius) or obj.radius<=0:
            raise ValueError("Expected circular obstacles")

    def __init__(self,path,scene):
        super().__init__(world_path=str(path),render_mode=None,max_episode_steps=N)
        try:
            self.sim=ScheduledSimulator(self.sim,scene)
            for obj,spec in zip(self.sim.obstacle_list,scene["objects"],strict=True):
                assert obj.static != spec["moving"] and np.isclose(obj.radius,spec["radius"])
                np.testing.assert_allclose(obj.state[:2,0],spec["xy"])
        except BaseException:
            self.close()
            raise

    def _observe(self,previous_states=None):
        obs,info=super()._observe(previous_states)
        dynamic={o.id for o in self.sim.obstacle_list if not o.static}
        static={o.id for o in self.sim.obstacle_list if o.static}
        k=self.sim.tick
        info.update(classify(info,dynamic,static))
        if not info["collision"] and not info["target_collision"]:
            np.testing.assert_allclose(info["target_state"][:2],self.sim.target_xy[k],atol=1e-5)
        for i,obj in enumerate(self.sim.obstacle_list):
            np.testing.assert_allclose(obj.state[:2,0],self.sim.tracks[i][k],atol=1e-5)
            info[f"obs{i}_x"],info[f"obs{i}_y"]=obj.state[:2,0]
        if not k:
            np.testing.assert_allclose(info["follower_state"][:2],self.sim.scene["follower"][:2],atol=1e-5)
        return obs,info

# Adapted from Lesson 14H3 rollout and paired analysis. The archived module
# stays unchanged. Only the simulator receives exogenous command schedules.
HORIZON=N


def recovery(scene,trace,hold=5):
    """Time to first of five consecutive in-zone samples following an event.

    Stop at the next event or termination. Events not reached and censored
    observations stay explicit; no fabricated recovery time.
    """
    records=[]
    starts=sorted(map(int,scene["events"]))
    for step,end in zip(starts,starts[1:]+[N+1]):
        d=trace[(trace.step>=step)&(trace.step<end)]
        ok=(d.distance-1).abs()<=.2
        hits=d.step[ok.rolling(hold).sum()==hold]
        status="not_reached" if d.empty else ("recovered" if len(hits) else "censored")
        latency=(int(hits.iloc[0])-hold+1-step)*DT if len(hits) else np.nan
        records.append(dict(event=scene["events"][str(step)],event_step=step,
                            status=status,recovery_s=latency,observed_steps=len(d)))
    return records


def rollout(label, action_fn, path, scene, forecast, limit=HORIZON):
    identity = dict(policy=label, **{k:scene[k] for k in ("scenario","category","seed","phase")})
    v2 = label.endswith("V2")
    with closing(ScheduledV3(path,scene)) as child:
        direct=_V4Task(child,COMMON)
        clock = Stopwatch(direct)
        env = PredictiveEnv(clock,forecast) if v2 else TimedHybrid(clock,SHIELD)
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
            pos,vel = target_state(obs)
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
    row.update(min_target_gap=min(trace.distance)-.45, gate_us=d.gate_us.mean(),
               evasions=int(d.evasive.sum()), evasive_pct=100*d.evasive.mean(),
               moving_rejections=int(d.target_rejection.sum()) if v2 else np.nan,
               unresolved_count=int(d.unresolved.sum()) if v2 else np.nan,
               min_predicted=d.forecast_min.min() if v2 else np.nan,
               prediction_mae=d.prediction_error.abs().mean(),
               predicted_next_mean=d.forecast_next.mean(), actual_gap_mean=d.actual_gap.mean(),
               filter_us=d.filter_us.mean() if v2 else np.nan)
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
        v2 = data["HybridV2"]
        def delta(metric,ref):
            return float((v2[metric]-data[ref][metric]).mean())
        df,dm = delta("following_pct","ClassicalV2"),delta("mae","ClassicalV2")
        checks = dict(no_collision=not v2.physical_collision.any(),
                      no_boundary=not v2.boundary_violation.any(),
                      completion=bool(v2.completed.sum()>=data["ClassicalV2"].completed.sum()),
                      tracking=df>=-TOL and dm<=TOL and (df>TOL or dm< -TOL))

        decisions[category]=dict(passed=all(checks.values()),checks=checks,
            safety_passed=checks["no_collision"] and checks["no_boundary"] and checks["completion"],
            tracking_passed=checks["tracking"],following_delta_pp=df,mae_delta_m=dm,
            failed_scenarios=v2.index[~v2.completed].tolist())
    return pd.DataFrame(summaries),pd.DataFrame(pairs),decisions


def fixed_check(policy):
    rows,t=ev.evaluate(ev.fixed(),h.ROOT,policy,Prediction())
    assert ev.verify(rows,True)
    ref=pd.read_csv(PRIOR/"fixed/episodes.csv").set_index(["scenario","policy"])
    for r in rows.itertuples():
        old=ref.loc[(r.scenario,r.policy)]
        for metric in ("steps","completed","unsafe","following_pct","mae","common_reward"):
            np.testing.assert_allclose(float(getattr(r,metric)),float(old[metric]),atol=TOL,rtol=0)
    return rows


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
