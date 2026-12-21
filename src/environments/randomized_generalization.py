"""Lesson 14H. Frozen policy evaluation on reproducible static scenes."""
from contextlib import closing
from dataclasses import asdict, dataclass
from itertools import combinations
from pathlib import Path
import hashlib
import json
import time

import numpy as np
import pandas as pd
import yaml
from stable_baselines3 import SAC

from src.agents.obstacle_aware_controller import obstacle_aware_controller
from .hybrid_residual import HybridResidualEnv, ResidualConfig
from .mixed_world_following_env import WORLD_PATHS
from .moving_target_following_env import TARGET_LINEAR_VELOCITY, TARGET_ANGULAR_VELOCITY
from .moving_target_following_env_v2 import DT
from .moving_target_following_env_v4 import MovingTargetFollowingEnvV4, V4RewardConfig

ROOT = Path(__file__).resolve().parents[2]
RUN = "hybrid_residual_20261219_201427_d44b5d48"
MODELS = ROOT / "models" / RUN
PRIOR = ROOT / "results/metrics" / RUN
CONFIG = json.loads((MODELS / "config.json").read_text())
COMMON = V4RewardConfig(**CONFIG["common"])
SHIELD = ResidualConfig()
HYBRID = "Hybrid_080000"
POLICIES = ("Classical", "Shielded", "B60", HYBRID)
FILES = {"B60": Path(CONFIG["references"]["B60"]), HYBRID: MODELS/"Hybrid/step_080000.zip"}
HORIZON, LOW_SPEED, TOL = 150, 0.05, 1e-6
CATEGORIES = ("empty", "single", "multiple")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def save(path, data):
    with path.open("x", encoding="utf8") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)


@dataclass(frozen=True)
class Design:
    seed: int = 1408000
    count: int = 30
    radius_min: float = .25
    radius_max: float = .45
    distance_min: float = 1.5
    distance_max: float = 3.0
    multiple: int = 3
    attempts: int = 5000

    def __post_init__(self):
        if not (self.seed > 42 and self.count > 0 and 2 <= self.multiple <= 6
                and .15 <= self.radius_min < self.radius_max <= .6
                and 1 <= self.distance_min < self.distance_max <= 4 and self.attempts > 0):
            raise ValueError("Invalid scenario design")


def target_path(state):
    angle = state[2] + np.arange(HORIZON)*DT*TARGET_ANGULAR_VELOCITY
    moves = DT*TARGET_LINEAR_VELOCITY*np.column_stack((np.cos(angle),np.sin(angle)))
    return np.vstack(([0.,0.], moves.cumsum(axis=0))) + np.asarray(state[:2])


def gap(point, path):
    """Exact distance to the closest segment, including the initial point."""
    a = path[:-1]
    u = np.diff(path, axis=0)
    t = np.clip(((point-a)*u).sum(axis=1)/(u*u).sum(axis=1), 0, 1)
    return np.linalg.norm(point-a-t[:,None]*u, axis=1).min()


def valid(follower, target, obstacles):
    f = np.asarray(follower[:2])
    path = target_path(target)
    line = np.stack([f, path[0]])
    if (not np.all((f>=.55)&(f<=9.45)) or not np.all((path>=.55)&(path<=9.45))
            or np.linalg.norm(f-path[0]) < 1 or gap(f,path)<.7):
        return False
    for i,(x,y,r) in enumerate(obstacles):
        p = np.array([x,y])
        if (not np.all((p>=r+.55)&(p<=9.45-r)) or gap(p,path)<r+.5
                or gap(p,line)<r+.3 or np.linalg.norm(p-f)<r+.55):
            return False
        if any(np.linalg.norm(p-[a,b])<r+s+.55 for a,b,s in obstacles[:i]):
            return False
    return True


def generate(design=Design()):
    """Each scene has an independent seed. No policy participates in rejection."""
    for j,(category,n) in enumerate(zip(CATEGORIES,(0,1,design.multiple))):
        for i in range(design.count):
            seed = design.seed + i + j*design.count
            rng = np.random.default_rng(seed)
            for attempt in range(1,design.attempts+1):
                theta, direction, heading = rng.uniform(-np.pi,np.pi,3)
                t = rng.uniform(1,9,2)
                f = t + rng.uniform(design.distance_min,design.distance_max)*np.array(
                    [np.cos(direction),np.sin(direction)])
                target, follower = [*t,theta], [*f,heading]
                if not valid(follower,target,[]):
                    continue
                # Draw near the robots to avoid a predominance of distant clutter.
                obs = []
                for _ in range(100):
                    if len(obs)==n:
                        break
                    candidate = [*(rng.uniform(-3,3,2)+.5*(f+t)),
                                 rng.uniform(design.radius_min,design.radius_max)]
                    if valid(follower,target,obs+[candidate]):
                        obs.append(candidate)
                if len(obs)==n:
                    yield dict(scenario=f"{category}_{i+1:03}",category=category,seed=seed,
                               attempt=attempt,follower=list(map(float,follower)),
                               target=list(map(float,target)),obstacles=[list(map(float,o)) for o in obs])
                    break
            else:
                raise RuntimeError(f"No feasible scene for seed {seed}")


def manifest(folder, design):
    worlds = folder/"worlds"
    worlds.mkdir()
    records = list(generate(design))
    for rec in records:
        world = yaml.safe_load(WORLD_PATHS[5].read_text())
        for robot,key in zip(world["robot"],("follower","target")):
            robot["state"] = rec[key]
        if rec["obstacles"]:
            world["obstacle"] = [dict(kinematics=dict(name="static"),
                                     shape=dict(name="circle",radius=r),state=[x,y,0])
                                 for x,y,r in rec["obstacles"]]
        path = worlds/(rec["scenario"]+".yaml")
        with path.open("x",encoding="utf8") as stream:
            yaml.safe_dump(world,stream,sort_keys=False)
        rec.update(file=path.relative_to(folder).as_posix(),sha256=digest(path))
    save(folder/"scenario_manifest.json",dict(design=asdict(design),scenes=records,
         target_command=[TARGET_LINEAR_VELOCITY,TARGET_ANGULAR_VELOCITY],dt=DT,horizon=HORIZON))
    return records


def policies():
    assert asdict(SHIELD)==CONFIG["shield"]
    assert (COMMON.tracking_decay,COMMON.physical_penalty,COMMON.target_loss_penalty)==(2,250,250)
    result = {"Classical":lambda o:obstacle_aware_controller(o[:42]),
              "Shielded":lambda o:np.zeros(2,np.float32)}
    for label,path in FILES.items():
        n = 60000 if label=="B60" else 80000
        meta = json.loads((path.parent/"training.json").read_text())
        if digest(path)!=meta["snapshots"][str(n)]["sha256"]:
            raise ValueError(f"Checkpoint hash mismatch {path}")
        model = SAC.load(str(path),device="cpu")
        assert model.num_timesteps==n and model.observation_space.shape==((48,) if n==60000 else (50,))
        result[label] = lambda o,m=model:m.predict(o,deterministic=True)[0]
    return result


class TimedHybrid(HybridResidualEnv):
    def _augment(self, obs):
        start = time.perf_counter_ns()
        result = super()._augment(obs)
        self.nominal_us = (time.perf_counter_ns()-start)/1000
        return result


FLAGS = ("collision", "target_collision", "follower_obstacle_collision", "target_obstacle_collision",
         "robot_to_robot_collision", "boundary_violation", "follower_boundary_violation",
         "target_boundary_violation", "target_lost")

def position(info):
    x, y = np.ravel(info["follower_state"])[:2]
    tx, ty = np.ravel(info["target_state"])[:2]
    return dict(x=x, y=y, tx=tx, ty=ty, distance=info["distance"],
                obstacle=info["obstacle_clearance"], boundary=info["boundary_clearance"])

def rollout(label, action_fn, path, scene, limit=HORIZON):
    identity = dict(policy=label, **{k:scene[k] for k in ("scenario","category","seed")})
    hybrid = SHIELD if label in ("Shielded",HYBRID) else None
    direct = MovingTargetFollowingEnvV4(world_path=str(path), render_mode=None,
                                           max_episode_steps=HORIZON, reward_config=COMMON)
    with closing(direct):
        env = direct if hybrid is None else TimedHybrid(direct, hybrid)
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
            obs, r, term, trunc, info = env.step(action)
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
            if hybrid is not None:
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
    if hybrid is not None:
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
    return row, trace




def fixed_checks(actions):
    old = pd.read_csv(PRIOR/"episodes.csv").set_index(["policy","world"])
    rows = []
    for w in (5,6,7):
        for name,fn in actions.items():
            row,_ = rollout(name,fn,WORLD_PATHS[w],dict(scenario=str(w),category="fixed",seed=42))
            prior = old.loc[(name,w)]
            for k in ("following_pct","mae","common_reward","completed","unsafe","steps"):
                np.testing.assert_allclose(float(row[k]),float(prior[k]),rtol=0,atol=TOL,
                                           err_msg=f"{name} world {w} {k}")
            rows.append(row)
    return pd.DataFrame(rows)


def evaluate(folder,actions,limit=HORIZON):
    records = json.loads((folder/"scenario_manifest.json").read_text())["scenes"]
    rows,traces = [],[]
    for i,scene in enumerate(records,1):
        path = folder/scene["file"]
        assert digest(path)==scene["sha256"]
        for name,fn in actions.items():
            row,tr = rollout(name,fn,path,scene,limit)
            rows.append(row)
            traces.append(tr)
        if i%10==0:
            print(i,"scenarios completed",flush=True)
    return pd.DataFrame(rows),pd.concat(traces,ignore_index=True)


METRICS = ["following_pct","mae","completed","physical_collision","boundary_violation","target_lost",
           "steps","horizon_following_pct","min_obstacle","min_boundary","mean_dv","mean_dw",
           "mean_v","mean_abs_w","low_translation_pct","common_reward","discounted_return",
           "interventions_pct","classical_fallbacks_pct","emergency_stops_pct","proposed_norm",
           "applied_v_abs","applied_w_abs","inference_us","step_us"]


def analyze(e,seed=149977,draws=5000):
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
        h,b = data[HYBRID],data["Shielded"]
        df = float(h.following_pct.mean()-b.following_pct.mean())
        dm = float(h.mae.mean()-b.mae.mean())
        checks = dict(no_physical=not (h.physical_collision|h.boundary_violation).any(),
                      completion=bool(h.completed.mean()>=b.completed.mean()),
                      following=bool(df>=-TOL),mae=bool(dm<=TOL),gain=bool(df>TOL or dm < -TOL))
        decisions[category]=dict(passed=all(checks.values()),checks=checks,
            following_delta=df,mae_delta=dm,failures=h.index[~h.completed].tolist())
    result = dict(passed=decisions["overall"]["passed"],groups=decisions,tolerance=TOL,
                  scope="Overall development gate. Category checks are diagnostic. No automatic promotion.")
    return pd.DataFrame(summaries),pd.DataFrame(pairs),result
