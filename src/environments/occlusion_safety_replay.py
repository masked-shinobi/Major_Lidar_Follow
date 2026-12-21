"""Lesson 16B. Privileged replay instrumentation, strictly outside the controller."""

from contextlib import closing
from time import perf_counter
import json

import numpy as np
import pandas as pd

from . import occlusion_refinement_eval as a

prev, old, sim, h = a.prev, a.old, a.sim, a.h
v3 = old.v3
DT, N = a.DT, a.N
ARCHIVE = prev.ROOT / "target_occlusion_refinement_20261220_180121_0e918e50"
FAILURE = "A_stop_resume_004"


def failed_scene():
    return next(
        s
        for s in json.loads((ARCHIVE / "scenario_manifest.json").read_text())["scenes"]
        if s["scenario"] == FAILURE
    )


def describe(obs, control, data):
    """Re-score after the original controller has acted, without updating its tracker."""
    if data["recovery"]:
        base = np.zeros(2)
    else:
        base = v3.decode_action(
            old.obstacle_aware_controller(obs[:42], control.shield.controller)
        ).ravel()
    candidate = np.array([data["proposed_v"], data["proposed_w"]])
    cmd, d = v3.decide(obs, candidate, base, control.tracker, control.shield)
    if data["mode"] == "restart_escape":
        proposal = np.array([data["escape_v"], data["escape_w"]])
        cmd, escape = v3.decide(obs, proposal, base, control.tracker, control.shield)
        for k in ("forecast_min", "forecast_next", "target_slack", "obstacle_slack"):
            d[k] = escape[k]
        d.update(
            mode=data["mode"],
            intervention=data["intervention"],
            evasive=True,
            intervention_reason=data["reason"],
        )
    if not np.allclose(cmd, [data["v"], data["w"]], atol=1e-6):
        raise ValueError("V3 shadow decision differs")
    return dict(
        base_v=base[0], base_w=base[1], selected_v=cmd[0], selected_w=cmd[1], **d
    )


def rollout(root, s, label, policy, limit=N, candidate_env=None):
    path = root / s["file"]
    if h.digest(path) != s["sha256"]:
        raise ValueError(path)
    key = dict(policy=label, **{k: s[k] for k in prev.KEYS[:-1]})
    rows = []

    def timed(x):
        nonlocal inference
        start = perf_counter()
        y = policy(x)
        inference = 1e6 * (perf_counter() - start)
        return y

    with closing(sim.ScheduledV3(path, s)) as child:
        task = prev.prior._V4Task(child, h.COMMON)
        if candidate_env is not None:
            env = candidate_env(task, s, timed)
        elif label == a.NEW:
            env = a.refined.RefinedEnv(task, s, timed)
        else:
            env = old.VisibilityEnv(task, s, timed, label.split("_")[1])
        for step in range(limit + 1):
            inference = 0.0
            if step:
                c = env.control
                obs = c.obs.copy()
                pos, vel = v3.target_state(obs)
                pre = dict(
                    input_visible=rows[-1]["visible"],
                    input_age=c.observer.age,
                    input_sigma=c.observer.sigma,
                    est_px=pos[0],
                    est_py=pos[1],
                    est_vx=vel[0],
                    est_vy=vel[1],
                    estimated_distance=np.linalg.norm(pos),
                )
                start = perf_counter()
                info, data, done = env.step()
                data.update(
                    step_us=1e6 * (perf_counter() - start),
                    inference_us=inference,
                    v=info["commanded_linear_velocity"],
                    w=info["commanded_angular_velocity"],
                    **pre,
                )
                data.update(describe(obs, c, data))
                data.update(
                    allowance_end=c.tracker.allowance[-1],
                    forecast_separation=data["forecast_min"] + 0.45,
                    scaled_residual_v=data["residual_v"] * c.shield.linear,
                    scaled_residual_w=data["residual_w"] * c.shield.angular,
                    target_v_command=s["commands"][step - 1][0],
                    target_w_command=s["commands"][step - 1][1],
                )
            else:
                info, data = env.reset()
                done = False
            rows.append(
                dict(
                    **key,
                    step=step,
                    time_s=step * DT,
                    **prev.prior.position(info),
                    **data,
                    yaw=info["follower_state"][2],
                    tyaw=info["target_state"][2],
                    following=abs(info["distance"] - 1.0)
                    <= h.COMMON.following_tolerance,
                    **{k: bool(info[k]) for k in prev.FLAGS},
                    **{
                        k: v
                        for k, v in info.items()
                        if k.startswith("obs") and k.endswith(("_x", "_y"))
                    },
                )
            )
            if done:
                break
    t = pd.DataFrame(rows)
    for x in ("x", "y", "tx", "ty"):
        t[x + "_velocity"] = t[x].diff() / DT
    for theta in ("yaw", "tyaw"):
        t[theta + "_rate"] = np.r_[np.nan, np.diff(np.unwrap(t[theta])) / DT]
    t["gap"] = t.distance - 0.45
    t["clearance"] = t[["gap", "boundary", "obstacle"]].astype(float).min(axis=1)
    t["swept_gap"] = swept(t[["tx", "ty"]].values - t[["x", "y"]].values) - 0.45
    for i, obj in enumerate(s["objects"]):
        relative = t[[f"obs{i}_x", f"obs{i}_y"]].values - t[["x", "y"]].values
        t["clearance"] = np.minimum(t.clearance, swept(relative) - 0.2 - obj["radius"])
    t["clearance"] = np.minimum(t.clearance, t.swept_gap)
    t["next_error"] = t.forecast_next - t.gap
    row, events = a.metrics(t, s, info["termination_reason"] or "smoke_limit")
    if row["termination"] == "smoke_limit":
        row["safe_completion"] = np.nan
    if not events:
        # No observed first loss. Keep the episode for overall tracking and safety.
        for metric in (
            "first_reacquired",
            "first_stable",
            "confirmation_cost_s",
            "stable_cost_s",
        ):
            row[metric] = np.nan
    d = t.iloc[1:]
    row.update(
        min_clearance=min(t.clearance.min(), t.swept_gap.min()),
        min_target_gap=t.gap.min(),
        predicted_min_gap=d.forecast_min.min(),
        emergency_stops=int((d["mode"] == "emergency_stops").sum()),
        avoidance=int(d.evasive.sum()),
        inference_us=d.inference_us.mean(),
        stopped_ticks=int((d.v.abs() < 1e-6).sum()),
    )
    row.update(
        restart_alerts=int(d.restart_alert.sum()) if "restart_alert" in d else 0,
        restart_overrides=int(d.override.sum()) if "override" in d else 0,
    )
    return dict(**key, **row), t, [dict(**key, **e) for e in events]


def swept(relative):
    d = np.diff(relative, axis=0)
    start = relative[:-1]
    u = np.clip(-(d * start).sum(1) / np.maximum((d * d).sum(1), 1e-16), 0.0, 1.0)
    return np.r_[
        np.linalg.norm(relative[0]), np.linalg.norm(start + u[:, None] * d, axis=1)
    ]


def alternatives(t, s):
    """Offline kinematic witnesses only. No future data reaches a policy."""
    target = sim.robot_path(s["target"], np.array(s["commands"]))
    choices = [
        (sign, k, speed)
        for sign in (-1, 1)
        for k in range(0, 20)
        for speed in (0.3, 0.6)
    ]
    path = np.zeros((len(choices), N, 2))
    for i, (sign, k, speed) in enumerate(choices):
        path[i, :k, 1] = sign * v3.W
        path[i, k : k + 15, 0] = speed
    out = []
    for r in t.loc[t.step.between(58, 81)].itertuples():
        n = N - r.step
        xy = np.concatenate(
            [np.zeros((len(path), 1, 2)), v3.paths(path[:, :n])], axis=1
        )
        xy = xy @ v3.rotation(r.yaw).T + [r.x, r.y]

        def minimum(rel):
            delta = np.diff(rel, axis=1)
            start = rel[:, :-1]
            u = np.clip(
                -(start * delta).sum(2) / np.maximum((delta * delta).sum(2), 1e-16),
                0,
                1,
            )
            return np.linalg.norm(start + u[:, :, None] * delta, axis=2).min(1)

        gaps = minimum(xy - target[r.step :]) - 0.45
        clearance = np.minimum(gaps, np.minimum(xy, 10 - xy).min((1, 2)) - 0.2)
        for obj in s["objects"]:
            clearance = np.minimum(
                clearance,
                minimum(xy - sim.object_path(obj)[r.step :]) - 0.2 - obj["radius"],
            )
        i = int(clearance.argmax())
        sign, k, speed = choices[i]
        out.append(
            dict(
                policy=r.policy,
                branch_tick=r.step,
                plans=len(path),
                feasible=int((clearance > 0).sum()),
                best_clearance=clearance[i],
                turn_ticks=k,
                yaw_rate=sign * v3.W,
                speed=speed,
            )
        )
    return pd.DataFrame(out)


def reproduce(policy):
    scene = failed_scene()
    original = pd.read_csv(ARCHIVE / "A/trajectories.csv")
    episodes, traces, branches = [], [], []
    for name in a.POLICIES:
        row, t, _ = rollout(ARCHIVE, scene, name, policy)
        ref = original[(original.scenario == FAILURE) & (original.policy == name)]
        fields = [
            "x",
            "y",
            "tx",
            "ty",
            "distance",
            "v",
            "w",
            "residual_v",
            "residual_w",
        ]
        np.testing.assert_allclose(
            t[fields], ref[fields], atol=1e-6, rtol=0, equal_nan=True
        )
        if not (row["steps"] == 82 and row["target_contact"]):
            raise ValueError("Failed to reproduce archived contact")
        for col in ("state", "visible", "mode", "unresolved"):
            if t[col].fillna("missing").tolist() != ref[col].fillna("missing").tolist():
                raise ValueError(col)
        episodes.append(row)
        traces.append(t)
        branches.append(alternatives(t, scene))
    return (
        pd.DataFrame(episodes),
        pd.concat(traces, ignore_index=True),
        pd.concat(branches, ignore_index=True),
    )
