"""Reproducible paired Lesson 16 evaluation. No training or policy selection."""

from contextlib import closing
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from time import perf_counter
from uuid import uuid4
import json

import numpy as np
import pandas as pd
import yaml

from . import dynamic_predictive_safety_filter_eval as prior
from . import dynamic_environment_evaluation as sim
from . import randomized_generalization as h
from . import target_occlusion as oc

ROOT = h.ROOT / "results/metrics"
PREVIOUS = ROOT / "dynamic_predictive_safety_filter_20261219_220357_23e7b917"
N, DT = sim.N, sim.DT
POLICIES = ("Classical_stop", "Classical_search", "Hybrid_stop", "Hybrid_search")
KEYS = ["phase", "scenario", "category", "seed", "policy"]
FLAGS = [
    "target_contact",
    "static_collision",
    "dynamic_collision",
    "boundary_violation",
    "target_lost",
    "collision",
    "target_collision",
]
CFG = oc.Recovery()


def integrity():
    lock = json.loads((PREVIOUS / "frozen_filter.json").read_text())
    if lock != json.loads(json.dumps(prior.lock())):
        raise ValueError("Lesson 15A lock changed")
    return dict(
        lock=lock,
        checkpoint=str(h.FILES[h.HYBRID]),
        sources={
            p.name: h.digest(p)
            for p in (
                Path(__file__),
                Path(oc.__file__),
                h.WORLD_PATHS[5],
                PREVIOUS / "frozen_filter.json",
            )
        },
    )


def setup(smoke=False):
    initial = integrity()
    policy = prior.ev.frozen()
    probe = np.zeros(50, np.float32)
    np.testing.assert_array_equal(policy(probe), policy(probe))
    name = "target_occlusion_" + ("smoke_" if smoke else "")
    folder = ROOT / (name + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:8])
    folder.mkdir()
    h.save(
        folder / "config.json",
        dict(
            smoke=smoke,
            recovery=asdict(CFG),
            policies=POLICIES,
            horizon=N,
            dt=DT,
            **initial,
        ),
    )
    return folder, policy, initial


def geometric(i, base=1640000):
    moving = i >= 30
    category = "moving" if moving else "static"
    seed = base + i
    rng = np.random.default_rng(seed)
    # A transverse path sweeps the sight line across a disk. No policy rollout.
    for _ in range(1000):
        angle = rng.uniform(-np.pi, np.pi)
        rot = oc.v3.rotation(angle)
        f = rng.uniform(3, 7, 2)
        t = f + rot @ [rng.uniform(2.5, 2.95), 0.0]
        sign = rng.choice([-1, 1])
        target = [
            *t,
            float(
                (angle + sign * rng.uniform(1.32, 1.7) + np.pi) % (2 * np.pi) - np.pi
            ),
        ]
        commands = np.tile([rng.uniform(0.18, 0.25), rng.uniform(-0.1, 0.1)], (N, 1))
        radius = rng.uniform(0.27, 0.38)
        offset = radius + rng.uniform(0.235, 0.29) + (0.1 if moving else 0)
        center = f + rot @ [
            rng.uniform(1.35, 1.65) if moving else rng.uniform(1.8, 2.0),
            sign * offset,
        ]
        vel = rot @ [0.0, -sign * rng.uniform(0.11, 0.19) if moving else 0.0]
        obj = dict(
            xy=center.tolist(), velocity=vel.tolist(), moving=moving, radius=radius
        )
        path = sim.robot_path(target, commands)
        if sim.valid(f, path, [obj]):
            heading = (angle + rng.uniform(-0.6, 0.6) + np.pi) % (2 * np.pi) - np.pi
            return dict(
                phase="B",
                seed=seed,
                category=category,
                scenario=f"B_{category}_{i:03}",
                follower=[*f, heading],
                target=target,
                commands=commands.tolist(),
                objects=[obj],
                windows=[],
                events={},
            )
    raise RuntimeError(seed)


def scenarios(base=1630000):
    design = sim.Design(seed_a=base, seed_b=base + 1000)
    for i, scene in enumerate(sim.generate(design)):
        if i == 60:
            break
        group, length = (("short", 5), ("medium", 15), ("long", 35))[i % 3]
        start = int(np.random.default_rng(scene["seed"] + 20000).integers(32, 76))
        scene.update(
            motion=scene["category"], category=group, windows=[[start, start + length]]
        )
        yield scene
    for i in range(60):
        yield geometric(i, base + 10000)


def manifest(folder, scenes):
    seen, known = set(), set()
    for file in ROOT.glob("**/scenario_manifest.json"):
        if file.relative_to(ROOT).parts[0].startswith(
            "target_occlusion_"
        ) and not file.relative_to(ROOT).parts[0].startswith("target_occlusion_smoke_"):
            continue
        for old in json.loads(file.read_text())["scenes"]:
            seen.add(old["seed"])
            if "commands" in old:
                known.add(prior.signature(old))
    (folder / "worlds").mkdir()
    for s in scenes:
        sig = prior.signature(s)
        if s["seed"] in seen or sig in known:
            raise ValueError("Overlapping seed or world")
        seen.add(s["seed"])
        known.add(sig)
        world = yaml.safe_load(h.WORLD_PATHS[5].read_text())
        for robot, key in zip(world["robot"], ("follower", "target"), strict=True):
            robot["state"] = list(map(float, s[key]))
        for o in s["objects"]:
            obj = dict(
                kinematics=dict(name="omni" if o["moving"] else "static"),
                state=[*o["xy"], 0.0],
                shape=dict(name="circle", radius=o["radius"]),
            )
            if o["moving"]:
                obj.update(vel_min=[-0.3, -0.3], vel_max=[0.3, 0.3], static=False)
            world.setdefault("obstacle", []).append(obj)
        path = folder / "worlds" / (s["scenario"] + ".yaml")
        path.write_text(yaml.safe_dump(world, sort_keys=False))
        s.update(file=path.relative_to(folder).as_posix(), sha256=h.digest(path))
    h.save(folder / "scenario_manifest.json", dict(dt=DT, horizon=N, scenes=scenes))
    return scenes


EVENTS = [
    "loss",
    "first_visible",
    "reacquired",
    "stable",
    "hidden_ticks",
    "end",
    "lost_s",
    "visibility_s",
    "reacquire_s",
    "stable_s",
    "censored",
    "stable_censored",
    "censor_reason",
]


def events(trace, reason, hold=CFG.stable_ticks):
    """Merge flicker until confirmed. Another loss censors an unfinished stable run."""
    result = []
    event = None
    streak = 0

    def finish(end, why):
        a, b, c = event["first_visible"], event["reacquired"], event["stable"]
        start = event["loss"]
        result.append(
            dict(
                **event,
                end=end,
                lost_s=((b if b is not None else end) - start) * DT,
                visibility_s=(a - start) * DT if a is not None else None,
                reacquire_s=(b - start) * DT if b is not None else None,
                stable_s=(c - b) * DT if c is not None else None,
                censored=b is None,
                stable_censored=b is not None and c is None,
                censor_reason=why if c is None else "",
            )
        )

    for r in trace.itertuples():
        if not r.visible:
            if event and event["reacquired"] is not None:
                finish(r.step, "new_loss")
                event = None
            if event is None:
                event = dict(
                    loss=r.step,
                    first_visible=None,
                    reacquired=None,
                    stable=None,
                    hidden_ticks=0,
                )
            event["hidden_ticks"] += 1
            streak = 0
        elif event:
            if event["first_visible"] is None:
                event["first_visible"] = r.step
            if r.confirmed:
                if event["reacquired"] is None:
                    event["reacquired"] = r.step
                streak = streak + 1 if r.following else 0
                if streak == hold:
                    event["stable"] = r.step
                    finish(r.step, "")
                    event = None
    if event:
        finish(r.step, reason)
    return result


def rollout(folder, s, label, policy, limit=N):
    identity = dict(policy=label, **{k: s[k] for k in KEYS[:-1]})
    family, strategy = label.split("_")
    path = folder / s["file"]
    if h.digest(path) != s["sha256"]:
        raise ValueError(path)
    records = []

    def record(info, data, step):
        pos = prior.position(info)
        records.append(
            dict(
                **identity,
                step=step,
                **pos,
                **data,
                following=abs(pos["distance"] - 1.0) <= h.COMMON.following_tolerance,
                **{k: bool(info[k]) for k in FLAGS},
                **{
                    k: v
                    for k, v in info.items()
                    if k.startswith("obs") and k.endswith(("_x", "_y"))
                },
            )
        )

    with closing(sim.ScheduledV3(path, s)) as child:
        env = oc.VisibilityEnv(
            prior._V4Task(child, h.COMMON),
            s,
            policy if family == "Hybrid" else None,
            strategy,
            CFG,
        )
        info, data = env.reset()
        record(info, data, 0)
        for tick in range(1, limit + 1):
            start = perf_counter()
            info, data, done = env.step()
            data.update(
                step_us=1e6 * (perf_counter() - start),
                v=info["commanded_linear_velocity"],
                w=info["commanded_angular_velocity"],
            )
            record(info, data, tick)
            if done:
                break
    reason = info["termination_reason"] or "smoke_limit"
    trace = pd.DataFrame(records)
    d = trace.iloc[1:]
    changes = events(trace, reason)
    flags = d[FLAGS].any().to_dict()
    recovered = sum(not r["censored"] for r in changes)

    def mean(key):
        values = [r[key] for r in changes if r[key] is not None]
        return np.mean(values) if values else np.nan

    row = dict(
        **identity,
        **flags,
        steps=len(d),
        termination=reason,
        physical_collision=flags["collision"] or flags["target_collision"],
        safe_completion=int(
            reason == "time_limit" and len(d) == N and not any(flags.values())
        ),
        horizon_following_pct=100 * d.following.sum() / N,
        mae=(d.distance - 1).abs().mean(),
        visible_pct=100 * d.loc[d.visible, "following"].mean(),
        hidden_pct=100 * d.loc[~d.visible, "following"].mean(),
        prediction_mae_m=d.prediction_error_m.mean(),
        hidden_s=(~d.visible).sum() * DT,
        planned_windows=len(s["windows"]),
        planned_ticks=sum(b - a for a, b in s["windows"]),
        encountered=int(bool(changes)),
        losses=len(changes),
        recovered=recovered,
        censored=len(changes) - recovered,
        never_reacquired=int(bool(changes) and not recovered),
        stable_censored=sum(r["stable_censored"] for r in changes),
        horizon_insufficient=int(
            reason == "time_limit"
            and any(r["censored"] or r["stable_censored"] for r in changes)
        ),
        first_reacquired=int(not changes[0]["censored"]) if changes else np.nan,
        reacquisition_rate=recovered / len(changes) if changes else np.nan,
        first_stable=int(changes[0]["stable"] is not None) if changes else np.nan,
        interventions=int(d.intervention.sum()),
        unresolved=int(d.unresolved.sum()),
        **{k: mean(k) for k in ("visibility_s", "reacquire_s", "stable_s", "lost_s")},
        **{k: d[k].mean() for k in ("sensor_us", "control_us", "filter_us", "step_us")},
    )
    assert row["physical_collision"] == any(flags[k] for k in FLAGS[:3])
    return row, trace, [dict(**identity, **item) for item in changes]


def evaluate(folder, scenes, policy, phase, limit=N):
    rows, traces, changes = [], [], []
    for s in scenes:
        if s["phase"] != phase:
            continue
        for label in POLICIES:
            row, trace, items = rollout(folder, s, label, policy, limit)
            rows.append(row)
            traces.append(trace)
            changes.extend(items)
        if len(rows) % 40 == 0:
            print(phase, len(rows) // 4, "scenarios finished", flush=True)
    episodes = pd.DataFrame(rows)
    t = pd.concat(traces, ignore_index=True)
    results = pd.DataFrame(changes, columns=KEYS + EVENTS)
    out = folder / phase
    out.mkdir()
    episodes.to_csv(out / "episodes.csv", index=False)
    t.to_csv(out / "trajectories.csv", index=False)
    transitions = t.visible.ne(t.groupby(KEYS).visible.shift())
    t.loc[transitions, KEYS + ["step", "visible"]].to_csv(
        out / "visibility_events.csv", index=False
    )
    results.to_csv(out / "reacquisition.csv", index=False)
    t.loc[
        ~t.visible,
        KEYS
        + [
            "step",
            "age",
            "estimate_x",
            "estimate_y",
            "uncertainty_m",
            "prediction_error_m",
        ],
    ].to_csv(out / "prediction_diagnostics.csv", index=False)
    return episodes, t, results


def comparisons(e, draws=5000):
    rows = []
    rng = np.random.default_rng(160016)
    if e.duplicated(["scenario", "policy"]).any() or set(e.policy) != set(POLICIES):
        raise ValueError("Invalid policy set")
    for family in ("Hybrid", "Classical"):
        stop, search = [
            e[e.policy == family + "_" + name].set_index("scenario").sort_index()
            for name in ("stop", "search")
        ]
        if len(stop) != e.scenario.nunique() or not stop[
            ["seed", "category", "phase", "encountered"]
        ].equals(search[["seed", "category", "phase", "encountered"]]):
            raise ValueError("Unmatched scenarios or first exposure")
        for metric in (
            "first_reacquired",
            "first_stable",
            "reacquisition_rate",
            "horizon_following_pct",
            "mae",
            "safe_completion",
            "hidden_s",
            "unresolved",
        ):
            diff = (search[metric] - stop[metric]).dropna()
            lo = hi = np.nan
            if len(diff):
                totals = np.zeros(draws)
                for _, part in diff.groupby(stop.category):
                    totals += rng.choice(part.to_numpy(), (draws, len(part))).sum(
                        axis=1
                    )
                lo, hi = np.quantile(totals / len(diff), [0.025, 0.975])
            rows.append(
                dict(
                    family=family,
                    metric=metric,
                    n=len(diff),
                    delta=diff.mean(),
                    low=lo,
                    high=hi,
                )
            )
    return pd.DataFrame(rows)


def summarize(e):
    counts = [
        "planned_windows",
        "planned_ticks",
        "encountered",
        "losses",
        "recovered",
        "censored",
        "never_reacquired",
        "stable_censored",
        "horizon_insufficient",
        "physical_collision",
        *FLAGS[:5],
        "interventions",
        "unresolved",
    ]
    metrics = [
        "safe_completion",
        "horizon_following_pct",
        "mae",
        "visible_pct",
        "hidden_pct",
        "prediction_mae_m",
        "hidden_s",
        "lost_s",
        "visibility_s",
        "reacquire_s",
        "stable_s",
        "first_reacquired",
        "first_stable",
        "reacquisition_rate",
        "sensor_us",
        "control_us",
        "filter_us",
        "step_us",
    ]
    group = e.groupby("policy")
    out = pd.concat(
        [group.size().rename("episodes"), group[counts].sum(), group[metrics].mean()],
        axis=1,
    )
    out["event_rate"] = out.recovered / out.losses.replace(0, np.nan)
    return out


def acceptance(e, paired, smoke):
    decision = {}
    complete = (
        not smoke
        and e.scenario.nunique() == 60
        and not (e.termination == "smoke_limit").any()
    )
    for family in ("Classical", "Hybrid"):
        p = paired[paired.family == family].set_index("metric")
        pair = e[e.policy.str.startswith(family)]
        clean = not pair[["physical_collision", "boundary_violation"]].any().any()
        safe = bool(clean and p.loc["safe_completion", "delta"] >= 0)

        def verdict(metric):
            r = p.loc[metric]
            if not complete or r.n < 2:
                return "not evaluated"
            return (
                "improved" if r.low > 0 else "worse" if r.high < 0 else "inconclusive"
            )

        acquisition = verdict("first_reacquired")
        tracking = verdict("horizon_following_pct")
        decision[family] = dict(
            safety_pass=safe if complete else None,
            reacquisition=acquisition,
            tracking=tracking,
            stable_following=verdict("first_stable"),
            accepted=(
                (safe and acquisition == tracking == "improved") if complete else None
            ),
        )
    return decision


def plots(folder, t, scenes):
    import matplotlib.pyplot as plt

    paths = []
    for category, part in t.groupby("category"):
        # Fixed first seed, including when no loss occurs.
        section = part[part.seed == part.seed.min()]
        s = next(x for x in scenes if x["seed"] == section.seed.iloc[0])
        fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
        ax, dist, visibility, error = axes.flat
        for i, (name, g) in enumerate(section.groupby("policy")):
            time = g.step * DT
            if i == 0:
                ax.plot(g.tx, g.ty, "k--", label="Target")
                for j, obj in enumerate(s["objects"]):
                    x, y = g[f"obs{j}_x"], g[f"obs{j}_y"]
                    ax.plot(x, y, "k:", lw=1)
                    ax.add_patch(
                        plt.Circle(
                            (x.iloc[0], y.iloc[0]),
                            obj["radius"],
                            color="grey",
                            alpha=0.5,
                        )
                    )
            ax.plot(g.x, g.y, label=name)
            dist.plot(time, g.distance)
            visibility.step(time, i + 0.6 * g.visible, where="post")
            visibility.scatter(
                time[g.observed_state == "REACQUIRED"],
                np.full((g.observed_state == "REACQUIRED").sum(), i + 0.6),
                s=24,
            )
            error.plot(time, g.prediction_error_m)
        ax.set(
            xlim=(0, 10), ylim=(0, 10), aspect="equal", xlabel="x (m)", ylabel="y (m)"
        )
        ax.legend(fontsize=7)
        dist.axhspan(0.8, 1.2, alpha=0.12, color="green")
        dist.set(ylabel="Center distance (m)")
        visibility.set(
            yticks=np.arange(4),
            yticklabels=sorted(POLICIES),
            title="High = visible, dot = confirmed return",
        )
        error.set(ylabel="Hidden position error (m)")
        for a in (dist, visibility, error):
            a.set_xlabel("Time (s)")
        fig.suptitle(s["scenario"] + " / " + category)
        path = folder / (category + ".png")
        fig.savefig(path, dpi=120)
        plt.close(fig)
        paths.append(path)
    return paths


def report(folder, parts, initial, start):
    if integrity() != initial:
        raise RuntimeError("Frozen inputs changed")
    config = json.loads((folder / "config.json").read_text())
    manifest_data = json.loads((folder / "scenario_manifest.json").read_text())[
        "scenes"
    ]
    for scene in manifest_data:
        if h.digest(folder / scene["file"]) != scene["sha256"]:
            raise ValueError("World changed")
    smoke = config["smoke"]
    decisions = dict(smoke=smoke, promoted=False, trained=False)
    lines = [
        "Lesson 16 | " + str(folder),
        "SMOKE ONLY" if smoke else "Independent paired evaluation",
        "Ideal center detector. Phase A imposes blackouts. Phase B offers one potential blocker per world with no guaranteed loss.",
        "Hidden LiDAR simulates obstacle disks only. V3 evaluates stop and escape plans. Unresolved means no sampled safe plan.",
        "Window counts apply to A. Encountered counts episodes with loss. Losses merge flicker until three detections confirm return.",
        "Times in seconds from loss to first visibility and confirmation. Stable time runs from confirmation to fifth consecutive in-zone frame.",
        "Success times condition on observed events. Lost time includes censored lower bounds. Never reacquired counts exposed episodes with no return confirmed.",
        "Episode means use available frames, MAE in m. Horizon following divides in-zone ticks by 150, including early failures. Rates are fractions unless marked pct.",
        "Search minus stop, paired 95% percentile intervals (5000 category-stratified samples). First return and stable success use exposed pairs, censoring as failure.",
        "Phase A visibility is scheduled, so faster detector return is not expected. Geometry depends on motion. Degenerate bootstrap intervals cannot establish equivalence.",
        "Acceptance requires both arms free of contacts and boundary violations, no lower safe completion, and positive lower bounds for first return and horizon following. No promotion.",
    ]
    for phase in ("A", "B"):
        e, t, r = parts[phase]
        expected = {s["scenario"] for s in manifest_data if s["phase"] == phase}
        if set(e.scenario) != expected or set(e.phase) != {phase}:
            raise ValueError("Incomplete phase")
        out = folder / phase
        paired = comparisons(e)
        summary = summarize(e)
        by_group = pd.concat(
            {k: summarize(g) for k, g in e.groupby("category")}, names=["category"]
        )
        by_group.to_csv(out / "category_summary.csv")
        summary.to_csv(out / "summary.csv")
        paired.to_csv(out / "paired_comparisons.csv", index=False)
        decisions[phase] = acceptance(e, paired, smoke)
        late = e.loc[e.horizon_insufficient == 1, ["scenario", "policy"]]
        lines.extend(
            [
                "Phase " + phase,
                summary.T.to_string(),
                paired.to_string(index=False),
                by_group[
                    [
                        "episodes",
                        "planned_windows",
                        "encountered",
                        "losses",
                        "recovered",
                        "censored",
                        "horizon_following_pct",
                    ]
                ].to_string(),
                "Insufficient horizon",
                late.to_string(index=False) if len(late) else "None observed",
                json.dumps(decisions[phase], indent=2),
            ]
        )
    h.save(folder / "acceptance.json", decisions)
    lines.append(f"Elapsed {perf_counter()-start:.1f} s")
    (folder / "experimental_report.txt").write_text("\n\n".join(lines), encoding="utf8")
    h.save(
        folder / "integrity.json",
        dict(
            unchanged=True,
            verified=initial,
            files={
                p.relative_to(folder).as_posix(): h.digest(p)
                for p in folder.rglob("*")
                if p.is_file()
            },
        ),
    )
    return decisions


def validate():
    """Counterfactual hidden measurements and a known Euler displacement."""
    assert oc.blocked([0, 0], [2, 0], [1, 0.25], 0.25)
    assert not oc.blocked([0, 0], [2, 0], [3, 0], 0.25)
    raw = np.ones(48, np.float32)
    raw[36:42] = [2 / oc.DISTANCE_SCALE, 0, 0.2 / oc.RELATIVE_VELOCITY_SCALE, 0, 0, 0]
    info = dict(follower_state=[0, 0, 0], target_state=[2, 0, 0])
    o = oc.Observer()
    o.update(raw, True)
    raw[40:42] = [0.3 / oc.V, 0.5 / oc.W]
    frame, visible = oc.detect(raw, info, [], blackout=True)
    raw[:40] = 0
    info["target_state"] = [-5, 2, 1]
    other, _ = oc.detect(raw, info, [], blackout=True)
    np.testing.assert_array_equal(frame, other)
    o.update(frame, visible)
    np.testing.assert_allclose(o.p, oc.v3.rotation(-0.05) @ [1.99, 0], atol=1e-6)
    assert o.recovering and o.sigma > 0
    return "Detector, hidden-input invariance and ego-motion checks passed."

