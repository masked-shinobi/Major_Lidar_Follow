"""Lesson 16B. Frozen safety comparison, separate historical and independent cohorts."""

from collections import Counter
from datetime import datetime
from itertools import islice
from pathlib import Path
from time import perf_counter
from uuid import uuid4
import json
import re

import numpy as np
import pandas as pd

from . import occlusion_safety_replay as diag
from . import occlusion_safety_v4 as safety

a, prev, sim, h = diag.a, diag.prev, diag.sim, diag.h
N, DT = diag.N, diag.DT
STOP, SEARCH, NEW = a.STOP, a.SEARCH, "V4_search"
POLICIES = (STOP, SEARCH, NEW)
GROUPS = ("sudden_stop", "stop_resume", "direction", "close", "blackout", "obstacles")
DRAWS = 5000
AUDIT = h.ROOT / "docs/lesson16b_safety_audit.md"
MARGINS = dict(
    horizon_following_pct=2.0,
    mae=0.05,
    min_clearance=0.02,
    first_reacquired=0.05,
    first_stable=0.05,
    confirmation_cost_s=0.5,
    stable_cost_s=0.75,
)
PROTOCOL = """Compare V4 search with V3 original search. V3 stop is a secondary reference.
Require resolution of the failed replay and no new safety failure on a previously
safe historical pair. Require zero observed candidate physical contacts and
boundary violations and no lower observed safe completion than V3 search.
Use 5000 category-stratified paired scenario resamples and percentile 95% CIs.
Require the adverse overall bound within every margin. Allow three tracking
frames (2 percentage points), 5 cm MAE (one quarter of the zone half-width),
2 cm clearance (less than the V3 2.5 cm sampling buffer), one first confirmation
or stabilization per 20 exposed worlds, 0.5 s confirmation and 0.75 s stability
(the Lesson 16A tolerances). Stability cost starts at loss. Missing milestones
cost 15 s. Use only jointly exposed pairs for recovery, with inconclusive
inference if first exposure differs or fewer than two pairs exist. Conditional
times and category intervals are descriptive. Overall safety and tracking
include unexposed and failed episodes. Zero events cannot prove safety.
No automatic promotion."""
METRICS = list(MARGINS) + [
    "physical_collision",
    "target_contact",
    "static_collision",
    "dynamic_collision",
    "boundary_violation",
    "safe_completion",
    "predicted_min_gap",
    "interventions",
    "unresolved",
    "emergency_stops",
    "avoidance",
    "first_confirmation_s",
    "exposed",
    "inference_us",
    "filter_us",
]


def historical():
    cases = []
    for s in prev.prior.fixed():
        cases.append((h.ROOT, dict(s, windows=[])))
    for folder, prefix, names in [
        (
            prev.PREVIOUS / "held_out",
            "15A",
            ["B_crossing_000", "B_multiple_000", "B_mixed_000"],
        ),
        (a.ARCHIVE, "16", ["A_stop_resume_001", "A_stop_resume_006", "B_moving_030"]),
        (diag.ARCHIVE, "16A", ["A_stop_resume_002", "B_static_000"]),
    ]:
        index = {
            s["scenario"]: s
            for s in json.loads((folder / "scenario_manifest.json").read_text())[
                "scenes"
            ]
        }
        for name in names:
            s = index[name]
            if prefix == "15A":
                s.update(phase="D", windows=[])  # Original full visibility
            cases.append((folder, dict(s, scenario=prefix + "_" + name)))
    return cases


def history():
    lock = json.loads((diag.ARCHIVE / "integrity.json").read_text())
    if not lock["unchanged"] or prev.integrity() != lock["verified"]["frozen"]:
        raise ValueError("Frozen inputs changed")
    for name, digest in lock["files"].items():
        if h.digest(diag.ARCHIVE / name) != digest:
            raise ValueError(name)
    for name, digest in lock["verified"]["sha256"].items():
        if name.endswith(".py") and h.digest(Path(name)) != digest:
            raise ValueError(name)
    files = [
        AUDIT,
        Path(__file__),
        Path(diag.__file__),
        Path(safety.__file__),
        diag.ARCHIVE / "integrity.json",
    ]
    files.extend((h.ROOT / "models").rglob("*.zip"))
    files.extend(
        p
        for p in (h.ROOT / "notebooks").rglob("*.ipynb")
        if not p.name.startswith("20_") and ".ipynb_checkpoints" not in p.parts
    )
    for root, s in historical():
        files.append(root / s["file"])
        if root != h.ROOT:
            files.append(root / "scenario_manifest.json")
    return {str(p): h.digest(p) for p in files}


def close_scene(seed):
    rng = np.random.default_rng(seed)
    # Oblique passes near the follower. No initial overlap or boundary clipping.
    for _ in range(500):
        f = rng.uniform(3.5, 6.5, 2)
        bearing = rng.uniform(-np.pi, np.pi)
        target = f + diag.v3.rotation(bearing) @ [rng.uniform(0.9, 1.35), 0.0]
        yaw = bearing + rng.choice([-1, 1]) * rng.uniform(1.25, 2.15)
        target = [*target, float(np.arctan2(np.sin(yaw), np.cos(yaw)))]
        commands = np.tile([rng.uniform(0.18, 0.32), rng.uniform(-0.22, 0.22)], (N, 1))
        path = sim.robot_path(target, commands)
        if sim.inside(path, 0.55) and sim.separation(path, f) > 0.55:
            return dict(
                seed=seed,
                category="close",
                phase="A",
                objects=[],
                target=target,
                follower=[*f, bearing],
                commands=commands.tolist(),
                events={},
                windows=[],
            )
    raise ValueError(seed)


def validate(s):
    f = np.array(s["follower"][:2])
    commands = np.array(s["commands"])
    t = sim.robot_path(s["target"], commands)
    if commands.shape != (N, 2) or not np.all(
        (commands >= [0, -1.5]) & (commands <= [0.6, 1.5])
    ):
        raise ValueError("Motion")
    if s["category"] == "close":
        ok = (
            not s["objects"]
            and sim.inside(t, 0.55)
            and sim.inside(f, 0.55)
            and sim.separation(t, f) > 0.55
            and 0.9 <= np.linalg.norm(t[0] - f) <= 1.35
        )
    else:
        ok = sim.valid(f, t, s["objects"])
    if not ok or not all(0 < start < end <= N for start, end in s["windows"]):
        raise ValueError(s["seed"])


def design(smoke=False):
    base = 21600000 if smoke else 20600000
    spec = sim.Design(per_a=20, per_b=10, seed_a=base, seed_b=base + 1000)
    groups = {k: [] for k in GROUPS}
    for s in sim.generate(spec):
        k = s["category"]
        s["windows"] = []
        if k == "constant":
            tick = int(np.random.default_rng(s["seed"]).integers(25, 81))
            s["commands"][tick:] = [[0.0, 0.0]] * (N - tick)
            s["events"] = {str(tick + 1): "stop"}
            k = "sudden_stop"
        elif k in ("crossing", "mixed"):
            k = "obstacles"
        elif k not in ("stop_resume", "direction"):
            continue
        groups[k].append(s)
    groups["close"] = [close_scene(base + 2000 + i) for i in range(20)]
    extra = sim.Design(per_a=20, seed_a=base + 3000, seed_b=base + 4000)
    for i, s in enumerate(islice(sim.generate(extra), 40, 60)):
        resume = next(int(k) for k, v in s["events"].items() if v == "resume")
        start = resume - (3 + i % 6)
        s["windows"] = [[start, start + (10, 15, 20, 25)[i % 4]]]
        groups["blackout"].append(s)
    seeds = set()
    signatures = set()
    for path in prev.ROOT.rglob("scenario_manifest.json"):
        if path.relative_to(prev.ROOT).parts[0].startswith("target_occlusion_safety_"):
            continue
        for historic in json.loads(path.read_text())["scenes"]:
            seeds.add(historic["seed"])
            if "commands" in historic:
                signatures.add(prev.prior.signature(historic))
    for path in (h.ROOT / "models").rglob("config.json"):
        seeds.update(map(int, re.findall(r'"seed"\s*:\s*(\d+)', path.read_text())))
    scenes = []
    for k, group in groups.items():
        if len(group) != 20:
            raise ValueError(k)
        for i, s in enumerate(group):
            # A denotes a scheduled loss to Lesson 16A metrics. D is full visibility.
            if s["phase"] == "A" and not s["windows"]:
                s["phase"] = "D"
            s.update(scenario=f"{k}_{i:03}", category=k)
            validate(s)
            signature = prev.prior.signature(s)
            if signature in signatures or s["seed"] in seeds:
                raise ValueError("Repeated seed or scene")
            seeds.add(s["seed"])
            signatures.add(signature)
            if not smoke or i == 0:
                scenes.append(s)
    return scenes


def prepare(smoke=False):
    import torch

    torch.set_num_threads(1)
    hashes = history()
    model = prev.prior.ev.frozen()
    name = "target_occlusion_safety_" + ("smoke_" if smoke else "")
    folder = prev.ROOT / (
        name + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:8]
    )
    folder.mkdir()
    (folder / "root_cause_audit.md").write_bytes(AUDIT.read_bytes())
    config = dict(
        smoke=smoke,
        horizon=N,
        limit=85 if smoke else N,
        dt=DT,
        policies=POLICIES,
        checkpoint=str(h.FILES[h.HYBRID]),
        training_steps=80000,
        observer=vars(prev.CFG),
        restart_guard=dict(
            stationary_mps=1e-5,
            outward_mps=diag.v3.Forecast().static_threshold,
            max_speed=diag.v3.V,
            min_radial_fraction=0.5,
        ),
        inputs=prev.integrity(),
        draws=DRAWS,
        bootstrap_seed=160216,
        protocol=PROTOCOL,
        margins=MARGINS,
        category_order=GROUPS,
        threads=1,
    )
    h.save(folder / "config.json", config)
    scenes = prev.manifest(folder, design(smoke))
    h.save(
        folder / "historical_manifest.json",
        dict(
            failed=diag.failed_scene(),
            cases=[dict(root=str(root), scene=s) for root, s in historical()],
        ),
    )
    hashes.update(
        {
            str(folder / file): h.digest(folder / file)
            for file in [
                "config.json",
                "scenario_manifest.json",
                "historical_manifest.json",
                "root_cause_audit.md",
            ]
        }
    )
    h.save(folder / "registered.json", hashes)
    return folder, model, scenes, hashes


def verify(folder, hashes):
    if hashes != json.loads((folder / "registered.json").read_text()):
        raise ValueError("Registration changed")
    for path, digest in hashes.items():
        if h.digest(Path(path)) != digest:
            raise ValueError(path)
    cfg = json.loads((folder / "config.json").read_text())
    if (
        cfg["margins"] != MARGINS
        or cfg["protocol"] != PROTOCOL
        or cfg["draws"] != DRAWS
    ):
        raise ValueError("Criteria changed")
    return cfg


def save(out, rows, traces, events):
    out.mkdir()
    episodes = pd.DataFrame(rows)
    t = pd.concat(traces, ignore_index=True)
    episodes.to_csv(out / "episodes.csv", index=False)
    t.to_csv(out / "trajectories.csv", index=False)
    t.loc[(t.intervention == True) | (t.unresolved == True)].to_csv(
        out / "interventions.csv", index=False
    )
    pd.DataFrame(events, columns=prev.KEYS + prev.EVENTS).to_csv(
        out / "recovery.csv", index=False
    )
    episodes.loc[
        episodes.physical_collision | episodes.boundary_violation | episodes.target_lost
    ].to_csv(out / "failures.csv", index=False)
    return episodes, t


def diagnostics(folder, policy):
    before, traces, branches = diag.reproduce(policy)
    after, trace, events = diag.rollout(
        diag.ARCHIVE,
        diag.failed_scene(),
        NEW,
        policy,
        candidate_env=safety.CandidateEnv,
    )
    for name, part in traces.groupby("policy"):
        keys = {k: part[k].iloc[0] for k in prev.KEYS}
        events.extend(dict(**keys, **event) for event in prev.events(part, "collision"))
    out = folder / "replay"
    e, t = save(out, [*before.to_dict("records"), after], [traces, trace], events)
    branches.to_csv(out / "avoidance_witnesses.csv", index=False)
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(14, 4), layout="constrained")
    for label, part in t.groupby("policy"):
        part = part[part.step >= 50]
        axes[0].plot(part.x, part.y, label=label)
        axes[1].plot(part.time_s, part.gap, label=label)
        axes[2].plot(part.time_s, part.yaw, label=label)
    axes[0].plot(trace.tx.iloc[50:], trace.ty.iloc[50:], "k--", label="Target")
    axes[0].set(aspect="equal", xlabel="x (m)", ylabel="y (m)")
    axes[0].legend(fontsize=7)
    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].set(ylabel="Target clearance (m)")
    axes[2].set(ylabel="Follower heading (rad)")
    for ax in axes[1:]:
        ax.axvspan(5.8, 7.3, color="grey", alpha=0.18)
        ax.set_xlabel("Time (s)")
        ax.set_xlim(5, 9)
    fig.savefig(out / "collision_replay.png", dpi=130)
    plt.close(fig)
    fig, axes = plt.subplots(2, 1, figsize=(9, 5), layout="constrained", sharex=True)
    for ax, label in zip(axes, [SEARCH, NEW]):
        d = t[(t.policy == label) & (t.step >= 50)]
        ax.plot(d.time_s, d.gap, label="Actual endpoint")
        ax.plot(d.time_s, d.forecast_next, "--", label="V3 predicted endpoint")
        ax.plot(d.time_s, d.forecast_min, ":", label="V3 predicted minimum")
        ax.axvspan(5.8, 7.3, color="grey", alpha=0.18)
        ax.axhline(0, lw=0.8, color="black")
        ax.set(title=label, ylabel="Gap (m)", xlim=(5, 9))
    axes[0].legend(fontsize=8)
    axes[1].set_xlabel("Time (s)")
    fig.savefig(out / "clearance.png", dpi=130)
    plt.close(fig)
    return e


def run_cases(folder, policy, cases, labels, limit, out):
    rows, traces, events = [], [], []
    for i, (root, s) in enumerate(cases, 1):
        for label in labels:
            row, t, r = diag.rollout(
                root,
                s,
                label,
                policy,
                limit,
                safety.CandidateEnv if label == NEW else None,
            )
            rows.append(row)
            traces.append(t)
            events.extend(r)
        if i % 10 == 0:
            print(out, i, "worlds complete", flush=True)
    return save(folder / out, rows, traces, events)[0]


def regressions(folder, policy):
    return run_cases(folder, policy, historical(), (SEARCH, NEW), N, "historical")


def stress(folder, policy, scenes, hashes):
    config = verify(folder, hashes)
    if scenes != json.loads((folder / "scenario_manifest.json").read_text())["scenes"]:
        raise ValueError("World list changed")
    return run_cases(
        folder,
        policy,
        [(folder, s) for s in scenes],
        POLICIES,
        config["limit"],
        "stress",
    )


def summary(e):
    counts = [
        "physical_collision",
        "target_contact",
        "static_collision",
        "dynamic_collision",
        "boundary_violation",
        "interventions",
        "unresolved",
        "emergency_stops",
        "avoidance",
        "restart_alerts",
        "restart_overrides",
        "exposed",
        "losses",
        "recovered",
        "never_reacquired",
        "censored",
        "stable_censored",
    ]
    g = e.groupby("policy")
    means = [k for k in METRICS if k not in counts] + [
        "first_visibility_s",
        "confirmation_to_stable_s",
        "step_us",
    ]
    result = pd.concat(
        [
            g.size().rename("n"),
            g[counts].sum(),
            g[means].mean(),
            g.min_clearance.min().rename("worst_clearance"),
        ],
        axis=1,
    )
    result["event_recovery_rate"] = result.recovered / result.losses.replace(0, np.nan)
    return result


def compare(e):
    if (
        set(e.policy) != set(POLICIES)
        or e.duplicated(["scenario", "policy"]).any()
        or not e.groupby("scenario").size().eq(3).all()
        or e.groupby("scenario")[["category", "seed"]].nunique().ne(1).any().any()
    ):
        raise ValueError("Unpaired worlds")
    rng = np.random.default_rng(160216)
    rows = []
    for category, group in [("overall", e), *e.groupby("category")]:
        tables = {
            k: g.set_index("scenario").sort_index() for k, g in group.groupby("policy")
        }
        for label, ref in ((NEW, SEARCH), (NEW, STOP), (SEARCH, STOP)):
            x, y = tables[label], tables[ref]
            mismatch = int((x.first_loss.fillna(-1) != y.first_loss.fillna(-1)).sum())
            for k in METRICS:
                diff = (x[k].astype(float) - y[k].astype(float)).dropna()
                lo = hi = np.nan
                if len(diff):
                    sums = np.zeros(DRAWS)
                    for _, d in diff.groupby(x.category):
                        sums += rng.choice(d.values, (DRAWS, len(d))).sum(1)
                    lo, hi = np.quantile(sums / len(diff), [0.025, 0.975])
                rows.append(
                    dict(
                        category=category,
                        policy=label,
                        reference=ref,
                        metric=k,
                        n=len(diff),
                        delta=diff.mean(),
                        low=lo,
                        high=hi,
                        exposure_mismatch=mismatch,
                    )
                )
    return pd.DataFrame(rows)


def decision(replay, reg, e, p, smoke):
    replay_ok = bool(replay.set_index("policy").loc[NEW, "safe_completion"])
    baseline = reg.pivot(index="scenario", columns="policy", values="safe_completion")
    if baseline.isna().any().any() or set(baseline.index) != {
        s["scenario"] for _, s in historical()
    }:
        raise ValueError("Incomplete historical pairs")
    regressions = baseline.index[
        (baseline[SEARCH] == 1) & (baseline[NEW] != 1)
    ].tolist()
    result = dict(
        smoke=smoke,
        promoted=False,
        trained=False,
        replay_resolved=replay_ok,
        historical_regressions=regressions,
    )
    if smoke:
        return dict(**result, status="independent evaluation pending", accepted=None)
    if (
        Counter(e.category) != {k: 60 for k in GROUPS}
        or (e.termination == "smoke_limit").any()
    ):
        raise ValueError("Incomplete stress evaluation")
    g = summary(e)
    safety_ok = bool(
        replay_ok
        and not regressions
        and g.loc[NEW, "physical_collision"] == 0
        and g.loc[NEW, "boundary_violation"] == 0
        and g.loc[NEW, "safe_completion"] >= g.loc[SEARCH, "safe_completion"]
    )
    q = p[
        (p.category == "overall") & (p.policy == NEW) & (p.reference == SEARCH)
    ].set_index("metric")
    matched = bool(
        q.exposure_mismatch.max() == 0 and q.loc["first_reacquired", "n"] >= 2
    )
    passes, harms = {}, []
    for k, m in MARGINS.items():
        lo, hi = q.loc[k, ["low", "high"]]
        if k in ("mae", "confirmation_cost_s", "stable_cost_s"):
            lo, hi = -hi, -lo
        passes[k] = bool(lo >= -m)
        if hi < -m:
            harms.append(k)
    status = (
        "safety failed"
        if not safety_ok
        else (
            "inconclusive"
            if not matched
            else (
                "degradation"
                if harms
                else "supported" if all(passes.values()) else "inconclusive"
            )
        )
    )
    return dict(
        **result,
        status=status,
        accepted=status == "supported",
        safety_pass=safety_ok,
        matched=matched,
        margins_met=passes,
        demonstrated_harm=harms,
    )


def report(folder, hashes, replay, reg, e, start):
    import matplotlib.pyplot as plt

    cfg = verify(folder, hashes)
    if any(hashes.get(k) != v for k, v in history().items()):
        raise ValueError("Historical inputs changed")
    scenes = json.loads((folder / "scenario_manifest.json").read_text())["scenes"]
    if set(zip(e.scenario, e.seed, e.category)) != {
        (s["scenario"], s["seed"], s["category"]) for s in scenes
    }:
        raise ValueError("Stress cohort mismatch")
    for s in scenes:
        if h.digest(folder / s["file"]) != s["sha256"]:
            raise ValueError("Changed YAML")
    g = summary(e)
    cats = pd.concat(
        {k: summary(part) for k, part in e.groupby("category")}, names=["category"]
    )
    p = compare(e)
    result = decision(replay, reg, e, p, cfg["smoke"])
    g.to_csv(folder / "overall.csv")
    cats.to_csv(folder / "categories.csv")
    p.to_csv(folder / "paired_comparisons.csv", index=False)
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), layout="constrained", sharex=True)
    for ax, k, title in zip(
        axes,
        ["physical_collision", "min_clearance", "horizon_following_pct"],
        ["Collision episodes", "Mean minimum clearance (m)", "Horizon following (%)"],
    ):
        cats[k].unstack().reindex(columns=POLICIES).plot.bar(
            ax=ax, color=["#526478", "#b36d29", "#008573"], rot=15
        )
        ax.set(ylabel=title, xlabel="")
        if ax != axes[0]:
            ax.get_legend().remove()
    fig.savefig(folder / "comparison.png", dpi=130)
    plt.close(fig)
    h.save(folder / "acceptance.json", result)
    fields = [
        "scenario",
        "policy",
        "steps",
        "physical_collision",
        "boundary_violation",
        "safe_completion",
        "min_clearance",
        "horizon_following_pct",
        "interventions",
        "unresolved",
        "restart_alerts",
    ]
    lines = [
        "Lesson 16B | " + str(folder),
        (
            "SMOKE ONLY. No independent inference. Completion is undefined at the shortened cutoff."
            if cfg["smoke"]
            else "Independent evaluation"
        ),
        AUDIT.read_text(),
        PROTOCOL,
        json.dumps(MARGINS, indent=2),
        "Diagnostic replay",
        replay[fields].to_string(index=False),
        "Historical regressions",
        reg[fields].to_string(index=False),
        "Fresh scenarios",
        g.T.to_string(),
        cats[
            [
                "n",
                "physical_collision",
                "boundary_violation",
                "safe_completion",
                "min_clearance",
                "horizon_following_pct",
                "exposed",
                "recovered",
            ]
        ].to_string(),
        "First recovery outcomes require exposure. Costs include a 15 s failure penalty. Actual times condition on observed events.",
        "Tracking uses 150 ticks including early exits. Clearance includes follower swept disk gaps and wall clearance. Predicted minimum is V3 target gap.",
        "Unresolved counts are V3 feasibility flags. Restart alerts count reachable disk overlap for a stationary follower, not certified escapes.",
        "Inference and filter times are microseconds per executed tick, including zero inference while hidden. Shadow diagnostics excluded.",
        "Paired deltas are policy minus reference. Per-category comparisons are in paired_comparisons.csv.",
        p[(p.category == "overall") & (p.reference == SEARCH)].to_string(index=False),
        "Individual stress failures",
        e[e.physical_collision | e.boundary_violation | e.target_lost][
            fields
        ].to_string(index=False),
        json.dumps(result, indent=2),
        f"Elapsed {perf_counter()-start:.1f} s",
    ]
    (folder / "experimental_report.txt").write_text("\n\n".join(lines), encoding="utf8")
    h.save(
        folder / "integrity.json",
        dict(
            unchanged=True,
            verified=hashes,
            files={
                f.relative_to(folder).as_posix(): h.digest(f)
                for f in folder.rglob("*")
                if f.is_file()
            },
        ),
    )
    return result
