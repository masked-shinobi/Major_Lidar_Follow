"""Lesson 17. Paired component ablations of the frozen simulation stack."""

from dataclasses import asdict
from datetime import datetime
from math import comb
from pathlib import Path
from time import perf_counter
from uuid import uuid4
import json
import re

import numpy as np
import pandas as pd

from . import robust_occlusion_eval as prev
from . import architecture_ablation_plots as figures

d, old, h, sim = prev.d, prev.d.old, prev.h, prev.sim
v5, v4, v3 = prev.v5, prev.v5.v4, prev.v5.v3
N, DT = prev.N, prev.DT
ROOT = prev.prev.ROOT
PRIOR = ROOT / "target_occlusion_robust_20261220_191558_157cc877"
DOC = h.ROOT / "docs/final_hybrid_architecture.md"
CLASSICAL, V3, V4, STOP, FULL = ARMS = (
    "Classical V5",
    "Hybrid V3",
    "Hybrid V4",
    "Hybrid V5 Stop",
    "Hybrid V5 Full",
)
SPECS = {
    CLASSICAL: (False, "search", "V5"),
    V3: (True, "search", "V3"),
    V4: (True, "search", "V4"),
    STOP: (True, "stop", "V5"),
    FULL: (True, "search", "V5"),
}
CATEGORIES = (
    "Empty",
    "Single static",
    "Multiple static",
    "Dynamic",
    "Varied motion",
    "Occlusion",
)
PAIRS = {"A": (FULL, CLASSICAL), "B": (FULL, STOP), "C": (V4, V3), "D": (FULL, V4)}
MARGINS = dict(prev.MARGINS)
PRIMARY = {
    "A": ["horizon_following_pct"],
    "B": ["horizon_following_pct", "first_stable"],
    "C": ["physical_collision", "min_clearance"],
    "D": ["physical_collision", "min_clearance"],
}
FAMILY = sum(map(len, PRIMARY.values()))
DRAWS = 5000
BOOT = 170022
BASE = 41700000
SMOKE_BASE = 42700000
COUNTS = [
    "physical_collision",
    "target_contact",
    "static_collision",
    "dynamic_collision",
    "boundary_violation",
    "target_lost",
    "safe_completion",
    "exposed",
    "losses",
    "recovered",
    "censored",
    "never_reacquired",
    "stable_censored",
    "horizon_censored",
    "interventions",
    "unresolved",
    "emergency_stops",
    "avoidance",
    "stopped_ticks",
    "restart_alerts",
    "restart_overrides",
    "reserve_actions",
]
RECOVERY = [
    "first_reacquired",
    "first_stable",
    "first_confirmation_s",
    "confirmation_to_stable_s",
    "first_visibility_s",
    "confirmation_cost_s",
    "stable_cost_s",
    "event_rate",
]
METRICS = (
    COUNTS
    + RECOVERY
    + [
        "horizon_following_pct",
        "executed_pct",
        "mae",
        "distance_sd_m",
        "stable_following_pct",
        "longest_run_s",
        "min_clearance",
        "predicted_min_gap",
        "min_target_gap",
        "mean_abs_residual_v",
        "mean_abs_residual_w",
        "clip_delta_v",
        "clip_delta_w",
        "smooth_v",
        "smooth_w",
        "intervention_pct",
        "unresolved_pct",
        "emergency_pct",
        "inference_us",
        "inference_active_us",
        "filter_us",
        "sensor_us",
        "control_us",
        "step_us",
        "wall_us",
        "reward_sum",
    ]
)
BINARY = {
    "safe_completion",
    "physical_collision",
    "boundary_violation",
    "target_contact",
    "static_collision",
    "dynamic_collision",
    "first_reacquired",
    "first_stable",
    "exposed",
    "never_reacquired",
    "target_lost",
}
PROTOCOL = """Predeclared contrasts use test minus reference. A estimates the incremental
residual effect on horizon following across all worlds. B uses the occlusion
category for horizon following and first-loss stable recovery. C and D test
physical collision probability and mean minimum clearance across all worlds.
Use 5000 paired bootstrap resamples within category and two-sided 95% percentile
intervals. Seven primary tests share Bonferroni family error 0.05. Use adjusted
percentile intervals for continuous endpoints and exact two-sided paired
discordance tests for binary endpoints. Other intervals are descriptive.
Require at least two paired observations. Pairwise SD and Cohen dz use ddof=1.
A zero SD gives undefined dz. Constant bootstrap intervals cannot prove equivalence.
Practical thresholds are 2 following points, 0.05 stable success, 0.02 m clearance
and one collision per 120 worlds. Require the favorable adjusted bound to exceed
the threshold for practical improvement. For binary outcomes also require the
exact test. Negative supported effects are degradation. Otherwise inconclusive.
A positive component conclusion requires a supported primary improvement, no
supported primary degradation, zero contacts or boundary violations in the test
arm, no lower observed completion and all applicable 95% non-degradation bounds
within the seven inherited margins in the primary scope. Different first loss
exposure or fewer than two recovery pairs makes recovery non-degradation
inconclusive. Conditional times require joint successes. Missing first milestones
after loss cost 15 s. Unexposed recovery metrics are undefined. Safety and
horizon tracking retain every world. No controller acceptance or promotion."""


def controller(label, policy):
    learned, strategy, version = SPECS[label]
    if learned and policy is None:
        raise ValueError("Frozen policy required")
    fn = policy if learned else None
    if version == "V3":
        return old.Controller(fn, strategy)
    if version == "V4":
        return v4.Guarded(fn, strategy)
    ctrl = v5.Reserve(fn)
    # Reserve initializes search. Controller.command reads this instance field
    # on every loss, before V3 and both higher-priority safety overlays.
    ctrl.strategy = strategy
    return ctrl


class AblationEnv(old.VisibilityEnv):
    def __init__(self, task, scene, policy, label):
        super().__init__(task, scene, policy, SPECS[label][1])
        self.label = label

    def reset(self):
        self.tick = 0
        self.control = controller(self.label, self.args[0])
        raw, info = self.task.reset(seed=self.scene["seed"])
        if raw.shape != (48,) or not self.task.observation_space.contains(raw):
            raise ValueError("Incompatible task observation")
        return info, self._sense(raw, info)


def compatibility():
    path = h.FILES[h.HYBRID]
    frozen = prev.prev.integrity()
    if h.digest(path) != frozen["lock"]["v2"]["model"]:
        raise ValueError("Checkpoint hash changed")
    model = h.SAC.load(str(path), device="cpu")
    if (
        model.num_timesteps,
        model._n_updates,
        model.observation_space.shape,
        model.action_space.shape,
    ) != (80000, 19750, (50,), (2,)):
        raise ValueError("Checkpoint architecture or training count mismatch")
    if (v3.V, v3.W, h.SHIELD.linear, h.SHIELD.angular, N, DT) != (
        0.6,
        1.5,
        0.1,
        0.3,
        150,
        0.1,
    ):
        raise ValueError("Physical configuration changed")

    def policy(x):
        if not model.observation_space.contains(x):
            raise ValueError("Incompatible SAC observation")
        action = model.predict(x, deterministic=True)[0]
        if not model.action_space.contains(action):
            raise ValueError("Incompatible SAC action")
        return action

    a = np.ones(48, np.float32)
    a[36:42] = [1.7 / old.DISTANCE_SCALE, 0.4 / old.DISTANCE_SCALE, 0, 0, 0, 0]
    instances = [controller(label, policy) for label in ARMS]
    for field in ("observer", "tracker"):
        if len({id(getattr(x, field)) for x in instances}) != 5:
            raise ValueError("Shared controller state")
    for label, x in zip(ARMS, instances):
        learned, strategy, version = SPECS[label]
        if (
            type(x)
            != {"V3": old.Controller, "V4": v4.Guarded, "V5": v5.Reserve}[version]
            or x.shield != h.SHIELD
        ):
            raise ValueError(label)
        x.observe(a, True)
        sent, info = x.command()
        features = np.r_[a, old.obstacle_aware_controller(a[:42])]
        expected = policy(features) if learned else np.zeros(2)
        np.testing.assert_array_equal(
            [info["residual_v"], info["residual_w"]], expected
        )
        if not model.action_space.contains(sent):
            raise ValueError(label)
        x.observe(a, False)
        _, loss = x.command()
        if (
            loss["proposed_v"] != 0
            or (loss["proposed_w"] == 0) != (strategy == "stop")
            or loss["residual_v"] != 0
            or loss["residual_w"] != 0
        ):
            raise ValueError("Incompatible loss behavior: " + label)
    return policy, dict(
        checkpoint=str(path),
        sha256=h.digest(path),
        steps=model.num_timesteps,
        updates=model._n_updates,
        actor=str(model.actor),
        critic=str(model.critic),
        observation=str(model.observation_space),
        action=str(model.action_space),
        parameters=h.CONFIG["parameters"],
        training_reward=h.CONFIG["rewards"]["Hybrid"],
        evaluation_reward=asdict(h.COMMON),
        shield=asdict(h.SHIELD),
        forecast=asdict(v3.Forecast()),
        recovery=asdict(prev.prev.CFG),
        world=str(h.WORLD_PATHS[5]),
        configurations={
            k: dict(residual=v[0], strategy=v[1], filter=v[2], compatible=True)
            for k, v in SPECS.items()
        },
    )


def parameters(smoke):
    base = SMOKE_BASE if smoke else BASE
    return dict(
        base=base,
        generator=asdict(
            sim.Design(per_a=60, per_b=5, seed_a=base, seed_b=base + 1000)
        ),
        static="constant indices 0..59 by i modulo 3 (0, 1, 3 disks)",
        dynamic="5 each single, crossing, multiple and mixed, full detection",
        varied="first 5 each gradual, stop_resume, sudden and direction (0,1,3,0,1 disks)",
        occlusion="stop_resume indices 5..14. Start resume tick minus 4, length 5/15/25 cyclic. Geometric indices 0..4 and 30..34 with base +2000",
        horizon=N,
        dt=DT,
        nominal_target=[0.25, 0.2],
        geometry="World 05 and sim.valid, see architecture document",
        smoke_selection=(
            "first per category plus both geometric types" if smoke else None
        ),
    )


def design(smoke=False):
    params = parameters(smoke)
    groups = {k: [] for k in CATEGORIES}
    for s in sim.generate(sim.Design(**params["generator"])):
        kind = s["category"]
        i = int(s["scenario"].split("_")[-1])
        s.update(motion=kind, phase="D", windows=[])
        if kind == "constant":
            cat = CATEGORIES[i % 3]
        elif kind in sim.GROUPS["B"]:
            cat = "Dynamic"
        elif i < 5:
            cat = "Varied motion"
        elif kind == "stop_resume" and i < 15:
            cat = "Occlusion"
            k = int(next(k for k, v in s["events"].items() if v == "resume")) - 4
            s.update(phase="A", windows=[[k, k + (5, 15, 25)[(i - 5) % 3]]])
        else:
            continue
        groups[cat].append(s)
    for i in [*range(5), *range(30, 35)]:
        s = prev.prev.geometric(i, params["base"] + 2000)
        s["motion"] = s["category"] + "_los"
        groups["Occlusion"].append(s)
    used = set()
    known = set()
    for path in ROOT.rglob("scenario_manifest.json"):
        if path.relative_to(ROOT).parts[0].startswith("target_occlusion_ablation_"):
            continue
        for archived in json.loads(path.read_text())["scenes"]:
            used.add(archived["seed"])
            if "commands" in archived:
                known.add(prev.prev.prior.signature(archived))
    for path in (h.ROOT / "models").rglob("config.json"):
        used.update(map(int, re.findall(r'"seed"\s*:\s*(\d+)', path.read_text())))
    scenes = []
    for cat, group in groups.items():
        if len(group) != 20:
            raise ValueError(cat)
        for i, s in enumerate(group):
            s.update(category=cat, scenario=f"{cat.lower().replace(' ','_')}_{i:03}")
            prev.b.validate(s)
            sig = prev.prev.prior.signature(s)
            if s["seed"] in used or sig in known:
                raise ValueError("Historical seed or geometry overlap")
            used.add(s["seed"])
            known.add(sig)
            if not smoke or i == 0 or (cat == "Occlusion" and i in (10, 15)):
                scenes.append(s)
    return scenes


def archive_hashes():
    prior = json.loads((PRIOR / "integrity.json").read_text())
    if not prior["unchanged"]:
        raise ValueError("Lesson 16C archive not verified")
    for relative, digest in prior["files"].items():
        if h.digest(PRIOR / relative) != digest:
            raise ValueError(relative)
    paths = [
        Path(__file__),
        Path(figures.__file__),
        DOC,
        PRIOR / "integrity.json",
        h.MODELS / "config.json",
        h.WORLD_PATHS[5],
    ]
    for name, digest in prior["verified"].items():
        if (
            Path(name).suffix in (".py", ".zip", ".yaml")
            and h.digest(Path(name)) != digest
        ):
            raise ValueError(name)
    paths.extend((h.ROOT / "src").rglob("*.py"))
    paths.extend((h.ROOT / "models").rglob("*.zip"))
    paths.extend(
        p
        for p in (h.ROOT / "notebooks").rglob("*.ipynb")
        if not p.name.startswith("22_") and ".ipynb_checkpoints" not in p.parts
    )
    return {str(p): h.digest(p) for p in paths}


def prepare(smoke=False):
    import torch

    torch.set_num_threads(1)
    initial = archive_hashes()
    name = "target_occlusion_ablation_" + ("smoke_" if smoke else "")
    folder = ROOT / (name + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:8])
    folder.mkdir()
    try:
        policy, architecture = compatibility()
    except Exception as exc:
        h.save(
            folder / "architecture_manifest.json",
            dict(compatible=False, error=str(exc)),
        )
        raise RuntimeError(f"Incompatible configuration. See {folder}") from exc
    h.save(folder / "architecture_manifest.json", dict(compatible=True, **architecture))
    cfg = dict(
        smoke=smoke,
        limit=85 if smoke else N,
        design=parameters(smoke),
        arms=ARMS,
        pairs=PAIRS,
        primary=PRIMARY,
        margins=MARGINS,
        protocol=PROTOCOL,
        draws=DRAWS,
        seed=BOOT,
        threads=1,
        device="cpu",
    )
    h.save(folder / "config.json", cfg)
    scenes = prev.prev.manifest(folder, design(smoke))
    for name in ("config.json", "architecture_manifest.json", "scenario_manifest.json"):
        initial[str(folder / name)] = h.digest(folder / name)
    h.save(folder / "registered.json", initial)
    return folder, policy, scenes, initial


def verify(folder, initial):
    if initial != json.loads((folder / "registered.json").read_text()):
        raise ValueError("Registration changed")
    for name, digest in initial.items():
        if h.digest(Path(name)) != digest:
            raise ValueError(name)
    cfg = json.loads((folder / "config.json").read_text())
    if (
        cfg["protocol"] != PROTOCOL
        or cfg["draws"] != DRAWS
        or cfg["primary"] != PRIMARY
        or cfg["margins"] != MARGINS
        or cfg["seed"] != BOOT
    ):
        raise ValueError("Protocol changed")
    return cfg


def augment(row, t):
    part = t.iloc[1:]
    if not np.isfinite(part[["v", "w", "residual_v", "residual_w"]].values).all():
        raise ValueError("Nonfinite actuator values")
    active = part.recovery.eq(False)
    silence = ~active if row["policy"] != CLASSICAL else np.ones(len(part), bool)
    if (
        part.loc[silence, ["residual_v", "residual_w", "inference_us"]]
        .ne(0)
        .any()
        .any()
    ):
        raise ValueError("Residual isolation violated")
    if (
        row["policy"] == STOP
        and part.loc[~active, ["proposed_v", "proposed_w"]].ne(0).any().any()
    ):
        raise ValueError("Stop proposal violated")
    if not (
        part.v.between(0, v3.V + 1e-6).all() and part.w.abs().le(v3.W + 1e-6).all()
    ):
        raise ValueError("Physical bounds")
    for k in ("v", "w"):
        row["mean_abs_residual_" + k] = part["scaled_residual_" + k].abs().mean()
        row["clip_delta_" + k] = (
            (part["proposed_" + k] - part["base_" + k]).where(active, 0).abs().mean()
        )
        row["smooth_" + k] = np.abs(np.diff(np.r_[0.0, part[k].values])).mean()
    streak = longest = stable = 0
    for hit in part.following:
        streak = streak + 1 if hit else 0
        stable += int(streak >= prev.prev.CFG.stable_ticks)
        longest = max(longest, streak)
    row.update(
        distance_sd_m=part.distance.std(ddof=1),
        executed_pct=100 * part.following.mean(),
        stable_following_pct=100 * stable / N,
        longest_run_s=longest * DT,
        event_rate=row["recovered"] / row["losses"] if row["losses"] else np.nan,
        reward_sum=part.reward.sum(),
        inference_active_us=part.loc[part.inference_us > 0, "inference_us"].mean(),
        reserve_actions=int(part.v5_override.sum()) if "v5_override" in part else 0,
    )
    if "v5_override" in t:
        changed = t.v5_override.eq(True)
        t.loc[changed, "mode"] = "reserve_turn_or_hold"
        t.loc[changed, "evasive"] = t.loc[changed, "w"].abs() > 1e-6
        row["avoidance"] = int(t.evasive.sum())
    for k, src in (
        ("intervention_pct", "interventions"),
        ("unresolved_pct", "unresolved"),
        ("emergency_pct", "emergency_stops"),
    ):
        row[k] = 100 * row[src] / len(part)
    return row


def rollout(folder, s, label, policy, limit):
    start = perf_counter()

    def adapter(task, scene, fn):
        return AblationEnv(task, scene, fn, label)

    row, t, events = d.rollout(folder, s, label, policy, limit, candidate_env=adapter)
    row.update(
        motion=s["motion"], wall_us=1e6 * (perf_counter() - start) / row["steps"]
    )
    return augment(row, t), t, events


def evaluate(folder, policy, scenes, initial):
    cfg = verify(folder, initial)
    if scenes != json.loads((folder / "scenario_manifest.json").read_text())["scenes"]:
        raise ValueError("Scenario changes")
    rows, events = [], []
    # All five arms for a single world share a CSV schema. Stream world by
    # world so memory does not scale with 90,000 transitions.
    schema = None
    with (folder / "trajectories.csv").open("x", newline="", encoding="utf8") as stream:
        for i, s in enumerate(scenes):
            frames = []
            for label in ARMS:
                row, t, changes = rollout(folder, s, label, policy, cfg["limit"])
                frames.append(t)
                rows.append(row)
                events.extend(changes)
            block = pd.concat(frames, ignore_index=True)
            if schema is None:
                schema = list(block.columns)
                for j in range(3):
                    for axis in "xy":
                        field = f"obs{j}_{axis}"
                        if field not in schema:
                            schema.append(field)
                for field in (
                    "escape_v",
                    "escape_w",
                    "escape_rejection",
                    "reserve_m",
                    "closing_mps",
                    "bearing_rad",
                    "turn_ticks",
                    "hidden_radius_m",
                    "escape_s",
                    "reserve_alert",
                ):
                    if field not in schema:
                        schema.append(field)
            extra = set(block.columns) - set(schema)
            if extra:
                raise ValueError(extra)
            block.reindex(columns=schema).to_csv(stream, index=False, header=i == 0)
            if (i + 1) % 10 == 0:
                print(i + 1, "worlds complete", flush=True)
    e = pd.DataFrame(rows)
    e.to_csv(folder / "episodes.csv", index=False)
    e.loc[e.physical_collision | e.boundary_violation | e.target_lost].to_csv(
        folder / "failures.csv", index=False
    )
    pd.DataFrame(events, columns=prev.prev.KEYS + prev.prev.EVENTS).to_csv(
        folder / "recovery.csv", index=False
    )
    return e


def summarize(e):
    rows = []
    for label, part in e.groupby("policy", sort=False):
        r = dict(policy=label, n=len(part))
        for k in METRICS:
            x = part[k].astype(float)
            r[k] = x.mean()
            r[k + "_sd"] = x.std(ddof=1)
            r[k + "_n"] = x.count()
            if k in COUNTS:
                r[k + "_sum"] = x.sum(min_count=1)
        r["pooled_confirmation"] = (
            part.recovered.sum() / part.losses.sum() if part.losses.sum() else np.nan
        )
        r["worst_clearance"] = part.min_clearance.min()
        rows.append(r)
    return pd.DataFrame(rows).set_index("policy")


def paired_stats(diff, category, rng, binary=False):
    """Bootstrap the paired mean, conditioning on each category's sample count."""
    diff = np.asarray(diff, dtype=float)
    mask = np.isfinite(diff)
    values = diff[mask]
    groups = np.asarray(category)[mask]
    n = len(values)
    mean = values.mean() if n else np.nan
    sd = values.std(ddof=1) if n >= 2 else np.nan
    lo = hi = adj_lo = adj_hi = p = np.nan
    if n >= 2:
        totals = np.zeros(DRAWS)
        for group in np.unique(groups):
            x = values[groups == group]
            if np.ptp(x) == 0:
                totals += x.sum()
            else:
                totals += rng.choice(x, (DRAWS, len(x))).sum(axis=1)
        alpha = 0.025 / FAMILY
        lo, hi, adj_lo, adj_hi = np.quantile(
            totals / n, [0.025, 0.975, alpha, 1 - alpha]
        )
        if binary:
            pos = int((values > 0).sum())
            neg = int((values < 0).sum())
            p = min(
                1.0,
                2
                * sum(comb(pos + neg, j) for j in range(min(pos, neg) + 1))
                / 2 ** (pos + neg),
            )
    return dict(
        n=n,
        delta=mean,
        sd_difference=sd,
        dz=mean / sd if sd > 1e-12 else np.nan,
        low=lo,
        high=hi,
        adjusted_low=adj_lo,
        adjusted_high=adj_hi,
        exact_p=p,
        adjusted_p=min(1.0, FAMILY * p) if np.isfinite(p) else np.nan,
    )


def comparisons(e):
    if (
        set(e.policy) != set(ARMS)
        or e.duplicated(["scenario", "policy"]).any()
        or not e.groupby("scenario").size().eq(len(ARMS)).all()
        or e.groupby("scenario")[["category", "seed"]].nunique().ne(1).any().any()
        or e.groupby("seed").scenario.nunique().ne(1).any()
    ):
        raise ValueError("Unpaired or duplicate scenario")
    rng = np.random.default_rng(BOOT)
    rows = []
    for scope, g in [("Overall", e), *e.groupby("category")]:
        arms = {k: v.set_index("scenario").sort_index() for k, v in g.groupby("policy")}
        for letter, (test, ref) in PAIRS.items():
            x, y = arms[test], arms[ref]
            mismatch = int(x.first_loss.fillna(-1).ne(y.first_loss.fillna(-1)).sum())
            for metric in METRICS:
                primary = (
                    scope == ("Occlusion" if letter == "B" else "Overall")
                    and metric in PRIMARY[letter]
                )
                delta = x[metric].astype(float) - y[metric].astype(float)
                stats = paired_stats(delta, x.category, rng, metric in BINARY)
                rows.append(
                    dict(
                        scope=scope,
                        comparison=letter,
                        test=test,
                        reference=ref,
                        metric=metric,
                        primary=primary,
                        exposure_mismatch=mismatch,
                        **stats,
                    )
                )
    return pd.DataFrame(rows)


def endpoint(metric, row):
    if row.n < 2 or (metric in RECOVERY and row.exposure_mismatch):
        return "inconclusive"
    if metric in BINARY and not row.adjusted_p < 0.05:
        return "inconclusive"
    lo, hi = row.adjusted_low, row.adjusted_high
    if metric == "physical_collision":
        lo, hi = -hi, -lo
    threshold = 1 / 120 if metric == "physical_collision" else MARGINS[metric]
    if hi < 0:
        return "demonstrated degradation"
    if lo > threshold:
        return "practically meaningful improvement"
    return "statistically supported improvement" if lo > 0 else "inconclusive"


def conclusions(e, p, smoke):
    rows = []
    results = dict(
        smoke=smoke,
        controller_accepted=None,
        promoted=False,
        retrained=False,
        status="smoke only" if smoke else "component evidence",
        comparisons={},
    )
    for letter, (test, ref) in PAIRS.items():
        scope = "Occlusion" if letter == "B" else "Overall"
        part = e if scope == "Overall" else e[e.category == scope]
        q = p[(p.comparison == letter) & (p.scope == scope)].set_index("metric")
        test_rows = part[part.policy == test]
        safety = bool(
            not test_rows.physical_collision.any()
            and not test_rows.boundary_violation.any()
            and q.loc["safe_completion", "delta"] >= 0
        )
        margins = {}
        for k, m in MARGINS.items():
            r = q.loc[k]
            adverse = (
                r.high
                if k in ("mae", "confirmation_cost_s", "stable_cost_s")
                else -r.low
            )
            margins[k] = bool(
                r.n >= 2
                and adverse <= m
                and not (k in RECOVERY and r.exposure_mismatch)
            )
        labels = {}
        for k in PRIMARY[letter]:
            r = q.loc[k]
            labels[k] = "not evaluated" if smoke else endpoint(k, r)
            rows.append(
                dict(
                    metric=k,
                    conclusion=labels[k],
                    **r.to_dict(),
                )
            )
        supported = any("improvement" in x for x in labels.values())
        status = (
            "not evaluated"
            if smoke
            else (
                "demonstrated degradation"
                if "demonstrated degradation" in labels.values()
                else (
                    "supported contribution"
                    if supported and safety and all(margins.values())
                    else "inconclusive"
                )
            )
        )
        results["comparisons"][letter] = dict(
            test=test,
            reference=ref,
            scope=scope,
            status=status,
            endpoints=labels,
            safety_pass=safety if not smoke else None,
            nondegradation=margins if not smoke else None,
        )
    return pd.DataFrame(rows), results


def report(folder, initial, e, start):
    cfg = verify(folder, initial)
    if any(initial.get(k) != v for k, v in archive_hashes().items()):
        raise ValueError("Historical inputs changed")
    scenes = json.loads((folder / "scenario_manifest.json").read_text())["scenes"]
    expected = {(s["scenario"], s["category"], s["seed"]) for s in scenes}
    if (
        set(zip(e.scenario, e.category, e.seed)) != expected
        or len(e) != 5 * len(scenes)
        or any(h.digest(folder / s["file"]) != s["sha256"] for s in scenes)
    ):
        raise ValueError("Incomplete or changed worlds")
    if not cfg["smoke"] and (
        len(e) != 600
        or e.safe_completion.isna().any()
        or (e.termination == "smoke_limit").any()
    ):
        raise ValueError("Incomplete independent evaluation")
    overall = summarize(e)
    categories = pd.concat(
        {k: summarize(g) for k, g in e.groupby("category", sort=False)},
        names=["category"],
    )
    paired = comparisons(e)
    primary, result = conclusions(e, paired, cfg["smoke"])
    for table, name in [(overall, "summary"), (categories, "category_summary")]:
        table.to_csv(folder / (name + ".csv"), na_rep="undefined")
    paired.to_csv(folder / "paired_comparisons.csv", index=False, na_rep="undefined")
    primary.to_csv(
        folder / "component_contributions.csv", index=False, na_rep="undefined"
    )
    h.save(folder / "acceptance.json", result)
    figures.render(folder, e, overall, paired, scenes, cfg["smoke"])
    fields = [
        "n",
        "horizon_following_pct",
        "executed_pct",
        "mae",
        "physical_collision_sum",
        "boundary_violation_sum",
        "safe_completion",
        "min_clearance",
        "exposed_sum",
        "first_reacquired",
        "first_stable",
        "intervention_pct",
        "unresolved_sum",
    ]
    lines = [
        "Lesson 17 | " + str(folder),
        (
            "SMOKE ONLY. No independent evidence. Shortened follow-up cannot establish safe completion."
            if cfg["smoke"]
            else "Independent architecture ablations"
        ),
        "V5 remains a simulation research candidate. Lesson 16C was inconclusive. No physical approval or automatic promotion.",
        "The classical backbone and V3 protection are shared. This design cannot measure their absolute effect against no controller or no shield.",
        PROTOCOL,
        json.dumps(cfg["design"], indent=2),
        json.dumps(MARGINS, indent=2),
        "Overall",
        overall.T.to_string(na_rep="undefined"),
        "By environment",
        categories[fields].to_string(na_rep="undefined"),
        "Means are episode-weighted. Suffixes sd, n and sum give sample SD, contributing episodes and count. Rates are fractions except pct.",
        "Horizon following and stable ticks use 150 steps. Distance SD uses executed frames. Stable ticks count each in-band frame from the fifth consecutive one.",
        "First recovery measures use exposed episodes. Timings in seconds. Confirmation requires three hits and stability five confirmed in-band frames. No exposure means undefined.",
        "Physical clearance is swept follower separation from target and obstacles plus wall checks. Predicted minimum refers to nominal target clearance.",
        "Residual magnitudes include zero commands during loss. Smoothness is mean absolute command change including the initial change from rest.",
        "Control and filter timings are microseconds per tick. Inference includes skipped zeros unless active. Step includes simulation, sensing and control. Wall adds setup and diagnostic rescoring.",
        "Primary results",
        primary.to_string(index=False, na_rep="undefined"),
        "All paired comparisons, including safety and computational costs, are in paired_comparisons.csv.",
        json.dumps(result, indent=2),
        "Individual failures",
        e.loc[
            e.physical_collision | e.boundary_violation | e.target_lost,
            ["scenario", "seed", "policy", "steps", "termination", "min_clearance"],
        ].to_string(index=False),
        f"Elapsed {perf_counter()-start:.1f} seconds",
    ]
    (folder / "experimental_report.txt").write_text("\n\n".join(lines), encoding="utf8")
    h.save(
        folder / "integrity.json",
        dict(
            unchanged=True,
            verified=initial,
            files={
                f.relative_to(folder).as_posix(): h.digest(f)
                for f in folder.rglob("*")
                if f.is_file()
            },
        ),
    )
    return result
