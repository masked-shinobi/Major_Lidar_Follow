"""Lesson 18. Matched worlds, fixed checkpoints and conditional inference."""

from dataclasses import asdict
from pathlib import Path
from time import perf_counter, process_time
from uuid import uuid4

import numpy as np
import pandas as pd
import torch
import psutil
from . import architecture_ablation as a
from . import multiseed_training as tr
from .multiseed_training import h, require, read

ACTORS = ("Classical", "Historical", "Seed 1", "Seed 2", "Seed 3")
FILTERS = ("V4", "V5")
PRIMARY = "horizon_following_pct"
CATS = a.CATEGORIES
PRACTICAL = {PRIMARY: 2, "mae": 0.05, "min_clearance": 0.02}
BASE = 61000000


def design(smoke=False):
    base = 62000000 if smoke else BASE
    spec = a.sim.Design(per_a=30, per_b=3, seed_a=base, seed_b=base + 1000)
    groups = {c: [] for c in CATS}
    for s in a.sim.generate(spec):
        kind = s["category"]
        i = int(s["scenario"].split("_")[-1])
        s.update(motion=kind, phase="D", windows=[])
        if kind == "constant":
            cat = CATS[i % 3]
        elif kind in a.sim.GROUPS["B"]:
            if i >= 2 and kind in ("multiple", "mixed"):
                continue
            cat = "Dynamic"
        elif i < (3 if kind in ("gradual", "stop_resume") else 2):
            cat = "Varied motion"
        elif kind == "stop_resume" and i < 9:
            cat = "Occlusion"
            k = int(next(k for k, v in s["events"].items() if v == "resume")) - 4
            s.update(phase="A", windows=[[k, k + (5, 15, 25)[i % 3]]])
        else:
            continue
        groups[cat].append(s)
    for i in (0, 1, 30, 31):
        s = a.prev.prev.geometric(i, base + 2000)
        s["motion"] = s["category"] + "_los"
        groups["Occlusion"].append(s)
    seen = tr.used_seeds()
    require(not seen.intersection(tr.TEST + tr.SEEDS), "Repeated training seed")
    seen.update(tr.SEEDS + tr.TEST)
    known = set()
    for p in a.ROOT.rglob("scenario_manifest.json"):
        if "target_occlusion_multiseed_" in str(p):
            continue
        for old in read(p)["scenes"]:
            seen.add(old["seed"])
            if "commands" in old:
                known.add(a.prev.prev.prior.signature(old))
    scenes = []
    for cat, group in groups.items():
        require(len(group) == 10, cat)
        for i, s in enumerate(group):
            s.update(category=cat, scenario=f"{cat.lower().replace(' ','_')}_{i:02}")
            a.prev.b.validate(s)
            sig = a.prev.prev.prior.signature(s)
            require(
                s["seed"] not in seen and sig not in known, "Duplicate seed or scene"
            )
            seen.add(s["seed"])
            known.add(sig)
            if not smoke or i == 0:
                scenes.append(s)
    return spec, scenes


def models(root, smoke):
    cfg = tr.config(smoke)
    require(read(root / "config.json") == cfg, "Wrong training configuration")
    proof = read(root / "integrity.json")
    require(proof["unchanged"], "Training integrity")
    tr.verify(root, proof["files"])
    n = cfg["schedule"][-1]
    paths = [(42, 80000, h.FILES[h.HYBRID])]
    for seed in cfg["seeds"]:
        path = root / str(seed) / f"step_{n:06d}"
        tr.validate(path, seed, n)
        paths.append((seed, n, path / "model.zip"))
    policies = {"Classical": None}
    with tr.environment() as env:
        for label, (seed, count, path) in zip(ACTORS[1:], paths, strict=True):
            model = h.SAC.load(path, device="cpu")
            tr.check(model, seed, count)
            require(
                model.observation_space == env.observation_space
                and model.action_space == env.action_space,
                "Space mismatch",
            )

            def predict(x, m=model):
                require(m.observation_space.contains(x), "Invalid observation")
                y = m.predict(x, deterministic=True)[0]
                require(m.action_space.contains(y), "Invalid residual")
                return y

            policies[label] = predict
    return policies, {
        label: dict(seed=seed, steps=count, path=str(path), sha256=h.digest(path))
        for label, (seed, count, path) in zip(ACTORS[1:], paths)
    }


class Search(a.old.VisibilityEnv):
    def reset(self):
        self.tick = 0
        self.control = (
            a.v4.Guarded(self.args[0], "search")
            if self.version == "V4"
            else a.v5.Reserve(self.args[0])
        )
        raw, info = self.task.reset(seed=self.scene["seed"])
        require(
            self.task.observation_space.contains(raw) and raw.shape == (48,),
            "Task observation",
        )
        return info, self._sense(raw, info)


def episode(folder, s, actor, version, fn, limit):
    require(
        version in FILTERS
        and actor in ACTORS
        and (fn is None) == (actor == "Classical"),
        "Model routing",
    )

    def adapter(task, scene, timed):
        env = Search(task, scene, None if fn is None else timed, "search")
        env.version = version
        return env

    start = perf_counter()
    row, t, events = a.d.rollout(
        folder, s, actor + " " + version, fn, limit, candidate_env=adapter
    )
    row.update(
        actor=actor,
        filter=version,
        motion=s["motion"],
        wall_us=1e6 * (perf_counter() - start) / row["steps"],
    )
    if fn is None:
        require(
            t.iloc[1:][["residual_v", "residual_w", "inference_us"]].eq(0).all().all(),
            "Classical leakage",
        )
    return a.augment(row, t), t, events


def rollouts(folder, scenes, policies, smoke):
    rows, events = [], []
    with (folder / "trajectories.csv").open("x", newline="") as stream:
        for i, s in enumerate(scenes):
            frames = []
            arms = [(actor, v) for actor in ACTORS for v in FILTERS]
            # Rotate timing order without changing scenarios or policy state.
            for actor, v in arms[i % 10 :] + arms[: i % 10]:
                row, t, loss = episode(
                    folder,
                    s,
                    actor,
                    v,
                    policies[actor],
                    85 if smoke and s["phase"] == "A" else 5 if smoke else 150,
                )
                rows.append(row)
                events.extend(loss)
                frames.append(t)
            block = pd.concat(frames, ignore_index=True)
            if i == 0:
                schema = list(
                    dict.fromkeys(
                        [
                            *block.columns,
                            *[f"obs{j}_{axis}" for j in range(3) for axis in "xy"],
                            *"escape_v escape_w escape_rejection reserve_m closing_mps bearing_rad turn_ticks hidden_radius_m escape_s reserve_alert".split(),
                        ]
                    )
                )
            require(
                set(block.columns) <= set(schema), str(set(block.columns) - set(schema))
            )
            block.reindex(columns=schema).to_csv(stream, index=False, header=i == 0)
            if (i + 1) % 5 == 0:
                print(i + 1, "worlds", flush=True)
    e = pd.DataFrame(rows)
    e.to_csv(folder / "episodes.csv", index=False)
    e[
        e.safe_completion.eq(False)
        | e.physical_collision
        | e.boundary_violation
        | e.target_lost
    ].to_csv(folder / "failures.csv", index=False)
    pd.DataFrame(events, columns=a.prev.prev.KEYS + a.prev.prev.EVENTS).to_csv(
        folder / "recovery.csv", index=False
    )
    return e


def classify(metric, low, high):
    if metric not in PRACTICAL or not np.isfinite(low + high):
        return "descriptive"
    if metric == "mae":
        low, high = -high, -low
    margin = PRACTICAL[metric]
    if low > margin:
        return "practical improvement"
    if low > 0:
        return "supported improvement"
    if high < -margin:
        return "practical degradation"
    if high < 0:
        return "demonstrated degradation"
    return "inconclusive"


def statistics(e):
    labels = [x + " " + v for x in ACTORS for v in FILTERS]
    pairs = [
        (x + " " + v, "Classical " + v)
        for v in FILTERS
        for x in (*ACTORS[1:], "New mean")
    ]
    pairs.extend((x + " V5", x + " V4") for x in (*ACTORS, "New mean"))
    pairs.extend(("Historical " + v, "New mean " + v) for v in FILTERS)
    rows = []
    rng = np.random.default_rng(180024)
    for metric in a.METRICS:
        data = e.pivot(
            index=["category", "scenario"], columns="policy", values=metric
        ).astype(float)
        require(set(labels) == set(data.columns), "Missing arm")
        if metric == PRIMARY:
            require(data.notna().all().all(), "Unmatched worlds")
        for v in FILTERS:
            data["New mean " + v] = data[[x + " " + v for x in ACTORS[2:]]].mean(
                axis=1, skipna=False
            )
        for test, ref in pairs:
            delta = data[test] - data[ref]
            result = a.paired_stats(delta, data.index.get_level_values(0), rng)
            rows.append(
                dict(
                    test=test,
                    reference=ref,
                    metric=metric,
                    scope=(
                        "primary"
                        if (test, ref, metric)
                        == ("New mean V5", "Classical V5", PRIMARY)
                        else "exploratory"
                    ),
                    interpretation=classify(metric, result["low"], result["high"]),
                    **{
                        k: result[k]
                        for k in ("n", "delta", "sd_difference", "low", "high")
                    },
                )
            )
    return pd.DataFrame(rows)


def seed_table(summary):
    rows = []
    for v in FILTERS:
        for metric in a.METRICS:
            values = summary.loc[[x + " " + v for x in ACTORS[2:]], metric]
            old = summary.loc["Historical " + v, metric]
            rows.append(
                dict(
                    version=v,
                    metric=metric,
                    seeds=values.count(),
                    mean=values.mean(),
                    sd=values.std(ddof=1),
                    minimum=values.min(),
                    maximum=values.max(),
                    historical=old,
                    historical_inside=(
                        values.min() <= old <= values.max()
                        if values.count() == 3 and pd.notna(old)
                        else None
                    ),
                    classical=summary.loc["Classical " + v, metric],
                )
            )
    return pd.DataFrame(rows)


def decision(e, p, smoke):
    if smoke:
        return dict(status="Smoke only. No scientific decision.")
    require(
        len(e) == 600
        and e.scenario.nunique() == 60
        and e.safe_completion.notna().all(),
        "Incomplete evaluation",
    )
    primary = p[p.scope == "primary"].iloc[0]
    result = dict(
        status=primary.interpretation,
        consistent_direction=bool(
            (
                p[
                    (p.metric == PRIMARY)
                    & p.test.str.startswith("Seed")
                    & (p.reference == "Classical V5")
                ].delta
                > 0
            ).all()
        ),
    )
    result["primary_delta_pp"] = float(primary.delta)
    result["primary_ci95_pp"] = [float(primary.low), float(primary.high)]
    result["filter_comparison"] = {
        r.metric: r.interpretation
        for r in p.itertuples()
        if r.test == "New mean V5"
        and r.reference == "New mean V4"
        and r.metric in PRACTICAL
    }
    result["new_v5_mean_step_ms"] = float(
        e[e.actor.str.startswith("Seed") & e["filter"].eq("V5")].wall_us.mean() / 1000
    )
    means = e[e["filter"] == "V5"].groupby("actor")[PRIMARY].mean()
    sample = means.loc[list(ACTORS[2:])]
    result["historical_v5_within_new_following_range"] = bool(
        sample.min() <= means["Historical"] <= sample.max()
    )
    for v in FILTERS:
        new = e[e.actor.str.startswith("Seed") & e["filter"].eq(v)]
        base = e[e.actor.eq("Classical") & e["filter"].eq(v)]
        result["observed_safety_" + v] = bool(
            not (new.physical_collision | new.boundary_violation).any()
            and new.groupby("actor").safe_completion.mean().min()
            >= base.safe_completion.mean()
        )
    return result


def plots(folder, summary, smoke):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    colors = ["#00746b", "#b14916"]
    x = np.arange(len(ACTORS))
    for ax, (metric, label) in zip(
        axes.flat,
        [
            (PRIMARY, "Horizon following (%)"),
            ("mae", "Distance MAE (m)"),
            ("physical_collision_sum", "Collision episodes"),
            ("wall_us", "Wall time per tick (ms)"),
        ],
    ):
        for j, v in enumerate(FILTERS):
            y = summary.loc[[x + " " + v for x in ACTORS], metric].to_numpy() / (
                1000 if metric == "wall_us" else 1
            )
            ax.bar(x + (j - 0.5) * 0.39, y, width=0.38, color=colors[j], label=v)
        ax.set_xticks(x, ACTORS)
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=0.2)
        ax.set_axisbelow(True)
    axes[0, 0].legend()
    fig.suptitle(
        "Smoke diagnostics only"
        if smoke
        else "Matched worlds | historical actor displayed separately"
    )
    tr.figure(fig, folder / "performance")
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for ax, key, title in zip(
        axes,
        [PRIMARY, "min_clearance"],
        ["Horizon following (%)", "Mean minimum clearance (m)"],
    ):
        for j, v in enumerate(FILTERS):
            y = summary.loc[[x + " " + v for x in ACTORS[2:]], key]
            ax.scatter(
                j + np.array([-0.08, 0, 0.08]),
                y,
                color=colors[j],
                label="New seeds" if not j else None,
            )
            ax.errorbar(
                j,
                y.mean(),
                yerr=y.std(),
                fmt="k_",
                capsize=6,
                label="Mean and sample SD" if not j else None,
            )
            ax.scatter(
                j,
                summary.loc["Historical " + v, key],
                marker="x",
                color="black",
                label="Historical" if not j else None,
            )
        ax.set_xticks([0, 1], FILTERS)
        ax.set_xlim(-0.4, 1.4)
        ax.set_ylabel(title)
    axes[1].legend(fontsize=8)
    if smoke:
        fig.suptitle("Smoke only")
    tr.figure(fig, folder / "variability")


def report(folder, root, e, smoke, start, cpu):
    summary = a.summarize(e)
    summary.to_csv(folder / "per_seed_summary.csv")
    cats = {cat: a.summarize(part) for cat, part in e.groupby("category")}
    pd.concat(cats, names=["category"]).to_csv(folder / "category_summary.csv")
    seeds = seed_table(summary)
    seeds.to_csv(folder / "reproducibility.csv", index=False)
    pd.concat([seed_table(s).assign(category=c) for c, s in cats.items()]).to_csv(
        folder / "category_reproducibility.csv", index=False
    )
    pairs = statistics(e)
    if smoke:
        pairs["interpretation"] = "Smoke diagnostics only"
    pairs.to_csv(folder / "paired_comparisons.csv", index=False)
    result = decision(e, pairs, smoke)
    h.save(folder / "acceptance.json", result)
    plots(folder, summary, smoke)
    resources = dict(
        seconds=perf_counter() - start,
        cpu_seconds=process_time() - cpu,
        rss_mb=psutil.Process().memory_info().rss / 1e6,
    )
    h.save(folder / "resources.json", resources)
    costs = pd.read_csv(root / "training_metrics.csv")
    selected = [
        PRIMARY,
        "mae",
        "safe_completion",
        "min_clearance",
        "physical_collision",
        "boundary_violation",
        "interventions",
        "unresolved",
        "first_reacquired",
        "first_stable",
        "inference_us",
        "filter_us",
        "wall_us",
    ]
    text = [
        "Lesson 18 | " + str(folder),
        str(result),
        str(resources),
        str(root),
        costs.to_string(index=False),
        "All episodes retained. NaN means unavailable. Values are episode means unless marked sum.",
        summary[
            selected
            + [
                "safe_completion_sum",
                "physical_collision_sum",
                "exposed_sum",
                "censored_sum",
            ]
        ].to_string(),
        "Three independent new initializations. Historical actor excluded from aggregates.",
        seeds[seeds.metric.isin(selected)].to_string(index=False),
        "Paired differences conditional on trained seeds. Positive MAE and time differences are costs.",
        pairs[
            pairs.metric.isin(selected)
            & (pairs.test.eq("New mean V5") | pairs.metric.eq(PRIMARY))
        ].to_string(index=False),
        "Full category, exposure, paired timing and failure records are in the accompanying CSV files.",
        "Three seeds limit generalization. No safety guarantee, promotion or physical authorization.",
        tr.DOC.read_text(),
    ]
    (folder / "experimental_report.txt").write_text("\n\n".join(text), encoding="utf8")


def evaluate(smoke=False):
    start, cpu = perf_counter(), process_time()
    torch.set_num_threads(1)
    if smoke:
        runs = [p.parent for p in tr.HOME.glob("smoke_*/integrity.json")]
        root = max(runs, key=lambda p: p.stat().st_mtime)
    else:
        root = tr.locate()
    require((root / "integrity.json").is_file(), "Complete notebook 23 first")
    if not smoke:
        tr.verify(h.ROOT, read(root / "historical.json"))
    before = tr.history()
    spec, scenes = design(smoke)
    require(scenes == design(smoke)[1], "Irreproducible geometry")
    folder = a.ROOT / (
        "target_occlusion_multiseed_" + ("smoke_" if smoke else "") + uuid4().hex[:12]
    )
    folder.mkdir()
    a.prev.prev.manifest(folder, scenes)
    manifest = folder / "scenario_manifest.json"
    cfg = dict(
        smoke=smoke,
        training=str(root),
        generator=asdict(spec),
        actors=list(ACTORS),
        filters=list(FILTERS),
        threads=1,
        bootstrap=5000,
        bootstrap_seed=180024,
        manifest=h.digest(manifest),
        protocol=tr.DOC.read_text(),
        reward=asdict(h.COMMON),
        recovery="search",
        horizon=150,
        dt=0.1,
        smoke_limits=[5, 85] if smoke else None,
    )
    h.save(folder / "config.json", cfg)
    print(folder, cfg["generator"], cfg["manifest"], flush=True)
    policies, mapping = models(root, smoke)
    h.save(folder / "model_manifest.json", mapping)
    frozen = tr.inventory(folder)
    require(
        read(manifest)["scenes"] == scenes and h.digest(manifest) == cfg["manifest"],
        "Scenario freeze",
    )
    e = rollouts(folder, scenes, policies, smoke)
    report(folder, root, e, smoke, start, cpu)
    tr.verify(folder, frozen)
    tr.verify(h.ROOT, before)
    tr.verify(root, read(root / "integrity.json")["files"])
    h.save(
        folder / "integrity.json",
        dict(verified=before, unchanged=True, files=tr.inventory(folder)),
    )
    return folder
