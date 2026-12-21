"""Independent paired validation of the frozen Lesson 16A recovery proposal."""

from contextlib import closing
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from time import perf_counter
from uuid import uuid4
import json

import numpy as np
import pandas as pd

from . import target_occlusion_eval as prev
from . import occlusion_refinement as refined

h, sim, old = prev.h, prev.sim, prev.oc
N, DT = prev.N, prev.DT
ARCHIVE = prev.ROOT / "target_occlusion_20261220_154057_fd6bf4a8"
AUDIT = h.ROOT / "docs/lesson16a_audit.md"
STOP, SEARCH, NEW = POLICIES = ("Hybrid_stop", "Hybrid_search", "Hybrid_refined")
PRIMARY = {
    "A": ["horizon_following_pct", "post_blackout_cost_s"],
    "B": ["first_reacquired", "confirmation_cost_s"],
}
# Positive margins bound losses on a benefit scale. Time costs are minimized.
MARGINS = {
    "horizon_following_pct": 2.0,
    "first_reacquired": 0.05,
    "first_stable": 0.05,
    "confirmation_cost_s": 0.5,
    "stable_cost_s": 0.75,
}
DRAWS = 5000
FAILURE_COST = N * DT
PROTOCOL = """Predefined before rollout. Refined minus original search is confirmatory.
Stop is a paired reference. Require clean physical outcomes in all three arms,
no lower refined safe completion than either baseline, and no more unresolved
decisions than original search. Never promote. A tests full-horizon tracking
and time from scheduled return to stable following. B tests first-loss
confirmation success and time to confirmation. Require at least one favorable
97.5% two-sided bootstrap interval per phase (Bonferroni for two endpoints).
Require the adverse 95% bound against search to stay within every margin.
Margins allow three following frames (2 percentage points), one loss per
20 exposures (0.05), five confirmation ticks (0.5 s) and 0.75 s to stability.
A applies the stability time margin after scheduled return, B from first loss.
A missing scheduled milestone, or an exposed first loss with no milestone,
costs 15 s even on early termination. This is a failure penalty, not an
observed time. No B loss means undefined recovery outcomes. Require matching
first exposure and at least two exposed pairs for inference. Repeated events
are descriptive. Bootstrap scenarios within category with 5000 draws.
First visibility and conditional clocks are descriptive. Identical outcomes
can yield zero-width intervals. These do not establish population equivalence."""


def history():
    manifest = json.loads((ARCHIVE / "integrity.json").read_text())
    if not manifest["unchanged"] or prev.integrity() != manifest["verified"]:
        raise ValueError("Frozen Lesson 16 inputs changed")
    for name, digest in manifest["files"].items():
        if h.digest(ARCHIVE / name) != digest:
            raise ValueError(f"Archived output changed: {name}")
    paths = [ARCHIVE / "integrity.json", AUDIT, Path(__file__), Path(refined.__file__)]
    paths.extend((h.ROOT / "src").rglob("*.py"))
    paths.extend(
        p
        for p in (h.ROOT / "notebooks").rglob("*.ipynb")
        if not p.name.startswith("19_") and ".ipynb_checkpoints" not in p.parts
    )
    return dict(
        frozen=manifest["verified"],
        archived=manifest["files"],
        sha256={str(p): h.digest(p) for p in paths},
    )


def audit():
    t = pd.read_csv(ARCHIVE / "B/trajectories.csv")
    r = pd.read_csv(ARCHIVE / "B/reacquisition.csv")
    first = r.drop_duplicates(["scenario", "policy"]).pivot(
        index="scenario", columns="policy", values="reacquire_s"
    )
    common = first[[STOP, SEARCH]].dropna()
    rows = []
    for label in (STOP, SEARCH):
        d = t[(t.policy == label) & (t.step > 0)]
        hidden = d.loc[~d.visible]
        e = r[r.policy == label]
        rows.append(
            dict(
                policy=label,
                hidden_ticks=len(hidden),
                in_band=int(
                    (
                        (hidden.distance - 1.0).abs() <= h.COMMON.following_tolerance
                    ).sum()
                ),
                min_hidden_m=hidden.distance.min(),
                joint_first_n=len(common),
                joint_first_s=common[label].mean(),
                success_episode_s=e.groupby("scenario").reacquire_s.mean().mean(),
                unresolved_tracking=int(
                    ((d.unresolved == True) & (d.state == "TRACKING")).sum()
                ),
                unresolved_recovery=int(
                    ((d.unresolved == True) & (d.recovery == True)).sum()
                ),
                censored=int(e.censored.sum()),
                stable_censored=int(e.stable_censored.sum()),
            )
        )
    return (
        AUDIT.read_text()
        + "\n\nRecomputed from archived traces\n"
        + pd.DataFrame(rows).to_string(index=False)
    )


def design(smoke):
    scenes = list(prev.scenarios(1800000 if smoke else 1760000))
    if len(scenes) != 120 or len({s["seed"] for s in scenes}) != 120:
        raise ValueError("Expected 120 distinct seeds")
    # The Lesson 16 generator skips its own runs. Also check those archives.
    seeds, signatures = set(), set()
    for path in prev.ROOT.glob("target_occlusion_*/scenario_manifest.json"):
        if path.parent.name.startswith("target_occlusion_refinement_"):
            continue
        for scene in json.loads(path.read_text())["scenes"]:
            seeds.add(scene["seed"])
            signatures.add(prev.prior.signature(scene))
    if any(s["seed"] in seeds or prev.prior.signature(s) in signatures for s in scenes):
        raise ValueError("Lesson 16 overlap")
    return [scenes[i] for i in (0, 60, 90)] if smoke else scenes


def setup(smoke=False):
    import torch

    torch.set_num_threads(1)
    initial = history()
    policy = prev.prior.ev.frozen()
    prev.validate()
    name = "target_occlusion_refinement_" + ("smoke_" if smoke else "")
    folder = prev.ROOT / (
        name + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:8]
    )
    folder.mkdir()
    (folder / "root_cause_audit.txt").write_text(audit(), encoding="utf8")
    config = dict(
        smoke=smoke,
        limit=85 if smoke else N,
        horizon=N,
        dt=DT,
        policies=POLICIES,
        bounds=asdict(refined.BOUNDS),
        observer=asdict(prev.CFG),
        registration=PROTOCOL,
        primary=PRIMARY,
        margins=MARGINS,
        replicates=DRAWS,
        failure_cost_s=FAILURE_COST,
        checkpoint=initial["frozen"]["checkpoint"],
        torch_threads=torch.get_num_threads(),
        bootstrap_seeds={"A": 160101, "B": 160102},
    )
    h.save(folder / "config.json", config)
    scenes = prev.manifest(folder, design(smoke))
    files = ["config.json", "scenario_manifest.json", "root_cause_audit.txt"]
    initial["registration"] = {k: h.digest(folder / k) for k in files}
    h.save(folder / "registered.json", initial)
    return folder, scenes, policy, initial


def metrics(t, scene, reason):
    d = t.iloc[1:]
    events = prev.events(t, reason)
    a = events[0] if events else {}
    flags = d[prev.FLAGS].any().to_dict()
    hidden = d.loc[~d.visible]
    blackout = scene["phase"] == "A"
    end = scene["windows"][0][1] if blackout else None

    def cost(key, origin):
        if not events and not blackout:
            return np.nan
        if a.get(key) is None:
            return FAILURE_COST
        return (a[key] - origin) * DT

    row = dict(
        **flags,
        steps=len(d),
        termination=reason,
        safe_completion=int(
            reason == "time_limit" and len(d) == N and not any(flags.values())
        ),
        physical_collision=any(
            flags[k]
            for k in (
                "target_contact",
                "dynamic_collision",
                "static_collision",
                "collision",
                "target_collision",
            )
        ),
        horizon_following_pct=100 * d.following.sum() / N,
        mae=(d.distance - 1).abs().mean(),
        hidden_ticks=len(hidden),
        hidden_in_band=int(hidden.following.sum()),
        hidden_pct=100 * hidden.following.mean(),
        visible_pct=100 * d.loc[d.visible, "following"].mean(),
        prediction_mae_m=hidden.prediction_error_m.mean(),
        planned_ticks=sum(b - a for a, b in scene["windows"]),
        exposed=int(bool(events)),
        first_loss=a.get("loss", np.nan),
        losses=len(events),
        recovered=sum(not x["censored"] for x in events),
        never_reacquired=int(bool(events) and all(x["censored"] for x in events)),
        censored=sum(x["censored"] for x in events),
        stable_censored=sum(x["stable_censored"] for x in events),
        horizon_censored=sum(x["censor_reason"] == "time_limit" for x in events),
        first_reacquired=(
            int(a.get("reacquired") is not None) if events or blackout else np.nan
        ),
        first_stable=int(a.get("stable") is not None) if events or blackout else np.nan,
        first_visibility_s=a.get("visibility_s", np.nan),
        first_confirmation_s=a.get("reacquire_s", np.nan),
        confirmation_to_stable_s=a.get("stable_s", np.nan),
        confirmation_cost_s=cost("reacquired", a.get("loss")),
        stable_cost_s=cost("stable", a.get("loss")),
        post_blackout_cost_s=cost("stable", end) if blackout else np.nan,
        interventions=int(d.intervention.sum()),
        unresolved=int(d.unresolved.sum()),
        **{k: d[k].mean() for k in ("sensor_us", "control_us", "filter_us", "step_us")},
    )
    return row, events


def rollout(folder, scene, label, policy, limit):
    path = folder / scene["file"]
    if h.digest(path) != scene["sha256"]:
        raise ValueError(path)
    key = {k: scene[k] for k in prev.KEYS[:-1]}
    key["policy"] = label
    rows = []
    with closing(sim.ScheduledV3(path, scene)) as child:
        task = prev.prior._V4Task(child, h.COMMON)
        env = (
            refined.RefinedEnv(task, scene, policy)
            if label == NEW
            else old.VisibilityEnv(task, scene, policy, label.split("_")[1])
        )
        for step in range(limit + 1):
            start = perf_counter()
            if step:
                info, data, done = env.step()
                data.update(
                    step_us=(perf_counter() - start) * 1e6,
                    v=info["commanded_linear_velocity"],
                    w=info["commanded_angular_velocity"],
                )
            else:
                info, data = env.reset()
                done = False
            rows.append(
                dict(
                    **key,
                    step=step,
                    **prev.prior.position(info),
                    **data,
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
    trace = pd.DataFrame(rows)
    summary, events = metrics(trace, scene, info["termination_reason"] or "smoke_limit")
    return dict(**key, **summary), trace, [dict(**key, **x) for x in events]


def registered(folder, initial):
    if json.loads((folder / "registered.json").read_text()) != initial:
        raise ValueError("Registration changed")
    for name, digest in initial["registration"].items():
        if h.digest(folder / name) != digest:
            raise ValueError(name)
    cfg = json.loads((folder / "config.json").read_text())
    if (
        cfg["primary"] != PRIMARY
        or cfg["margins"] != MARGINS
        or cfg["replicates"] != DRAWS
        or cfg["bounds"] != asdict(refined.BOUNDS)
        or cfg["registration"] != PROTOCOL
    ):
        raise ValueError("Protocol changed")
    return cfg


def evaluate(folder, scenes, policy, initial, phase):
    config = registered(folder, initial)
    if scenes != json.loads((folder / "scenario_manifest.json").read_text())["scenes"]:
        raise ValueError("Manifest mismatch")
    out = folder / phase
    out.mkdir()
    rows, traces, changes = [], [], []
    for scene in scenes:
        if scene["phase"] != phase:
            continue
        for label in POLICIES:
            row, t, events = rollout(folder, scene, label, policy, config["limit"])
            rows.append(row)
            traces.append(t)
            changes.extend(events)
        if len(rows) % 30 == 0:
            print(phase, len(rows) // 3, "scenarios complete", flush=True)
    e = pd.DataFrame(rows)
    t = pd.concat(traces, ignore_index=True)
    r = pd.DataFrame(changes, columns=prev.KEYS + prev.EVENTS)
    e.to_csv(out / "episodes.csv", index=False)
    t.to_csv(out / "trajectories.csv", index=False)
    r.to_csv(out / "reacquisition.csv", index=False)
    t.loc[
        t.visible.ne(t.groupby(prev.KEYS).visible.shift()),
        prev.KEYS + ["step", "visible"],
    ].to_csv(out / "visibility_events.csv", index=False)
    t.loc[(t.recovery == True) | (t.unresolved == True) | (~t.visible)].to_csv(
        out / "recovery_diagnostics.csv", index=False
    )
    return e, t, r


def summary(e):
    counts = [
        "exposed",
        "planned_ticks",
        "hidden_ticks",
        "hidden_in_band",
        "losses",
        "recovered",
        "never_reacquired",
        "censored",
        "stable_censored",
        "horizon_censored",
        "interventions",
        "unresolved",
        "physical_collision",
        *prev.FLAGS[:5],
    ]
    means = [
        "safe_completion",
        "horizon_following_pct",
        "mae",
        "visible_pct",
        "prediction_mae_m",
        "first_reacquired",
        "first_stable",
        "first_visibility_s",
        "first_confirmation_s",
        "confirmation_to_stable_s",
        "confirmation_cost_s",
        "stable_cost_s",
        "post_blackout_cost_s",
        "sensor_us",
        "control_us",
        "filter_us",
        "step_us",
    ]
    g = e.groupby("policy")
    out = pd.concat([g.size().rename("n"), g[counts].sum(), g[means].mean()], axis=1)
    out["actual_hidden_pct"] = (
        100 * out.hidden_in_band / out.hidden_ticks.replace(0, np.nan)
    )
    out["event_rate"] = out.recovered / out.losses.replace(0, np.nan)
    return out


def paired(e, phase):
    if (
        set(e.policy) != set(POLICIES)
        or set(e.phase) != {phase}
        or e.duplicated(["scenario", "policy"]).any()
        or not e.groupby("scenario").size().eq(3).all()
        or e.groupby("scenario")[["category", "seed"]].nunique().ne(1).any().any()
    ):
        raise ValueError("Unpaired data")
    tables = {k: g.set_index("scenario").sort_index() for k, g in e.groupby("policy")}
    rng = np.random.default_rng(160101 if phase == "A" else 160102)
    metrics = list(MARGINS) + [
        "mae",
        "safe_completion",
        "exposed",
        "hidden_ticks",
        "hidden_pct",
        "first_visibility_s",
        "first_confirmation_s",
        "confirmation_to_stable_s",
        "interventions",
        "unresolved",
        "censored",
        "never_reacquired",
    ]
    if phase == "A":
        metrics.append("post_blackout_cost_s")
    rows = []
    for test, ref in ((NEW, SEARCH), (NEW, STOP), (SEARCH, STOP)):
        a, b = tables[test], tables[ref]
        mismatch = (a.first_loss.fillna(-1) != b.first_loss.fillna(-1)).sum()
        for metric in metrics:
            diff = (a[metric].astype(float) - b[metric].astype(float)).dropna()
            limits = [np.nan] * 4
            if len(diff):
                totals = np.zeros(DRAWS)
                for _, part in diff.groupby(a.category):
                    totals += rng.choice(part.to_numpy(), (DRAWS, len(part))).sum(
                        axis=1
                    )
                limits = np.quantile(totals / len(diff), [0.025, 0.975, 0.0125, 0.9875])
            rows.append(
                dict(
                    test=test,
                    reference=ref,
                    metric=metric,
                    n=len(diff),
                    first_loss_mismatch=int(mismatch),
                    delta=diff.mean(),
                    low=limits[0],
                    high=limits[1],
                    adjusted_low=limits[2],
                    adjusted_high=limits[3],
                )
            )
    return pd.DataFrame(rows)


def decision(e, p, phase, smoke):
    if smoke:
        return dict(status="smoke only", accepted=None)
    if (
        e.scenario.nunique() != 60
        or len(e) != 180
        or (e.termination == "smoke_limit").any()
    ):
        raise ValueError("Incomplete evaluation")
    g = summary(e)
    safety = dict(
        no_contacts=bool(g.physical_collision.sum() == 0),
        no_boundary=bool(g.boundary_violation.sum() == 0),
        completion=bool(g.loc[NEW, "safe_completion"] >= g.safe_completion.max()),
        unresolved=bool(g.loc[NEW, "unresolved"] <= g.loc[SEARCH, "unresolved"]),
    )
    q = p[(p.test == NEW) & (p.reference == SEARCH)].set_index("metric")
    valid = bool(
        q.first_loss_mismatch.max() == 0 and q.loc["first_reacquired", "n"] >= 2
    )
    margins = MARGINS.copy()
    if phase == "A":
        margins["post_blackout_cost_s"] = margins.pop("stable_cost_s")

    def minimized(key):
        return key.endswith("_cost_s")

    protected = {
        k: bool(q.loc[k, "high"] <= m if minimized(k) else q.loc[k, "low"] >= -m)
        for k, m in margins.items()
    }
    superior = {
        k: bool(
            q.loc[k, "adjusted_high"] < 0
            if minimized(k)
            else q.loc[k, "adjusted_low"] > 0
        )
        for k in PRIMARY[phase]
    }
    harm = [
        k
        for k, m in margins.items()
        if (q.loc[k, "low"] > m if minimized(k) else q.loc[k, "high"] < -m)
    ]
    status = (
        "safety failed"
        if not all(safety.values())
        else (
            "inconclusive"
            if not valid
            else (
                "degradation"
                if harm
                else (
                    "supported"
                    if all(protected.values()) and any(superior.values())
                    else "inconclusive"
                )
            )
        )
    )
    return dict(
        status=status,
        accepted=status == "supported",
        safety=safety,
        matched_exposure=valid,
        margins_met=protected,
        improved=superior,
        demonstrated_harm=harm,
    )


def plots(out, t, e, scenes):
    import matplotlib.pyplot as plt

    paths = []
    g = summary(e).reindex(POLICIES)
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.4), layout="constrained")
    colors = ["#596778", "#b46926", "#007974"]
    labels = ["Stop", "Original", "Refined"]
    for ax, key, title in zip(
        axes,
        ["horizon_following_pct", "first_reacquired", "unresolved"],
        ["Horizon following (%)", "First loss confirmed (%)", "Unresolved decisions"],
    ):
        values = g[key] * (100 if key == "first_reacquired" else 1)
        bars = ax.bar(labels, values, color=colors)
        ax.bar_label(
            bars, labels=[f"{x:.2f}" if np.isfinite(x) else "n/a" for x in values]
        )
        ax.set_title(title)
        ax.set_ylim(0, 115 if key != "unresolved" else max(1, 1.25 * values.max()))
    paths.append(out / "comparison.png")
    fig.savefig(paths[-1], dpi=120)
    plt.close(fig)
    for cat, group in t.groupby("category"):
        # Pick the first exposed stop world, falling back to first seed.
        subset = group[(group.policy == STOP) & ~group.visible]
        seed = (subset if len(subset) else group).seed.min()
        scene = next(s for s in scenes if s["seed"] == seed)
        fig, (ax, dist, vis) = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
        for i, label in enumerate(POLICIES):
            d = group[(group.seed == seed) & (group.policy == label)]
            if not i:
                ax.plot(d.tx, d.ty, "k--", label="Target")
                for j, obj in enumerate(scene["objects"]):
                    x, y = d[f"obs{j}_x"], d[f"obs{j}_y"]
                    ax.add_patch(
                        plt.Circle(
                            (x.iloc[0], y.iloc[0]),
                            obj["radius"],
                            color="grey",
                            alpha=0.45,
                        )
                    )
                    ax.plot(x, y, "k:")
            ax.plot(d.x, d.y, color=colors[i], label=labels[i])
            dist.plot(d.step * DT, d.distance, color=colors[i])
            vis.step(d.step * DT, i + 0.55 * d.visible, color=colors[i], where="post")
            hits = d[d.observed_state == "REACQUIRED"]
            vis.scatter(hits.step * DT, [i + 0.55] * len(hits), color=colors[i])
        ax.set(aspect="equal", xlabel="x (m)", ylabel="y (m)")
        ax.legend(fontsize=7)
        dist.axhspan(0.8, 1.2, color="#007974", alpha=0.13)
        dist.set(xlabel="Time (s)", ylabel="Center distance (m)")
        vis.set(
            yticks=range(3),
            yticklabels=labels,
            xlabel="Time (s)",
            title="High = visible, dot = confirmed",
        )
        fig.suptitle(scene["scenario"] + " / " + cat)
        paths.append(out / (cat + ".png"))
        fig.savefig(paths[-1], dpi=120)
        plt.close(fig)
    return paths


def report(folder, parts, initial, start):
    config = registered(folder, initial)
    scenes = json.loads((folder / "scenario_manifest.json").read_text())["scenes"]
    if any(h.digest(folder / s["file"]) != s["sha256"] for s in scenes):
        raise ValueError("Changed scenario")
    lines = [
        "Lesson 16A | " + str(folder),
        (
            "SMOKE ONLY. Shortened follow-up. No statistical decision."
            if config["smoke"]
            else "Independent validation"
        ),
        (folder / "root_cause_audit.txt").read_text(encoding="utf8"),
        PROTOCOL,
        "Controller uses an ideal center detector and obstacle-only hidden scans. V3 can override stops. No retraining or promotion.",
        "Actual hidden percentage pools hidden in-band ticks. Paired hidden_pct uses joint episode percentages. Empty exposure is undefined.",
        "First visibility and confirmation start at loss. Confirmation needs three hits. Stable time starts at confirmation and ends on the fifth in-band confirmed tick.",
        "Conditional clocks use observed milestones only. Censored counts include subsequent losses. A new loss interrupts stability. Unresolved decisions are counted per tick.",
        "Horizon following divides by 150 even for early exits. Distances in m, times in seconds, compute times in microseconds. Rates are fractions unless marked pct.",
        "All deltas are test minus reference. n counts paired worlds with data. Lower costs and counts favor test. See category summaries and event tables for denominators.",
    ]
    result = dict(smoke=config["smoke"], promoted=False, trained=False)
    for phase in "AB":
        out = folder / phase
        e, t, r = parts[phase]
        expected = {
            (s["scenario"], s["seed"], s["category"])
            for s in scenes
            if s["phase"] == phase
        }
        if set(zip(e.scenario, e.seed, e.category)) != expected:
            raise ValueError("Missing or unexpected scenario")
        p = paired(e, phase)
        g = summary(e)
        categories = pd.concat(
            {name: summary(d) for name, d in e.groupby("category")}, names=["category"]
        )
        g.to_csv(out / "summary.csv")
        categories.to_csv(out / "category_summary.csv")
        p.to_csv(out / "paired_comparisons.csv", index=False)
        plots(out, t, e, scenes)
        result[phase] = decision(e, p, phase, config["smoke"])
        lines.extend(
            [
                "Phase " + phase,
                json.dumps(result[phase], indent=2),
                g.T.to_string(),
                categories[
                    [
                        "n",
                        "exposed",
                        "losses",
                        "recovered",
                        "censored",
                        "stable_censored",
                        "actual_hidden_pct",
                        "horizon_following_pct",
                    ]
                ].to_string(),
                p.to_string(index=False),
                "Unfinished events",
                r.loc[
                    r.censor_reason != "",
                    [
                        "scenario",
                        "policy",
                        "loss",
                        "reacquired",
                        "end",
                        "censor_reason",
                    ],
                ].to_string(index=False),
            ]
        )
    if history() != {k: v for k, v in initial.items() if k != "registration"}:
        raise ValueError("Historical files or implementation changed")
    h.save(folder / "acceptance.json", result)
    lines.append(f"Archive hashes verified. Elapsed {perf_counter()-start:.1f} s")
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
    return result
