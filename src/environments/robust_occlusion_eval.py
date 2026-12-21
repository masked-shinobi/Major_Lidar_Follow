"""Lesson 16C. Historical replays and a registered, separate final stress test."""

from datetime import datetime
from pathlib import Path
from itertools import islice
from time import perf_counter
from uuid import uuid4
import json
import re

import numpy as np
import pandas as pd

from . import occlusion_safety_eval as b
from . import occlusion_safety_v5 as v5

d, sim, h, prev = b.diag, b.sim, b.h, b.prev
ARCHIVE = prev.ROOT / "target_occlusion_safety_20261220_183704_14cad7b4"
AUDIT = h.ROOT / "docs/lesson16c_safety_audit.md"
FAIL = "stop_resume_017"
V3, V4, V5 = b.SEARCH, b.NEW, "V5_search"
ARMS = (V3, V4, V5)
GROUPS = ("restart", "reversal", "approach", "direction", "close", "dynamic")
MARGINS = dict(b.MARGINS)
N, DT = b.N, b.DT
DRAWS = 5000
SEED = 160316
PROTOCOL = """V5 minus V4 original search is primary. V3 is a paired reference.
Require both diagnostic failures resolved, no historical safe episode lost,
zero independent candidate contacts and boundary violations and no decrease
in observed safe completion versus V4. Require all seven adverse 95% bounds
within the Lesson 16B margins. Use 5000 percentile bootstrap draws of paired
worlds within category. Category analyses are descriptive. First-loss recovery
requires jointly exposed pairs. First-loss mismatch or fewer than two exposed
pairs makes recovery evidence inconclusive. Missing confirmation or stability
after exposure costs 15 s. Stable success requires five confirmed in-zone
frames. Stability cost starts at loss. Conditional observed times are separate.
Horizon following divides by 150 including failures. Reject for failed safety
or demonstrated degradation beyond a margin. A crossing interval is inconclusive.
Simulation research preference orders observed contacts plus boundary violations,
safe completion, failed diagnostic replays, new V5 historical failures,
horizon following and unresolved ticks. No automatic promotion.
Zero observed events cannot establish universal safety."""
EXTRA = [
    "intervention_pct",
    "unresolved_pct",
    "step_us",
    "reserve_actions",
    "reserve_blocked",
    "emergency_pct",
    "inference_active_us",
]


def previous(name):
    return next(
        s
        for s in json.loads((ARCHIVE / "scenario_manifest.json").read_text())["scenes"]
        if s["scenario"] == name
    )


def history_cases():
    cases = b.historical()
    for name in ["blackout_000", "blackout_002", "blackout_003", "blackout_001"]:
        cases.append((ARCHIVE, previous(name)))
    return cases


def frozen():
    old = json.loads((ARCHIVE / "integrity.json").read_text())
    if not old["unchanged"]:
        raise ValueError("Lesson 16B integrity")
    for name, digest in old["files"].items():
        if h.digest(ARCHIVE / name) != digest:
            raise ValueError(name)
    for name, digest in old["verified"].items():
        if (
            Path(name).suffix in (".py", ".zip", ".yaml")
            and h.digest(Path(name)) != digest
        ):
            raise ValueError(name)
    # Exclude the live notebook because Jupyter autosaves outputs during Run All.
    files = {
        k: v
        for k, v in b.history().items()
        if Path(k).name != "21_robust_occlusion_safety.ipynb"
    }
    for path in (
        Path(__file__),
        Path(v5.__file__),
        AUDIT,
        ARCHIVE / "integrity.json",
        h.ROOT / "notebooks/05_robot_simulation/20_occlusion_safety_validation.ipynb",
    ):
        files[str(path)] = h.digest(path)
    return files


def moving(seed, reverse):
    rng = np.random.default_rng(seed)
    for _ in range(1000):
        f = rng.uniform(3, 7, 2)
        a = rng.uniform(-np.pi, np.pi)
        start = f + d.v3.rotation(a) @ [rng.uniform(2.1, 2.95), 0.0]
        sign = rng.choice([-1, 1])
        k = int(rng.integers(16, 27))
        if reverse:
            heading = a + sign * rng.uniform(0.08, 0.32)
            spin = int(rng.integers(22, 29))
            commands = np.tile([rng.uniform(0.16, 0.255), 0.0], (N, 1))
            commands[k : k + spin] = [0.0, sign * np.pi / (DT * spin)]
            events = {str(k + 1): "turn", str(k + spin + 1): "reverse"}
            windows = [[k - 3, k + spin + int(rng.integers(7, 14))]]
        else:
            heading = a + np.pi + sign * rng.uniform(0.38, 0.60)
            commands = np.tile([rng.uniform(0.18, 0.27), 0.0], (N, 1))
            events = {}
            windows = [[k, k + int(rng.integers(8, 24))]]
        target = [*start, float(np.arctan2(np.sin(heading), np.cos(heading)))]
        path = sim.robot_path(target, commands)
        if sim.valid(f, path, []):
            return dict(
                seed=seed,
                phase="A",
                follower=[*f, a],
                target=target,
                objects=[],
                commands=commands.tolist(),
                events=events,
                windows=windows,
            )
    raise ValueError(seed)


def design(smoke=False):
    base = 32600000 if smoke else 31600000
    design = sim.Design(per_a=20, per_b=10, seed_a=base, seed_b=base + 1000)
    worlds = list(islice(sim.generate(design), 100))
    groups = {k: [] for k in GROUPS}
    for i in range(20):
        stop = worlds[40 + i]
        resume = int(next(k for k, v in stop["events"].items() if v == "resume"))
        start = resume - 3 - i % 6
        stop["windows"] = [[start, start + (12, 16, 20, 24)[i % 4]]]
        groups["restart"].append(stop)
        groups["reversal"].append(moving(base + 2000 + i, True))
        groups["approach"].append(moving(base + 3000 + i, False))
        groups["direction"].append(dict(worlds[80 + i], phase="D", windows=[]))
        groups["close"].append(dict(b.close_scene(base + 4000 + i), phase="D"))
        # Natural line-of-sight blocking by a moving disk. Record nonexposures too.
        groups["dynamic"].append(prev.geometric(30 + i, base + 5000))
    used = set()
    signatures = set()
    for path in prev.ROOT.rglob("scenario_manifest.json"):
        if path.relative_to(prev.ROOT).parts[0].startswith("target_occlusion_robust_"):
            continue
        for archived in json.loads(path.read_text())["scenes"]:
            used.add(archived["seed"])
            if "commands" in archived:
                signatures.add(prev.prior.signature(archived))
    for path in (h.ROOT / "models").rglob("config.json"):
        used.update(map(int, re.findall(r'"seed"\s*:\s*(\d+)', path.read_text())))
    result = []
    for category, group in groups.items():
        for i, s in enumerate(group):
            s.update(scenario=f"{category}_{i:03}", category=category)
            b.validate(s)
            signature = prev.prior.signature(s)
            if s["seed"] in used or signature in signatures:
                raise ValueError("Overlapping world or seed")
            used.add(s["seed"])
            signatures.add(signature)
            if not smoke or i == 0:
                result.append(s)
    return result


def prepare(smoke=False):
    import torch

    torch.set_num_threads(1)
    hashes = frozen()
    policy = prev.prior.ev.frozen()
    scenes = design(smoke)
    folder = prev.ROOT / (
        "target_occlusion_robust_"
        + ("smoke_" if smoke else "")
        + datetime.now().strftime("%Y%m%d_%H%M%S_")
        + uuid4().hex[:8]
    )
    folder.mkdir()
    (folder / "root_cause_audit.md").write_bytes(AUDIT.read_bytes())
    h.save(
        folder / "config.json",
        dict(
            smoke=smoke,
            limit=85 if smoke else N,
            dt=DT,
            horizon=N,
            arms=ARMS,
            groups=GROUPS,
            observer=vars(prev.CFG),
            inputs=prev.integrity(),
            angle=v5.OUTWARD,
            bootstrap_seed=SEED,
            draws=DRAWS,
            protocol=PROTOCOL,
            margins=MARGINS,
            threads=1,
        ),
    )
    prev.manifest(folder, scenes)
    h.save(
        folder / "historical_manifest.json",
        dict(
            failures=[d.failed_scene(), previous(FAIL)],
            cases=[dict(root=str(root), scene=s) for root, s in history_cases()],
        ),
    )
    for file in (
        "config.json",
        "scenario_manifest.json",
        "historical_manifest.json",
        "root_cause_audit.md",
    ):
        hashes[str(folder / file)] = h.digest(folder / file)
    h.save(folder / "registered.json", hashes)
    return folder, policy, scenes, hashes


def verify(folder, hashes):
    if hashes != json.loads((folder / "registered.json").read_text()):
        raise ValueError("Registration changed")
    for name, digest in hashes.items():
        if h.digest(Path(name)) != digest:
            raise ValueError(name)
    cfg = json.loads((folder / "config.json").read_text())
    if (
        cfg["protocol"] != PROTOCOL
        or cfg["margins"] != MARGINS
        or cfg["draws"] != DRAWS
        or cfg["bootstrap_seed"] != SEED
    ):
        raise ValueError("Protocol changed")
    return cfg


def run(root, s, label, policy, limit=N):
    adapter = {V5: v5.CandidateEnv, V4: b.safety.CandidateEnv}.get(label)
    row, t, events = d.rollout(root, s, label, policy, limit, candidate_env=adapter)
    if label == V5:
        override = t.v5_override == True
        t.loc[override, "mode"] = "reserve_turn_or_hold"
        t.loc[override, "evasive"] = t.loc[override, "w"].abs() > 1e-6
        row["avoidance"] = int(t.evasive.sum())
    row.update(
        reserve_actions=int(t.v5_override.sum()) if label == V5 else 0,
        reserve_blocked=int(t.v5_blocked.sum()) if label == V5 else 0,
        intervention_pct=100 * row["interventions"] / row["steps"],
        unresolved_pct=100 * row["unresolved"] / row["steps"],
        emergency_pct=100 * row["emergency_stops"] / row["steps"],
        inference_active_us=t.loc[t.inference_us > 0, "inference_us"].mean(),
    )
    return row, t, events


def batch(folder, policy, cases, arms, limit, name):
    rows, traces, events = [], [], []
    for i, (root, s) in enumerate(cases, 1):
        for label in arms:
            row, t, r = run(root, s, label, policy, limit)
            rows.append(row)
            traces.append(t)
            events.extend(r)
        if i % 10 == 0:
            print(name, i, "worlds complete", flush=True)
    return b.save(folder / name, rows, traces, events)


def diagnostics(folder, policy):
    rows, traces, events, branches = [], [], [], []
    for root, scene, arms in [
        (ARCHIVE, previous(FAIL), (*b.POLICIES, V5)),
        (d.ARCHIVE, d.failed_scene(), ARMS),
    ]:
        source = (
            ARCHIVE / ("stress" if root == ARCHIVE else "replay") / "trajectories.csv"
        )
        original = pd.read_csv(source, low_memory=False)
        for label in arms:
            row, t, r = run(root, scene, label, policy)
            if label != V5:
                ref = original[
                    (original.scenario == scene["scenario"])
                    & (original.policy == label)
                ]
                fields = ["x", "y", "tx", "ty", "v", "w", "gap", "forecast_min"]
                np.testing.assert_allclose(
                    t[fields], ref[fields], atol=1e-6, rtol=0, equal_nan=True
                )
                for k in ("visible", "mode", "unresolved"):
                    if (
                        t[k].fillna("missing").tolist()
                        != ref[k].fillna("missing").tolist()
                    ):
                        raise ValueError(k)
                if row["target_contact"]:
                    branches.append(
                        d.alternatives(t, scene).assign(scenario=scene["scenario"])
                    )
            rows.append(row)
            traces.append(t)
            events.extend(r)
    e, t = b.save(folder / "replay", rows, traces, events)
    pd.concat(branches).to_csv(folder / "replay/physical_witnesses.csv", index=False)
    replay_plot(folder, t)
    return e


def regressions(folder, policy):
    return batch(folder, policy, history_cases(), (V4, V5), N, "historical")[0]


def stress(folder, policy, scenes, hashes):
    cfg = verify(folder, hashes)
    if scenes != json.loads((folder / "scenario_manifest.json").read_text())["scenes"]:
        raise ValueError("Changed worlds")
    return batch(
        folder, policy, [(folder, s) for s in scenes], ARMS, cfg["limit"], "stress"
    )[0]


def arc_probe(folder, policy):
    """Offline counterfactual continuation of the first escape arc."""
    from contextlib import closing

    s = previous(FAIL)
    rows = []
    with closing(sim.ScheduledV3(ARCHIVE / s["file"], s)) as child:
        env = b.safety.CandidateEnv(prev.prior._V4Task(child, h.COMMON), s, policy)
        env.reset()
        for k in range(1, N + 1):
            control = env.control
            obs = control.obs.copy()
            info, data, done = env.step()
            if 70 <= k <= 81:
                R = float(obs[:36].min()) * d.v3.LIDAR_MAX
                for label, command in [
                    ("arc", [0.6, -1.5]),
                    ("turn", [0.0, -1.5]),
                    ("stop", [0.0, 0.0]),
                ]:
                    _, decision = d.v3.decide(
                        obs, command, [0.0, 0.0], control.tracker, control.shield
                    )
                    rows.append(
                        dict(
                            step=k,
                            probe=label,
                            nearest_m=R,
                            stationary_slack_m=R * (1 - np.sin(np.pi / 35)) - 0.30,
                            predicted_min_gap=decision["candidate_min"],
                            rejection=decision["intervention_reason"],
                        )
                    )
            if done:
                break
    probes = pd.DataFrame(rows)
    probes.to_csv(folder / "replay/arc_probe.csv", index=False)
    return probes


def replay_plot(folder, t):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 3, figsize=(14, 7), layout="constrained")
    colors = {b.STOP: "#777777", V3: "#465c85", V4: "#b35a27", V5: "#087762"}
    for (name, g), axs in zip(t.groupby("scenario"), axes):
        ax, dist, forecast = axs
        for label, part in g.groupby("policy"):
            q = part[part.step.between(35, 95)]
            ax.plot(q.x, q.y, color=colors[label], label=label)
            dist.plot(q.time_s, q.gap, color=colors[label], label=label)
            if label == V4:
                ax.plot(q.tx, q.ty, "k--", label="Target")
                forecast.plot(q.time_s, q.gap, label="Actual V4")
                forecast.plot(
                    q.time_s, q.forecast_min, ":", label="Predicted V4 minimum"
                )
                forecast.plot(
                    q.time_s, q.forecast_next, "--", label="Predicted next tick"
                )
        ax.set(title=name, xlabel="x (m)", ylabel="y (m)", aspect="equal")
        dist.legend(fontsize=7)
        forecast.legend(fontsize=7)
        for axis in (dist, forecast):
            axis.set(xlabel="Time (s)", ylabel="Target gap (m)")
            axis.axhline(0, lw=0.8, color="k")
            if name == d.FAILURE:
                axis.axvspan(5.8, 7.3, color="gray", alpha=0.15)
            axis.axvline(7 if name == FAIL else 6.1, ls=":", color="black")
    fig.savefig(folder / "replay/collision_comparison.png", dpi=130)
    plt.close(fig)


def summary(e):
    base = b.summary(e)
    return base.join(e.groupby("policy")[[k for k in EXTRA if k not in base]].mean())


def compare(e):
    if (
        set(e.policy) != set(ARMS)
        or e.duplicated(["scenario", "policy"]).any()
        or not e.groupby("scenario").size().eq(3).all()
        or e.groupby("scenario")[["category", "seed"]].nunique().ne(1).any().any()
    ):
        raise ValueError("Unpaired worlds")
    rng = np.random.default_rng(SEED)
    rows = []
    for category, g in [("overall", e), *e.groupby("category")]:
        tables = {
            k: part.set_index("scenario").sort_index()
            for k, part in g.groupby("policy")
        }
        for label, ref in ((V5, V4), (V5, V3), (V4, V3)):
            x, y = tables[label], tables[ref]
            mismatch = int((x.first_loss.fillna(-1) != y.first_loss.fillna(-1)).sum())
            for k in b.METRICS + EXTRA:
                diff = (x[k].astype(float) - y[k].astype(float)).dropna()
                lo = hi = np.nan
                if len(diff):
                    totals = np.zeros(DRAWS)
                    for _, part in diff.groupby(x.category):
                        totals += rng.choice(part.values, (DRAWS, len(part))).sum(
                            axis=1
                        )
                    lo, hi = np.quantile(totals / len(diff), [0.025, 0.975])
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


def decision(replay, reg, e, paired, smoke):
    resolved = replay[replay.policy == V5].set_index("scenario").safe_completion
    controls = reg.pivot(index="scenario", columns="policy", values="safe_completion")
    if (
        set(resolved.index) != {d.FAILURE, FAIL}
        or not resolved.index.is_unique
        or set(controls.columns) != {V4, V5}
        or controls.isna().any().any()
        or set(controls.index) != {s["scenario"] for _, s in history_cases()}
    ):
        raise ValueError("Missing historical evidence")
    regressions = controls.index[(controls[V4] == 1) & (controls[V5] != 1)].tolist()
    result = dict(
        smoke=smoke,
        promoted=False,
        trained=False,
        diagnostic_pass=bool(resolved.eq(1).all()),
        historical_regressions=regressions,
    )
    if smoke:
        return dict(
            **result,
            status="inconclusive",
            accepted=None,
            reason="Independent evaluation pending",
        )
    if (
        b.Counter(e.category) != {k: 60 for k in GROUPS}
        or (e.termination == "smoke_limit").any()
        or e.safe_completion.isna().any()
    ):
        raise ValueError("Incomplete independent run")
    g = summary(e)
    safe = bool(
        result["diagnostic_pass"]
        and not regressions
        and g.loc[V5, "physical_collision"] == 0
        and g.loc[V5, "boundary_violation"] == 0
        and g.loc[V5, "safe_completion"] >= g.loc[V4, "safe_completion"]
    )
    q = paired[
        (paired.category == "overall")
        & (paired.policy == V5)
        & (paired.reference == V4)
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
        "rejected"
        if not safe or harms
        else "accepted" if matched and all(passes.values()) else "inconclusive"
    )

    # Prioritize observed safety and resolution of the two failures in simulation research.
    def rank(name):
        arm = replay[replay.policy == name]
        return (
            int(g.loc[name, "physical_collision"] + g.loc[name, "boundary_violation"]),
            -g.loc[name, "safe_completion"],
            int((arm.safe_completion != 1).sum()),
            len(regressions) if name == V5 else 0,
            -g.loc[name, "horizon_following_pct"],
            g.loc[name, "unresolved"],
        )

    return dict(
        **result,
        status=status,
        accepted=status == "accepted",
        safety_pass=safe,
        matched=matched,
        margins_met=passes,
        demonstrated_harm=harms,
        simulation_research_only=min((V4, V5, V3), key=rank),
    )


def report(folder, hashes, replay, reg, e, start):
    import matplotlib.pyplot as plt

    cfg = verify(folder, hashes)
    if any(hashes.get(k) != v for k, v in frozen().items()):
        raise ValueError("Archive changed")
    scenes = json.loads((folder / "scenario_manifest.json").read_text())["scenes"]
    if set(zip(e.scenario, e.seed, e.category)) != {
        (s["scenario"], s["seed"], s["category"]) for s in scenes
    }:
        raise ValueError("Cohort changed")
    if any(h.digest(folder / s["file"]) != s["sha256"] for s in scenes):
        raise ValueError("World changed")
    p = compare(e)
    g = summary(e)
    cats = pd.concat(
        {k: summary(part) for k, part in e.groupby("category")}, names=["category"]
    )
    decision_data = decision(replay, reg, e, p, cfg["smoke"])
    h.save(folder / "acceptance.json", decision_data)
    g.to_csv(folder / "overall.csv")
    cats.to_csv(folder / "categories.csv")
    p.to_csv(folder / "paired_comparisons.csv", index=False)
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), layout="constrained", sharex=True)
    for ax, k, title in zip(
        axes,
        ["physical_collision", "horizon_following_pct", "intervention_pct"],
        ["Collision episodes", "Horizon following (%)", "Intervention ticks (%)"],
    ):
        cats[k].unstack().reindex(columns=ARMS).plot.bar(
            ax=ax, color=["#465c85", "#b35a27", "#087762"], rot=15
        )
        ax.set(ylabel=title, xlabel="")
        if ax != axes[0]:
            ax.get_legend().remove()
    fig.savefig(folder / "comparison.png", dpi=130)
    plt.close(fig)
    fields = [
        "scenario",
        "policy",
        "steps",
        "physical_collision",
        "boundary_violation",
        "safe_completion",
        "min_clearance",
        "horizon_following_pct",
        "first_stable",
        "unresolved",
        "reserve_actions",
    ]
    lines = [
        "Lesson 16C | " + str(folder),
        (
            "SMOKE ONLY. Shortened stress episodes cannot establish acceptance."
            if cfg["smoke"]
            else "Final independent validation"
        ),
        AUDIT.read_text(),
        PROTOCOL,
        json.dumps(MARGINS, indent=2),
        "Diagnostic evidence",
        replay[fields].to_string(index=False),
        "Historical evidence",
        reg[fields].to_string(index=False),
        "Historical diagnostics only. Holding orientation can reduce following despite safe completion.",
        summary(reg)[
            [
                "safe_completion",
                "horizon_following_pct",
                "mae",
                "first_stable",
                "intervention_pct",
                "unresolved",
            ]
        ].to_string(),
        "Fresh stress worlds",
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
        "First recovery rates use exposed worlds. Failed confirmations and stable returns cost 15 seconds. Observed times condition on success.",
        "Tracking includes early exits. Swept follower clearance includes disk gaps and walls. Predicted gap is the nominal V3 target minimum.",
        "Interventions, emergency stops and unresolved decisions count ticks. Percentages average episode frequencies. Reserve actions and blocks are means per episode.",
        "Times are microseconds per tick, excluding diagnostic rescoring. Active inference excludes skipped calls. Rates are fractions unless marked pct.",
        "V5 minus V4, paired overall 95% intervals",
        p[(p.category == "overall") & (p.reference == V4)].to_string(index=False),
        "Individual stress failures",
        e[e.physical_collision | e.boundary_violation | e.target_lost][
            fields
        ].to_string(index=False),
        json.dumps(decision_data, indent=2),
        "Any research preference orders independent contacts plus boundary violations, safe completion, failed diagnostic replays, new V5 historical regressions, horizon following and unresolved counts. No deployment or universal safety claim.",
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
    return decision_data
