"""Generate matched result tables, evidence and figures from validated episodes."""
import numpy as np
import pandas as pd

from benchmark import CONFIGS, schedule
from metrics import episode_metrics, motion, trace
from paired_stats import H4, PRACTICAL_PP, bootstrap, discordance, wilson
from store import PROJECT, ROOT, completed, digest, load, write

# Use individual arm-by-simulator scenario denominators for binary intervals.
BINARY = ("safe", "unsafe_geometry_or_contact", "native_contact", "geometric_contact",
          "follower_target", "follower_obstacle", "target_obstacle", "follower_boundary",
          "target_boundary", "boundary")
TRANSFER = ("horizon_pct", "mae_m", "rmse_m", "min_clearance_m", "near_contact_pct",
            "loss_events", "reacquired_events", "stable_events", "censored_reacquisition",
            "censored_stability", "reacquire_s_conditional_mean", "stable_s_conditional_mean",
            "intervention_ticks", "unresolved_ticks", "emergency_stops", "follower_motion_mae_v",
            "follower_motion_mae_w", "target_motion_mae_v", "target_motion_mae_w",
            "controller_ms_mean", "controller_ms_p95", "controller_ms_p99", "controller_ms_p100",
            "inference_ms_mean", "controller_deadlines_missed", "loop_deadlines_missed",
            "active_rtf", "cpu_pct_one_core", "peak_sampled_rss_mib", "elapsed_s", *BINARY)


def factorial(data):
    lookup = data.set_index(["simulator", "configuration", "case"]).sort_index()
    if not lookup.index.is_unique:
        raise ValueError("Duplicate simulator/configuration/scenario record")

    def arm(engine, label, metric):
        return lookup.loc[(engine, label), metric].sort_index().astype(float)

    cases = data.drop_duplicates("case").set_index("case")["category"]
    effects = []

    def add(label, engine, endpoint, difference, baseline=None, confirmatory=False):
        groups = cases.loc[difference.index]
        for category in ["all", *sorted(groups.unique())]:
            keep = np.ones(len(groups), dtype=bool) if category == "all" else groups == category
            out = bootstrap(difference[keep], groups[keep], None if baseline is None else baseline[keep])
            confirmed = confirmatory and category == "all"
            good = out["ci97_5_low"] is not None and out["ci97_5_low"] > PRACTICAL_PP
            effects.append(dict(simulator=engine, contrast=label, endpoint=endpoint, category=category,
                                confirmatory=confirmed, practical_threshold_pp=PRACTICAL_PP if confirmed else None,
                                exceeds_adjusted_threshold=good if confirmed else None, **out))

    for endpoint in ("horizon_pct", "mae_m"):
        advantage = {}
        for engine in ("ir", "gazebo"):
            classical = arm(engine, "C4", endpoint)
            hybrids = pd.concat([arm(engine, h, endpoint) for h in H4], axis=1)
            advantage[engine] = hybrids.sub(classical, axis=0).mean(axis=1, skipna=False)
            add("H4 mean − C4", engine, endpoint, advantage[engine],
                classical if endpoint == "horizon_pct" else None, endpoint == "horizon_pct")
            for label, a, b in [(f"{h} − C4", h, "C4") for h in H4] + [
                ("H5-101 − C5", "H5-101", "C5"), ("H5-101 − H4-101", "H5-101", "H4-101"),
                ("SS-101 − H4-101", "SS-101", "H4-101")]:
                ref = arm(engine, b, endpoint)
                add(label, engine, endpoint, arm(engine, a, endpoint) - ref,
                    ref if endpoint == "horizon_pct" else None)
        add("H4 advantage difference", "gazebo − ir", endpoint, advantage["gazebo"] - advantage["ir"])
    for engine in ("ir", "gazebo"):
        for label, left, right in [("H5-101 − H4-101", "H5-101", "H4-101"),
                                    ("SS-101 − H4-101", "SS-101", "H4-101")]:
            for metric in ("safe", "unsafe_geometry_or_contact", "min_clearance_m", "intervention_ticks"):
                add(label, engine, metric, arm(engine, left, metric) - arm(engine, right, metric))
    safety_pairs = []
    for label in CONFIGS:
        for metric in TRANSFER:
            ir, gz = arm("ir", label, metric), arm("gazebo", label, metric)
            add(label, "gazebo − ir", metric, gz - ir)
            if metric in ("horizon_pct", "mae_m"):
                add(label, "|gazebo − ir|", metric, (gz - ir).abs())
            if metric in BINARY:
                safety_pairs.append(dict(configuration=label, endpoint=metric,
                                         **discordance(ir.to_numpy(), gz.to_numpy())))
    return pd.DataFrame(effects), pd.DataFrame(safety_pairs)


def export(frame, path, *, latex=False):
    frame.to_csv(path.with_suffix(".csv"), index=False)
    if latex:
        path.with_suffix(".tex").write_text(frame.to_latex(index=False, escape=True, na_rep="--",
                                                            float_format=lambda x: f"{x:.3f}"))


def matched_motion(traces):
    out = []
    for (engine, case, label), (initial, left) in sorted(traces.items()):
        if engine != "ir" or ("gazebo", case, label) not in traces:
            continue
        other, right = traces["gazebo", case, label]
        n = min(len(left), len(right))
        row = dict(case=case, configuration=label, matched_ticks=n)
        for owner in ("follower", "target"):
            first = np.asarray([motion(a, b, owner) for a, b in zip([initial, *left], left[:n])])
            second = np.asarray([motion(a, b, owner) for a, b in zip([other, *right], right[:n])])
            for i, unit in enumerate(("v_m_s", "w_rad_s")):
                row[f"{owner}_cross_simulator_mae_{unit}"] = float(np.abs(second - first).mean(axis=0)[i]) if n else None
        out.append(row)
    return pd.DataFrame(out)


def report(split, version):
    out = ROOT / "artifacts" / split / "report"
    reporting = {
        name: checksum for line in (ROOT / "reporting.sha256").read_text().splitlines()
        for checksum, name in (line.split(maxsplit=1),)
    }
    for name, checksum in reporting.items():
        if digest(PROJECT / name) != checksum:
            raise ValueError(f"Publication analysis input changed: {name}")
    jobs = [job for engine in ("ir", "gazebo") for job in schedule(split, engine, version)]
    episodes, failures, recovery, distances, latency, traces, sources = [], [], [], [], [], {}, {}
    for folder, _, identity in jobs:
        result = completed(folder, identity)
        if result is None:
            raise RuntimeError(f"Incomplete {split} benchmark; missing {folder}")
        rows = trace(folder)
        row, extras = episode_metrics(folder, result, rows)
        key = row["simulator"], row["case"], row["configuration"]
        traces[key] = (extras["initial"], rows)
        label = dict(zip(("simulator", "case", "configuration"), key))
        relative = folder.relative_to(PROJECT).as_posix()
        row["artifact"] = relative
        episodes.append(row)
        sources[relative] = digest(folder / "result.json")
        for event in extras["recovery"]:
            recovery.append(dict(**label, **event))
        distances.extend(dict(**label, step=r["step"], distance_m=r["distance_m"]) for r in rows)
        latency.extend(dict(**label, step=r["step"], controller_ms=r["controller_ms"],
                            inference_ms=r["inference_ms"]) for r in rows)
        if not row["safe"] or row["unresolved_ticks"] or row["censored_reacquisition"] or row["censored_stability"]:
            failures.append(dict(**row, **extras))
    out.mkdir(parents=True, exist_ok=True)
    data = pd.DataFrame(episodes)
    arms = ["simulator", "configuration"]
    summary_metrics = ["horizon_pct", "executed_pct", "mae_m", "rmse_m", "min_clearance_m",
                       "near_contact_pct", "visible_pct", "intervention_pct", "controller_ms_mean"]
    groups = data.groupby(arms)
    summary = groups[summary_metrics].mean().join(groups["horizon_pct"].std().rename("episode_sample_sd_pp"))
    summary = summary.join(groups["safe"].agg(["sum", "count"]).rename(columns={"sum": "safe", "count": "n"}))
    summary = summary.reset_index()
    categories = data.groupby([*arms, "category"])[summary_metrics + ["safe"]].agg(["mean", "count"])
    categories.columns = ["_".join(col) for col in categories.columns]
    export(categories.reset_index(), out / "categories")
    export(summary, out / "results", latex=True)
    export(data, out / "episodes")
    totals = ["loss_events", "reacquired_events", "stable_events", "censored_reacquisition",
              "censored_stability", "native_contact_events", "geometric_contact_events",
              "near_contact_ticks", "intervention_ticks", "unresolved_ticks", "emergency_stops",
              "controller_deadlines_missed", "loop_deadlines_missed"]
    means = ["near_contact_pct", "active_rtf", "cpu_pct_one_core", "peak_sampled_rss_mib",
             "mean_abs_delta_v", "mean_abs_delta_w", "mean_abs_residual_v", "mean_abs_residual_w",
             "follower_motion_mae_v", "follower_motion_mae_w", "target_motion_mae_v", "target_motion_mae_w"]
    operational = groups[totals].sum().join(groups[means].mean())
    observed = operational["loss_events"].replace(0, np.nan)
    operational["reacquired_per_loss"] = operational["reacquired_events"] / observed
    operational["stable_per_loss"] = operational["stable_events"] / observed
    export(operational.reset_index(), out / "operations", latex=True)
    export(pd.DataFrame(recovery, columns=["simulator", "case", "configuration", "loss", "first_visible",
                                          "reacquired", "stable", "hidden_ticks", "end", "lost_s", "visibility_s",
                                          "reacquire_s", "stable_s", "censored", "stable_censored", "censor_reason"]),
           out / "recovery")
    export(pd.DataFrame(distances), out / "following_distances")
    times = pd.DataFrame(latency, columns=[*arms, "case", "step", "controller_ms", "inference_ms"])
    export(times, out / "latency_ticks")
    timing = []
    for key, group in times.groupby(arms):
        for name in ("controller_ms", "inference_ms"):
            v = group[name].dropna()
            timing.append(dict(zip(arms, key), metric=name, count=len(v), mean=v.mean(),
                               p95=v.quantile(.95), p99=v.quantile(.99), maximum=v.max()))
    export(pd.DataFrame(timing), out / "latency_summary", latex=True)
    export(matched_motion(traces), out / "motion_response_pairs")
    write(out / "failures.json", failures)
    write(out / "provenance.json", dict(version=version, records=sources, split=split, reporting_files=reporting))
    if split == "smoke":
        return
    effects, safety_pairs = factorial(data)
    export(effects, out / "paired_effects")
    export(effects[effects["confirmatory"]], out / "confirmatory", latex=True)
    export(safety_pairs, out / "paired_safety")
    safety_rows = []
    for key, group in groups:
        for endpoint in BINARY:
            count = int(group[endpoint].sum())
            lo, hi = wilson(count, len(group))
            safety_rows.append(dict(zip(arms, key), endpoint=endpoint, events=count, n=len(group),
                                    ci95_low=lo, ci95_high=hi))
    export(pd.DataFrame(safety_rows), out / "safety_intervals", latex=True)
    seed_rows = []
    for engine, group in summary[summary["configuration"].isin(H4)].groupby("simulator"):
        seed_rows.append(dict(simulator=engine, seeds=len(group),
                              mean_horizon_pct=group["horizon_pct"].mean(),
                              sample_sd_seed_means_pp=group["horizon_pct"].std(ddof=1),
                              min_seed_mean_pct=group["horizon_pct"].min(),
                              max_seed_mean_pct=group["horizon_pct"].max()))
    export(pd.DataFrame(seed_rows), out / "seed_variation", latex=True)
    from publication import benchmark_figures, historical_figures
    benchmark_figures(out / "figures", data, effects, traces, times)
    historical_figures(out / "figures")
    from evidence import final_evidence
    final_evidence(out, effects, data)
