"""Offline analysis. One independent resampling unit per paired scenario."""

import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def summarize(e, rows):
    reason = e["reason"]
    result = {
        k: e[k]
        for k in ("scenario", "mode", "sim", "reason", "steps", "skipped", "elapsed")
    }
    result.update(
        safe=int(e["steps"] == 150 and reason == "horizon"),
        following_pct=sum(r["following"] for r in rows) * 100 / 150,
        failed=int(reason == "error"),
    )
    if not rows:
        return result
    x = pd.DataFrame(rows)
    pos = np.array([e["initial"]["f"], *x.f])
    delta = np.diff(pos, axis=0)
    yaw = pos[:-1, 2]
    forward = delta[:, 0] * np.cos(yaw) + delta[:, 1] * np.sin(yaw)
    lateral = delta[:, 1] * np.cos(yaw) - delta[:, 0] * np.sin(yaw)
    ev = e["events"]

    def conditional(key):
        vals = [r[key] for r in ev if r[key] != None]
        return np.mean(vals) if vals else np.nan

    result.update(
        mae_m=x.error.mean(),
        collision=int((x.f_contact | x.t_contact).any()),
        follower_contact=int(x.f_contact.any()),
        target_contact=int(x.t_contact.any()),
        clearance_m=x.clearance.min(),
        boundary=int(x.boundary.any()),
        losses=len(ev),
        unconfirmed=sum(r["censored"] for r in ev),
        unstable=sum(r["stable_censored"] for r in ev),
        reacquire_s=conditional("reacquire_s"),
        stable_s=conditional("stable_s"),
        interventions=x.intervention.sum(),
        unresolved=x.unresolved.sum(),
        delta_v=x.v.diff().abs().mean(),
        delta_w=x.w.diff().abs().mean(),
        inference_ms=pd.to_numeric(x.inference_ms).mean(),
        controller_ms=x.controller_ms.mean(),
        rtf=len(rows) * 0.1 / e["active_s"],
        cpu_pct=x.cpu_s.iloc[-1] * 100 / e["active_s"],
        peak_rss_MiB=x.rss.max(),
        forward_error_m=np.abs(forward - 0.1 * x.v).mean(),
        lateral_m=np.abs(lateral).mean(),
        yaw_error_rad=np.abs(
            np.unwrap(pos[:, 2])[1:] - np.unwrap(pos[:, 2])[:-1] - 0.1 * x.w
        ).mean(),
    )
    if "echo_wall_s" in x:
        result["echo_ms"] = x.echo_wall_s.mean() * 1000
        # Every scenario uses zero initial yaw. DiffDrive starts at local (0,0).
        drift = [
            np.linalg.norm(
                np.subtract(r["f"][:2], e["initial"]["f"][:2]) - r["wheel"][:2]
            )
            for r in rows
            if "wheel" in r and abs(r["wheel_stamp"] - r["scan_time"]) < 1e-6
        ]
        result["wheel_samples"] = len(drift)
        result["wheel_mae_m"] = np.mean(drift) if drift else np.nan
    if "delay" in x:
        result.update(
            max_delay_s=x.delay.max(),
            delayed=(x.delay > 1e-6).sum(),
            max_skew_s=x["skew"].max(),
            max_dt_error_s=x.dt_error.abs().max(),
            missing_odom=sum(
                max(0, 5 - n) for counts in x.odom_counts for n in counts.values()
            ),
            missing_scan=sum(max(0, 1 - n) for n in x.scan_count),
        )
    return result


def contrasts(df):
    rng = np.random.default_rng(19005)
    metrics = df.select_dtypes("number").columns
    groups = {
        (s, m): g.set_index("scenario")[metrics]
        for (s, m), g in df.groupby(["sim", "mode"])
    }
    samples = {}
    for m in df["mode"].unique():
        if all((s, m) in groups for s in ["Gazebo", "IR"]):
            samples["Gazebo minus IR " + m] = groups["Gazebo", m] - groups["IR", m]
    for a, b in [
        ("hybrid_v4", "classical_v4"),
        ("hybrid_v5", "classical_v5"),
        ("classical_v5", "classical_v4"),
        ("hybrid_v5", "hybrid_v4"),
    ]:
        label = a + " minus " + b
        for s in ["Gazebo", "IR"]:
            if (s, a) in groups and (s, b) in groups:
                samples[s + " " + label] = groups[s, a] - groups[s, b]
        if "Gazebo " + label in samples and "IR " + label in samples:
            samples["interaction " + label] = (
                samples["Gazebo " + label] - samples["IR " + label]
            )
    for label, delta in samples.items():
        for metric in metrics:
            values = delta[metric].dropna().to_numpy(float)
            n = len(values)
            ci = [np.nan, np.nan]
            verdict = "insufficient pairs"
            if n >= 2:
                means = rng.choice(values, (5000, n)).mean(axis=1)
                ci = np.quantile(means, [0.025, 0.975])
                verdict = (
                    "higher" if ci[0] > 0 else "lower" if ci[1] < 0 else "inconclusive"
                )
            yield dict(
                comparison=label,
                metric=metric,
                n=n,
                delta=values.mean() if n else np.nan,
                lower=ci[0],
                upper=ci[1],
                finding=verdict,
            )


def report(out):
    plan = json.loads((out / "plan.json").read_text())
    results, failures, paths = [], [], {}
    for file in sorted(out.glob("*_*/episode.json")):
        if file.parent.name.startswith("interrupted-"):
            continue
        e = json.loads(file.read_text())
        log = file.with_name("trace.jsonl")
        rows = (
            [json.loads(l) for l in log.read_text().splitlines()]
            if log.exists()
            else []
        )
        r = summarize(e, rows)
        results.append(r)
        if (
            not r["safe"]
            or r.get("unconfirmed")
            or r.get("unstable")
            or r.get("unresolved")
        ):
            failures.append(dict(file=str(file.relative_to(out)), **e))
        paths.setdefault(e["scenario"], {})[e["mode"], e["sim"]] = rows
    (out / "failures.json").write_text(json.dumps(failures, indent=2))
    df = pd.DataFrame(results)
    df.to_csv(out / "episodes.csv", index=False)
    summary = df.groupby(["sim", "mode"]).mean(numeric_only=True)
    summary.to_csv(out / "means.csv")
    df.groupby(
        [df.scenario.str.split("-").str[0].rename("category"), "sim", "mode"]
    ).mean(numeric_only=True).to_csv(out / "categories.csv")
    stats = pd.DataFrame(contrasts(df))
    stats.to_csv(out / "paired.csv", index=False)
    keys = [
        c
        for c in [
            "following_pct",
            "mae_m",
            "safe",
            "collision",
            "clearance_m",
            "interventions",
        ]
        if c in summary
    ]
    fig, axes = plt.subplots(3, 2, figsize=(11, 10))
    for ax, key in zip(axes.flat, keys):
        summary[key].unstack("sim").plot.bar(
            ax=ax, rot=15, color=["#28677d", "#dc8631"], title=key
        )
        ax.set_xlabel("")
    for ax in list(axes.flat)[len(keys) :]:
        ax.set_visible(False)
    plt.tight_layout()
    plt.savefig(out / "performance.png")
    plt.close()
    diag = []
    for name, pairs in paths.items():
        fig, ax = plt.subplots(figsize=(8, 6))
        for (mode, backend), rows in pairs.items():
            if not rows:
                continue
            for key in ["t", "f"]:
                xy = np.array([r[key][:2] for r in rows])
                ax.plot(
                    *xy.T,
                    "--" if backend == "Gazebo" else "-",
                    alpha=0.65,
                    label=f"{mode} {backend}" if key == "f" else None,
                    color="black" if key == "t" else None,
                )
            if backend == "Gazebo" and (mode, "IR") in pairs:
                for a, b in zip(rows, pairs[mode, "IR"]):
                    err = np.abs(np.subtract(a["frame"], b["frame"]))
                    diag.append(
                        dict(
                            scenario=name,
                            mode=mode,
                            step=a["step"],
                            lidar_mae_m=6 * err[:36].mean(),
                            relative_diff=err[36:40].mean(),
                            wall_diff=err[42:].mean(),
                            visible_mismatch=a["visible"] != b["visible"],
                            target_m=np.linalg.norm(
                                np.subtract(a["t"][:2], b["t"][:2])
                            ),
                            follower_m=np.linalg.norm(
                                np.subtract(a["f"][:2], b["f"][:2])
                            ),
                            dv=abs(a["v"] - b["v"]),
                            dw=abs(a["w"] - b["w"]),
                        )
                    )
        first = next((r for r in pairs.values() if r), [])
        if first:
            for j, o in enumerate(first[0]["objects"]):
                ax.add_patch(plt.Circle(o["xy"], o["radius"], color="grey", alpha=0.35))
                ax.plot(
                    *np.array([r["objects"][j]["xy"] for r in first]).T, color="grey"
                )
            ax.legend(fontsize=7)
        ax.set(
            xlabel="x (m)",
            ylabel="y (m)",
            title=name + "   |   target in black",
            aspect="equal",
        )
        fig.savefig(out / (name + ".png"))
        plt.close(fig)
    pd.DataFrame(diag).to_csv(out / "diagnostics.csv", index=False)
    interrupted = sorted(d.name for d in out.glob("interrupted-*"))
    lines = [
        "# Simulator transfer " + plan["action"],
        f"{len(df)} of {plan['episodes']} records. "
        f"{df.safe.sum()} safe completions. {df.failed.sum()} execution errors. "
        f"{len(failures)} episodes flagged in failures.json.",
        f"Interrupted attempts preserved separately ({len(interrupted)}) "
        + ", ".join(interrupted),
        "![Performance](performance.png)",
        "## Episode means",
        "```",
        summary.T.round(5).to_string(),
        "```",
        "## Paired differences",
        "Intervals use 5,000 paired scenario resamples at 95% when at least two pairs exist. Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.",
        "```",
        stats.round(6).to_string(index=False),
        "```",
        "## Trajectories",
    ]
    lines.extend(f"![{name}]({name}.png)" for name in paths)
    (out / "REPORT.md").write_text("\n\n".join(lines))


if __name__ == "__main__":
    import sys

    report(Path(sys.argv[1]))
