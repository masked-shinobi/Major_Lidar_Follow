"""Generate vector and raster figures from archived or validated benchmark records."""
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch

from benchmark import CONFIGS
from store import PROJECT, write

COLORS = {"ir": "#255c85", "gazebo": "#9e572b", "classical": "#475569", "hybrid": "#255c85",
          "target": "#9e572b"}
ENGINES = {"ir": "IR-SIM", "gazebo": "Gazebo Harmonic"}
CATEGORIES = {"empty": "Empty", "single": "Single static", "multiple": "Multiple static",
              "dynamic": "Dynamic", "varied": "Varied motion", "occlusion": "Occlusion"}
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.titleweight": "bold", "pdf.fonttype": 42,
                     "svg.fonttype": "none", "savefig.facecolor": "white"})


def save(out, name, figure):
    out.mkdir(parents=True, exist_ok=True)
    for extension in ("png", "svg", "pdf"):
        figure.savefig(out / f"{name}.{extension}", dpi=300, bbox_inches="tight")
    plt.close(figure)


def architecture(out):
    fig, ax = plt.subplots(figsize=(10, 4.1), layout="constrained")
    ax.set(xlim=(0, 10), ylim=(0, 4.4))
    ax.axis("off")
    nodes = {
        "sensor": (1.15, 2.3, "Lidar, target detector\nand ego motion", "#edf2f7"),
        "class": (3.65, 3.4, "Obstacle-aware\nclassical command", "#edf2f7"),
        "actor": (6.1, 3.4, "Frozen SAC (50 features)\n±0.10 m/s, ±0.30 rad/s", "#e8f2fa"),
        "observer": (3.65, 1.25, "Original observer\nand search recovery", "#edf2f7"),
        "shield": (6.1, 1.25, "Safety Filter V4\ntracking and restart checks", "#f9eee6"),
        "drive": (8.8, 1.25, "Differential drive\n0–0.60 m/s, ±1.50 rad/s", "#edf2f7"),
    }
    for x, y, label, shade in nodes.values():
        ax.add_patch(FancyBboxPatch((x-1.03, y-.36), 2.06, .72, boxstyle="round,pad=.035",
                                    linewidth=.8, edgecolor="#64748b", facecolor=shade))
        ax.text(x, y, label, ha="center", va="center")
    links = [((2.2, 2.55), (2.65, 3.15)), ((2.2, 2.05), (2.65, 1.5)),
             ((4.72, 3.4), (5.03, 3.4)), ((6.1, 3.0), (6.1, 1.65)),
             ((4.72, 1.25), (5.03, 1.25)), ((7.18, 1.25), (7.71, 1.25))]
    for start, finish in links:
        ax.annotate("", xy=finish, xytext=start, arrowprops={"arrowstyle": "->", "color": "#475569"})
    ax.text(6.26, 2.35, "Classical + residual\nwhen confirmed", va="center", fontsize=8)
    ax.text(5, .27, "15 s scheduled horizon at 10 Hz  •  Following band 0.80–1.20 m", ha="center")
    ax.set_title("Original Hybrid V4 controller", loc="left", fontsize=14)
    save(out, "architecture", fig)


def historical_figures(out):
    architecture(out)
    base = PROJECT / "models/lesson18/production_79a4f98456"
    fig, ax = plt.subplots(figsize=(6.5, 3.4), layout="constrained")
    palette = ["#255c85", "#9e572b", "#38745e"]
    for seed, color in zip((51000101, 51000102, 51000103), palette):
        frames = [pd.read_csv(path) for path in sorted((base / str(seed)).glob("step_*/episodes.csv"))]
        curve = pd.concat(frames).drop_duplicates("step").sort_values("step")
        ax.plot(curve["step"], curve["reward"].rolling(20, min_periods=1).mean(), color=color, label=str(seed))
    ax.set(title="Lesson 18 residual-SAC training", xlabel="Environment steps", ylabel="Episode return (20-episode mean)")
    ax.legend(title="Training seed", frameon=False)
    save(out, "historical_learning_curves", fig)

    standalone = {
        "Experiment B": "sac_v4_ablation_20261219_150558_06664e77/B/mixed.monitor.csv",
        "Experiment C": "sac_v4_combined_20261219_190555_e3ad56ec/C/mixed.monitor.csv",
    }
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.2), layout="constrained")
    for ax, (experiment, path), color in zip(axes, standalone.items(), palette):
        curve = pd.read_csv(PROJECT / "logs" / path, comment="#")
        ax.plot(curve["l"].cumsum(), curve["r"].rolling(20, min_periods=1).mean(), color=color)
        ax.set(title=experiment, xlabel="Environment steps", ylabel="Episode return (20-episode mean)")
    save(out, "historical_standalone_learning_curves", fig)


def paired_trajectories(out, episodes, traces):
    fig, axes = plt.subplots(2, 2, figsize=(9, 7), layout="constrained")
    choices = {}
    for i, (engine, name) in enumerate(ENGINES.items()):
        subset = episodes[episodes["simulator"] == engine]
        primary = subset[subset["configuration"] == "H4-101"]
        safe = primary[primary["safe"] == 1].copy()
        safe["deviation"] = (safe["horizon_pct"] - safe["horizon_pct"].median()).abs()
        failures = subset[subset["safe"] == 0].copy()
        failures["priority"] = (failures["configuration"] != "H4-101").astype(int)
        shortfall = primary.sort_values(["horizon_pct", "case"]).head(1)
        selection = [("Median safe H4-101", safe.sort_values(["deviation", "case"]).head(1)),
                     ("First terminal failure", failures.sort_values(["priority", "steps", "configuration", "case"]).head(1))]
        if failures.empty:
            selection[1] = ("Lowest tracking · no terminal failures", shortfall)
        for ax, (caption, chosen) in zip(axes[i], selection):
            ax.set(title=f"{name} · {caption}", xlabel="World x (m)", ylabel="World y (m)", aspect="equal")
            if chosen.empty:
                ax.text(.5, .5, "No safe H4-101 completions", transform=ax.transAxes, ha="center")
                continue
            row = chosen.iloc[0]
            key = engine, row["case"], row["configuration"]
            initial, samples = traces[key]
            choices[engine + ":" + caption] = dict(case=row["case"], configuration=row["configuration"],
                                                     reason=row["reason"], steps=int(row["steps"]),
                                                     artifact=row["artifact"])
            states = [initial, *samples]
            for owner, color, label in (("f", COLORS["hybrid"], "Follower"), ("t", COLORS["target"], "Target")):
                xy = np.array([state[owner][:2] for state in states])
                ax.plot(*xy.T, c=color, label=label)
                ax.scatter(*xy[[0, -1]].T, c=color, s=16, zorder=3)
            for j, disk in enumerate(initial["objects"]):
                centers = np.array([state["objects"][j]["xy"] for state in states])
                ax.plot(*centers.T, color="#64748b", linestyle="--", lw=.7)
                for x, y in centers[[0, -1]]:
                    ax.add_patch(Circle((x, y), disk["radius"], alpha=.24, fc="#64748b", ec="#334155"))
            ax.set(xlim=(0, 10), ylim=(0, 10))
            ax.legend(loc="lower left", frameon=False, fontsize=7)
            ax.text(.02, .98, f"{row['configuration']} · {row['case']}\n{row['reason']} · {row['steps']} ticks",
                    transform=ax.transAxes, va="top", fontsize=7)
    save(out, "representative_trajectories", fig)
    write(out / "trajectory_selection.json", choices)


def grouped_bars(out, name, data, field, ylabel, labels=tuple(CONFIGS)):
    fig, ax = plt.subplots(figsize=(7.1, 3.45), layout="constrained")
    data = data.groupby(["simulator", "configuration"])[field].mean()
    x = np.arange(len(labels))
    for i, (engine, title) in enumerate(ENGINES.items()):
        values = [data.get((engine, label), np.nan) for label in labels]
        ax.bar(x + (i-.5)*.36, values, .33, label=title, color=COLORS[engine])
    ax.set(xticks=x, xticklabels=labels, ylabel=ylabel)
    ax.legend(frameon=False)
    ax.grid(axis="y", alpha=.18)
    save(out, name, fig)


def benchmark_figures(out, data, effects, traces, times):
    grouped_bars(out, "multiseed_tracking", data, "horizon_pct", "Horizon following (%)",
                 ("C4", "H4-101", "H4-102", "H4-103"))
    grouped_bars(out, "classical_hybrid_tracking", data, "horizon_pct", "Horizon following (%)")
    grouped_bars(out, "simulator_distance_error", data, "mae_m", "Distance MAE (m)")
    fig, axes = plt.subplots(1, 2, figsize=(9.1, 4.2), layout="constrained", sharex=True, sharey=True)
    for ax, (engine, title) in zip(axes, ENGINES.items()):
        subset = data[data["simulator"] == engine]
        for label, style in [("C4", "--"), ("H4-101", "-"), ("SS-101", ":")]:
            curve = subset[subset["configuration"] == label].groupby("category")["horizon_pct"].mean()
            ax.plot(range(len(CATEGORIES)), curve.reindex(CATEGORIES), style, marker="o", label=label)
        ax.set(title=title, xticks=range(len(CATEGORIES)), xticklabels=CATEGORIES.values(), ylim=(0, 103))
        ax.tick_params(axis="x", labelrotation=40)
        ax.legend(frameon=False)
    axes[0].set_ylabel("Horizon following (%)")
    save(out, "category_tracking", fig)

    fig, axes = plt.subplots(1, 2, figsize=(8.8, 3.5), layout="constrained", sharey=True)
    for ax, (engine, title) in zip(axes, ENGINES.items()):
        for label, color in [("C4", COLORS["classical"]), ("H4-101", COLORS["hybrid"]), ("SS-101", "#38745e")]:
            series = np.sort([r["distance_m"] - 1 for (sim, _, arm), (_, rows) in traces.items()
                              if sim == engine and arm == label for r in rows])
            if len(series):
                ax.step(series, np.arange(1, len(series)+1) / len(series), where="post", label=label, color=color)
        ax.axvspan(-.2, .2, color="#94a3b8", alpha=.16)
        ax.set(title=title, xlabel="Signed distance error (m)")
        ax.legend(frameon=False)
    axes[0].set_ylabel("Executed-tick empirical CDF")
    save(out, "distance_error_distribution", fig)

    fig, axes = plt.subplots(1, 2, figsize=(9, 3.8), layout="constrained", sharex=True)
    for ax, (engine, title) in zip(axes, ENGINES.items()):
        for label, rows in data[data["simulator"] == engine].groupby("configuration"):
            x, y = rows["horizon_pct"].mean(), rows["min_clearance_m"].mean()
            ax.scatter(x, y, c=COLORS[engine])
            ax.annotate(label, (x, y), xytext=(4, 2), textcoords="offset points", fontsize=7)
        ax.axhline(0, color="#64748b", lw=.8)
        ax.set(title=title, xlabel="Mean horizon following (%)", ylabel="Mean episode-minimum clearance (m)")
    save(out, "safety_tracking_tradeoff", fig)

    recovery = data.groupby(["simulator", "configuration"])[["loss_events", "reacquired_events", "stable_events"]].sum()
    staged = [("reacquired_events", "Confirmed reacquisition (%)", "reacquisition"),
              ("stable_events", "Stable following per loss (%)", "stable_recovery")]
    for name, label, file in staged:
        rates = (100 * recovery[name] / recovery["loss_events"].replace(0, np.nan)).rename("rate").reset_index()
        grouped_bars(out, file, rates, "rate", label)

    fig, axes = plt.subplots(1, 2, figsize=(8.8, 3.4), layout="constrained", sharey=True)
    for ax, (engine, title) in zip(axes, ENGINES.items()):
        for label, color in [("C4", COLORS["classical"]), ("H4-101", COLORS["hybrid"]), ("SS-101", "#38745e")]:
            sample = np.sort(times.loc[(times["simulator"] == engine) &
                                       (times["configuration"] == label), "controller_ms"].dropna().to_numpy())
            if len(sample):
                ax.step(sample, np.arange(1, len(sample)+1) / len(sample), where="post", label=label, color=color)
        ax.axvline(100, color="#64748b", ls="--", lw=.8)
        ax.set(title=title, xscale="log", xlabel="Controller latency (ms)")
        ax.legend(frameon=False)
    axes[0].set_ylabel("Executed-tick empirical CDF")
    save(out, "controller_latency", fig)

    fig, ax = plt.subplots(figsize=(7.7, 3.5), layout="constrained")
    selected = effects.query("endpoint == 'horizon_pct' and category == 'all'").loc[
        lambda d: d["contrast"].isin(["H4 mean − C4", "H5-101 − C5",
                                      "SS-101 − H4-101", "H4 advantage difference"])]
    selected = selected.dropna(subset=["estimate", "ci95_low", "ci95_high"]).reset_index(drop=True)
    ax.hlines(selected.index, selected["ci95_low"], selected["ci95_high"], color="#255c85")
    ax.scatter(selected["estimate"], selected.index, color="#255c85")
    ax.set(yticks=selected.index, yticklabels=[f"{row.contrast} · {ENGINES.get(row.simulator, row.simulator)}"
                                             for row in selected.itertuples()], xlabel="Paired horizon-following effect (pp)")
    ax.axvline(0, ls="--", c="#64748b", lw=.8)
    ax.axvline(2, ls=":", c="#9e572b", lw=.85)
    ax.invert_yaxis()
    save(out, "paired_effects", fig)
    paired_trajectories(out, data, traces)
