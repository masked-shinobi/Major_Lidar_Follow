"""Fixed publication style for Lesson 17. Raster previews and vector originals."""

import numpy as np
import pandas as pd

COLORS = ("#526577", "#A64522", "#8553A6", "#AC7700", "#007564")
SHORT = ("Classical V5", "Hybrid V3", "Hybrid V4", "Hybrid V5 Stop", "Hybrid V5 Full")


def render(folder, e, summary, p, scenes, smoke):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle

    out = folder / "plots"
    out.mkdir()
    table = summary.loc[list(SHORT)]
    paths = []

    def save(fig, name, title):
        fig.suptitle(
            ("SMOKE ONLY  /  " if smoke else "") + title, fontsize=14, fontweight="bold"
        )
        for ext in ("pdf", "png"):
            fig.savefig(out / (name + "." + ext), dpi=230, bbox_inches="tight")
        plt.close(fig)
        paths.append(out / (name + ".png"))

    def bars(ax, key, title, scale=1, precision=2):
        values = table[key].to_numpy(float) * scale
        ax.barh(range(5), values, color=COLORS, height=0.62)
        ax.set(yticks=range(5), yticklabels=SHORT, xlabel=title)
        ax.invert_yaxis()
        limit = max(1e-4, max(np.nan_to_num(values)) * 1.27)
        ax.set_xlim(0, limit if limit > 0.0001 else 1)
        for i, v in enumerate(values):
            ax.text(
                v if np.isfinite(v) else 0,
                i,
                "  " + (f"{v:.{precision}f}" if np.isfinite(v) else "undefined"),
                va="center",
                fontsize=9,
            )
        ax.grid(axis="x", alpha=0.2)

    with plt.rc_context(
        {
            "font.size": 9,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.axisbelow": True,
            "pdf.fonttype": 42,
            "font.family": "DejaVu Sans",
        }
    ):
        for name, title, panels in [
            (
                "tracking",
                "Following across all worlds",
                [
                    ("horizon_following_pct", "Full horizon (%)"),
                    ("executed_pct", "Executed ticks (%)"),
                    ("stable_following_pct", "Stable ticks / horizon (%)"),
                ],
            ),
            (
                "mae",
                "Tracking error and stability",
                [
                    ("mae", "Distance MAE (m)", 1, 3),
                    ("distance_sd_m", "Mean within-episode distance SD (m)", 1, 3),
                ],
            ),
            (
                "safety",
                "Physical outcomes",
                [
                    ("physical_collision_sum", "Episodes with contact", 1, 0),
                    ("boundary_violation_sum", "Boundary violations (episodes)", 1, 0),
                    ("safe_completion", "Safe completion (%)", 100),
                ],
            ),
            (
                "recovery",
                "First loss in exposed episodes",
                [
                    ("first_reacquired", "Confirmed (%)", 100),
                    ("first_stable", "Stable (%)", 100),
                    ("first_confirmation_s", "Observed confirmation (s)"),
                ],
            ),
            (
                "interventions",
                "Safety decisions",
                [
                    ("intervention_pct", "Intervention ticks (%)"),
                    ("unresolved_sum", "Unresolved decisions", 1, 0),
                    ("emergency_stops_sum", "Emergency stop modes", 1, 0),
                ],
            ),
            (
                "residual",
                "Mean absolute SAC proposal per tick",
                [
                    ("mean_abs_residual_v", "Linear (m/s)", 1, 4),
                    ("mean_abs_residual_w", "Angular (rad/s)", 1, 4),
                ],
            ),
        ]:
            fig, axes = plt.subplots(
                1, len(panels), figsize=(5 * len(panels), 3.5), layout="constrained"
            )
            for ax, spec in zip(axes, panels):
                bars(ax, *spec)
            save(fig, name, title)
        fig, ax = plt.subplots(figsize=(9, 3.7), layout="constrained")
        samples = [e[e.policy == label].min_clearance for label in SHORT]
        boxes = ax.boxplot(
            samples,
            vert=False,
            patch_artist=True,
            showfliers=False,
            medianprops=dict(color="black", lw=1.4),
        )
        rng = np.random.default_rng(17)
        for i, (box, values, col) in enumerate(zip(boxes["boxes"], samples, COLORS), 1):
            box.set(facecolor=col, alpha=0.35)
            ax.scatter(
                values,
                i + rng.uniform(-0.16, 0.16, len(values)),
                s=9,
                alpha=0.6,
                color=col,
            )
        ax.axvline(0, color="#922222", lw=1, ls="--")
        ax.set(
            yticks=np.arange(1, 6),
            yticklabels=SHORT,
            xlabel="Minimum swept follower clearance per episode (m)",
        )
        ax.invert_yaxis()
        save(fig, "clearance", "Physical clearance distribution")
        primary = p[p.primary].reset_index(drop=True)
        fig, axes = plt.subplots(4, 1, figsize=(9, 8), layout="constrained")
        for ax, metric, title, scale in zip(
            axes,
            [
                "horizon_following_pct",
                "first_stable",
                "physical_collision",
                "min_clearance",
            ],
            [
                "Following (percentage points)",
                "Stable recovery (percentage points)",
                "Contact rate (percentage points, lower is better)",
                "Minimum clearance (m)",
            ],
            [1, 100, 100, 1],
        ):
            sub = primary[primary.metric == metric]
            labels = []
            for i, r in enumerate(sub.itertuples()):
                labels.append(r.comparison + "   " + r.test + " minus " + r.reference)
                if r.n < 2:
                    ax.text(0.5, 0.5, "Insufficient pairs", transform=ax.transAxes)
                    continue
                ax.plot([scale * r.low, scale * r.high], [i, i], lw=3, color="#536477")
                ax.plot(scale * r.delta, i, "o", color="#007564", ms=7)
            ax.axvline(0, color="black", ls=":", lw=1)
            ax.set(
                yticks=range(len(sub)),
                yticklabels=labels,
                xlabel=title,
                ylim=(-0.55, len(sub) - 0.45),
            )
        save(
            fig,
            "intervals",
            "Primary paired differences and unadjusted 95% bootstrap intervals",
        )
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), layout="constrained")
        for ax, key, unit in zip(
            axes,
            ["min_clearance", "intervention_pct"],
            ["Mean minimum clearance (m)", "Intervention ticks (%)"],
        ):
            for i, label in enumerate(SHORT):
                ax.scatter(
                    table.loc[label, key],
                    table.loc[label, "horizon_following_pct"],
                    color=COLORS[i],
                    s=90,
                    marker=("o", "s", "D", "^", "P")[i],
                    label=label,
                )
            ax.set(xlabel=unit, ylabel="Horizon following (%)")
            ax.grid(alpha=0.2)
        axes[1].legend(loc="upper left", bbox_to_anchor=(1.01, 1))
        save(fig, "tradeoffs", "Tracking, clearance and intervention costs")
        # Read just the plotted fields, preserving the stored full trace for auditing.
        subset = [
            next(s for s in scenes if s["category"] == cat)
            for cat in e.category.unique()
        ]
        names = {s["scenario"] for s in subset}
        fields = ["scenario", "policy", "step", "x", "y", "tx", "ty", "visible"]
        t = pd.concat(
            [
                part[part.scenario.isin(names)]
                for part in pd.read_csv(
                    folder / "trajectories.csv", chunksize=5000, usecols=fields
                )
            ],
            ignore_index=True,
        )
        fig, axes = plt.subplots(2, 3, figsize=(12, 8))
        styles = ["-", "--", ":", "-.", "-"]
        for ax, s in zip(axes.flat, subset):
            part = t[t.scenario == s["scenario"]]
            for i, label in enumerate(SHORT):
                q = part[part.policy == label]
                ax.plot(q.x, q.y, color=COLORS[i], ls=styles[i], lw=1.8)
                ax.scatter(q.x.iloc[-1], q.y.iloc[-1], s=18, color=COLORS[i])
            q = part[part.policy == part.loc[part.step.idxmax(), "policy"]]
            ax.plot(q.tx, q.ty, "k--", lw=1.1)
            ax.scatter(q.x.iloc[0], q.y.iloc[0], marker="x", color="black")
            for o in s["objects"]:
                x, y = o["xy"]
                ax.add_patch(Circle((x, y), o["radius"], color="#89949d", alpha=0.45))
                if o["moving"]:
                    end = (
                        np.array(o["xy"]) + np.array(o["velocity"]) * q.step.max() * 0.1
                    )
                    ax.plot([x, end[0]], [y, end[1]], ":", color="gray")
            ax.set(
                aspect="equal",
                xlabel="x (m)",
                ylabel="y (m)",
                title=s["category"] + " / " + str(s["seed"]),
            )
            ax.margins(0.15)
        handles = [
            Line2D([], [], color=col, ls=ls, label=name)
            for col, ls, name in zip(COLORS, styles, SHORT)
        ]
        handles.append(Line2D([], [], color="k", ls="--", label="Target"))
        fig.legend(handles=handles, loc="lower center", ncol=6, frameon=False)
        fig.tight_layout(rect=(0, 0.05, 1, 0.93))
        save(fig, "trajectories", "First registered world per category")
    return paths
