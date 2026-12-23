"""Illustrate the first archived 19F Gazebo H4 contact and its matched IR run."""
import csv
import numpy as np
from metrics import trace
from publication import COLORS, Circle, plt, save
from store import PROJECT, ROOT, digest, write


def historical_contact():
    folder = PROJECT / "lesson19f/runs/full"
    with (folder / "episodes.csv").open() as stream:
        archive = [r for r in csv.DictReader(stream) if r["mode"] == "hybrid_v4"]
    failed = min((r for r in archive if r["sim"] == "Gazebo" and r["reason"] == "contact"),
                 key=lambda r: (int(r["steps"]), r["scenario"]))
    case = failed["scenario"]
    tick = int(failed["steps"])
    out = ROOT / "publication"
    sources = {}
    fig, grid = plt.subplots(2, 2, figsize=(8, 5.7), height_ratios=[1.65, 1], layout="constrained")
    fig.suptitle(f"Lesson 19F   /   Hybrid V4   /   {case}", weight="bold")
    for col, (engine, label) in enumerate([("IR", "IR-SIM"), ("Gazebo", "Gazebo Harmonic")]):
        row, = [r for r in archive if r["scenario"] == case and r["sim"] == engine]
        path = folder / f"{case}_hybrid_v4_{engine}"
        sources[str(path.relative_to(PROJECT))] = digest(path / "trace.jsonl")
        rows = trace(path)
        if len(rows) != int(row["steps"]) or rows[tick-1]["step"] != tick:
            raise ValueError(f"Incomplete historical evidence {path}")
        ax, lower = grid[:, col]
        for key, radius, color, name in [("f", .20, COLORS["hybrid"], "Follower"),
                                         ("t", .25, COLORS["target"], "Target")]:
            xy = np.asarray([s[key][:2] for s in rows])
            ax.plot(*xy.T, color=color, label=name)
            ax.add_patch(Circle(xy[tick-1], radius, color=color, alpha=.6))
        for i, obj in enumerate(rows[tick-1]["objects"]):
            xy = np.asarray([s["objects"][i]["xy"] for s in rows])
            ax.plot(*xy.T, color="#64748b", linestyle="--", label="Disk" if not i else None)
            ax.add_patch(Circle(obj["xy"], obj["radius"], color="#64748b", alpha=.55))
        ax.set(xlim=(1.5, 9.5), ylim=(2, 8.5), aspect="equal", xlabel="World x (m)", ylabel="World y (m)",
               title=f"{label} · {row['reason']} at tick {len(rows)}")
        ax.legend(loc="upper left", frameon=False, fontsize=8, ncol=3)
        gaps = [min(v for k, v in s["geometric_gaps"].items() if k.startswith("follower/object"))
                for s in rows]
        lower.plot([s["step"] for s in rows], gaps, color=COLORS["hybrid"])
        lower.axhline(0, color="#475569", lw=.65)
        lower.axvline(tick, color="#64748b", ls=":", lw=1)
        lower.scatter(tick, gaps[tick-1], color=COLORS["target"], zorder=3)
        lower.set(xlim=(0, 150), ylim=(-.2, 4), xlabel="Control tick", ylabel="Follower–disk gap (m)")
        lower.text(.96, .85, f"Tick {tick}   {1000*gaps[tick-1]:+.2f} mm",
                   transform=lower.transAxes, ha="right", va="top")
    fig.supxlabel(f"Filled footprints show tick {tick}. Paths end at the final recorded tick.", fontsize=9)
    save(out, "historical_contact", fig)
    write(out / "historical_contact.json", dict(suite="Lesson 19F", scenario=case, tick=tick,
          selection="Earliest Hybrid V4 Gazebo contact by tick and scenario ID, paired with IR-SIM",
          traces_sha256=sources))


if __name__ == "__main__":
    historical_contact()
