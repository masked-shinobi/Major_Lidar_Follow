from pathlib import Path
import time
import numpy as np
from backends import IR, Gazebo, scenarios, measure, sim
from controller import Policy
from src.environments.moving_target_following_env_v2 import TARGET_LOSS_DISTANCE
import argparse, json, traceback, psutil
import pandas as pd
from src.environments.target_occlusion_eval import events

MODES = ["classical_v4", "classical_v5", "hybrid_v4", "hybrid_v5"]
SEED = 51000101


def dump(x):
    return json.dumps(
        x,
        allow_nan=False,
        default=lambda a: a.tolist() if isinstance(a, np.ndarray) else a.item(),
    )


def resources():
    parent = psutil.Process()
    cpu = rss = 0
    for p in [parent, *parent.children(recursive=True)]:
        try:
            t = p.cpu_times()
            cpu += t.user + t.system
            rss += p.memory_info().rss
        except psutil.NoSuchProcess:
            pass
    return cpu, rss / 2**20


def episode(folder, s, mode, backend):
    start = time.monotonic()
    env = backend(folder, s)
    rows = []
    result = dict(scenario=s["id"], mode=mode, sim=backend.__name__, reason="horizon")
    previous = None
    try:
        policy = Policy(mode, SEED)
        result["model"] = getattr(policy, "digest", None)
        f, t, x, a = env.start()
        result["initial"] = dict(f=f, t=t, diagnostics=a)
        baseline, _ = resources()
        begin = time.monotonic()
        with (folder / "trace.jsonl").open("w") as trace:
            for k, cmd in enumerate(s["commands"]):
                blackout = any(l <= k < r for l, r in s["windows"])
                if backend is IR:
                    info = dict(follower_state=f, target_state=t)
                    for j, o in enumerate(env.objects):
                        info[f"obs{j}_x"], info[f"obs{j}_y"] = o["xy"]
                    frame, visible = sim.target_occlusion.detect(
                        x, info, env.objects, blackout, True
                    )
                else:
                    frame, visible = measure(x, f, t, previous, env.objects, blackout)
                before = time.perf_counter()
                v, w, data = policy.step(frame, bool(visible))
                ms = (time.perf_counter() - before) * 1000
                previous = f, t
                centers = np.array([t[:2], *[o["xy"] for o in env.objects]]) - f[:2]
                last = a
                f, t, x, a = env.advance(policy, v, w, cmd)
                if backend is Gazebo:
                    a["dt_error"] = a["scan_time"] - last["scan_time"] - 0.1
                    if abs(a["dt_error"]) > 0.011:
                        raise RuntimeError(f"scan discontinuity {a}")
                after = np.array([t[:2], *[o["xy"] for o in env.objects]]) - f[:2]
                gap = min(
                    sim.swept(np.array([u, z]))[-1] - 0.2 - r
                    for u, z, r in zip(
                        centers, after, [0.25, *[o["radius"] for o in env.objects]]
                    )
                )
                wall = min(*f[:2], *(10 - f[:2])) - 0.2
                boundary = wall < 0 or min(*t[:2], *(10 - t[:2])) < 0.25
                distance = np.linalg.norm(t[:2] - f[:2])
                error = abs(distance - 1)
                cpu, rss = resources()
                row = dict(
                    step=k + 1,
                    time=(k + 1) / 10,
                    f=f,
                    t=t,
                    objects=env.objects,
                    frame=frame,
                    confirmed=not policy.control.observer.recovering,
                    command=cmd,
                    following=error <= 0.2,
                    error=error,
                    clearance=min(wall, gap),
                    boundary=boundary,
                    controller_ms=ms,
                    cpu_s=cpu - baseline,
                    rss=rss,
                    **data,
                    **a,
                )
                encoded = dump(row)
                print(encoded, file=trace, flush=True)
                rows.append(json.loads(encoded))
                if (
                    a["f_contact"]
                    or a["t_contact"]
                    or boundary
                    or distance > TARGET_LOSS_DISTANCE
                    or a.get("terminated")
                ):
                    result["reason"] = (
                        "contact"
                        if a["f_contact"] or a["t_contact"]
                        else "boundary"
                        if boundary
                        else "target_lost"
                    )
                    break
    except Exception:
        result.update(
            reason="error",
            exception=traceback.format_exc(),
            failed_interval=len(rows) + 1,
        )
        if backend is Gazebo:
            result.update(
                last_clock=env.clock,
                pending_scan_count=len(env.scans),
                pending_odom_counts={n: len(ms) for n, ms in env.odom.items()},
                echoed=list(getattr(env, "echo", {})),
                pending_contacts=env.contacts,
            )
        print(result["exception"])
    finally:
        if rows:
            result["active_s"] = time.monotonic() - begin
        env.close()
    result.update(
        steps=len(rows), elapsed=time.monotonic() - start, skipped=150 - len(rows)
    )
    result["events"] = events(pd.DataFrame(rows), result["reason"]) if rows else []
    tmp = folder / "tmp.json"
    tmp.write_text(dump(result))
    tmp.rename(folder / "episode.json")
    print(folder.name, result["steps"], result["reason"], round(result["elapsed"], 2))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["smoke", "full"])
    parser.add_argument("--resume", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    out = (
        args.resume.resolve()
        if args.resume
        else root / "runs" / f"{args.action}-{time.time_ns()}"
    )
    print(out)
    all_s = list(scenarios())
    plan = [
        (s, m, b)
        for s in all_s
        for m in MODES
        for b in [IR, Gazebo]
        if args.action == "full" or (s["id"] == "occlusion-0" and m == "hybrid_v5")
    ]
    manifest = dump(
        dict(
            action=args.action,
            scenarios=all_s,
            modes=MODES,
            seed=SEED,
            checkpoint=sim.checkpoint(SEED)[1],
            episodes=len(plan),
        )
    )
    if args.resume:
        if (out / "plan.json").read_text() != manifest:
            raise ValueError("plan changed")
    else:
        out.mkdir(parents=True)
        (out / "plan.json").write_text(manifest)
    for s, m, b in plan:
        folder = out / f"{s['id']}_{m}_{b.__name__}"
        if (folder / "episode.json").exists():
            continue
        if folder.exists():
            folder.rename(out / f"interrupted-{folder.name}-{time.time_ns()}")
        folder.mkdir()
        episode(folder, s, m, b)
    from report import report

    report(out)
    if any(
        json.loads(f.read_text())["reason"] == "error"
        for f in out.glob("*_*/episode.json")
    ):
        raise SystemExit("Execution failures recorded in failures.json")


if __name__ == "__main__":
    main()
