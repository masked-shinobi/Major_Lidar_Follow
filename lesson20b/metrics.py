"""Episode endpoints and contact ownership using independent evidence channels."""
import json
from math import atan2, cos, sin

import numpy as np

from store import load

N = 150
DT = .1
NEAR = .01


def trace(folder):
    with (folder / "trace.jsonl").open() as stream:
        return [json.loads(line) for line in stream]


def pair_name(left, right):
    owners = sorted((left.split("::", 1)[0], right.split("::", 1)[0]))
    if owners == ["follower", "target"]:
        return "follower_target"
    for owner in ("follower", "target"):
        if owner in owners and any(name.startswith("disk") for name in owners):
            return owner + "_obstacle"
        if owner in owners and any(name.startswith("floor") and name != "floor0" for name in owners):
            return owner + "_boundary"
    return "unattributed"


def safety(samples):
    native, messages, geometric, raw = set(), set(), set(), []
    for sample in samples:
        data = sample.get("sensors", sample)
        for owner, stamp, pairs in data.get("contacts", []):
            for a, b in pairs:
                messages.add((stamp, *sorted((a, b))))
                native.add(pair_name(a, b))
                raw.append(dict(sensor=owner, timestamp_s=stamp, collision1=a, collision2=b))
        if (data.get("f_contact") or data.get("t_contact")) and not data.get("contacts"):
            messages.add((sample.get("step", 0), "native_flag"))
            if data.get("f_contact"):
                native.add("follower_flag_only")
            if data.get("t_contact"):
                native.add("target_flag_only")
        geometric.update((sample.get("step", 0), key) for key, value in sample["gaps"].items() if value <= 0)
    geom_pairs = {key.replace("/object", "/obstacle").rstrip("0123456789").replace("/", "_")
                  for _, key in geometric}
    outcome = dict(native_contact=int(bool(messages)), native_contact_events=len(messages),
                   geometric_contact=int(bool(geometric)), geometric_contact_events=len(geometric),
                   boundary=int(any(k.endswith("_boundary") for k in native | geom_pairs)),
                   native_follower_flag_only=int("follower_flag_only" in native),
                   native_target_flag_only=int("target_flag_only" in native),
                   native_unattributed=int("unattributed" in native))
    for key in ("follower_target", "follower_obstacle", "target_obstacle", "follower_boundary", "target_boundary"):
        outcome["native_" + key] = int(key in native)
        outcome["geometric_" + key] = int(key in geom_pairs)
        outcome[key] = int(key in native | geom_pairs)
    return outcome, raw, sorted(geometric)


def distribution(out, label, values):
    numbers = np.asarray(values, dtype=float)
    out[label + "_mean"] = float(numbers.mean()) if len(numbers) else None
    for q in (50, 95, 99, 100):
        out[f"{label}_p{q}"] = float(np.percentile(numbers, q)) if len(numbers) else None


def motion(a, b, owner):
    """Signed forward displacement in prior body axes and wrapped yaw rate."""
    pose = {"follower": "f", "target": "t"}[owner]
    x, y, yaw = a[pose]
    dx, dy, end_yaw = b[pose]
    delta = end_yaw - yaw
    return ((dx - x) * cos(yaw) + (dy - y) * sin(yaw)) / DT, atan2(sin(delta), cos(delta)) / DT


def episode_metrics(folder, result, rows):
    initial = load(folder / "initial.json")
    recording = [initial, *rows]
    safety_metrics, native, geometric = safety(recording)
    n = len(rows)
    if n != result["steps"] or [r["step"] for r in rows] != list(range(1, n + 1)):
        raise ValueError(f"Missing or unordered steps: {folder}")
    if result["reason"] == "horizon" and n != N:
        raise ValueError(f"Incomplete horizon: {folder}")
    out = dict(result["identity"], **safety_metrics, reason=result["reason"], steps=n)
    out["safe"] = int(result["reason"] == "horizon" and n == N and
                      not any(out[k] for k in ("native_contact", "geometric_contact", "boundary")))
    out["unsafe_geometry_or_contact"] = int(any(out[k] for k in ("native_contact", "geometric_contact", "boundary")))
    out["horizon_pct"] = 100 * sum(r["following"] for r in rows) / N
    out["executed_pct"] = 100 * sum(r["following"] for r in rows) / n if n else None
    signed = np.array([r["distance_m"] - 1 for r in rows])
    out["mae_m"] = float(np.mean(np.abs(signed))) if n else None
    out["rmse_m"] = float(np.sqrt(np.mean(signed ** 2))) if n else None
    distribution(out, "distance_m", [r["distance_m"] for r in rows])
    out["min_clearance_m"] = min(min(r["gaps"].values()) for r in recording)
    out["min_follower_clearance_m"] = min(gap for r in recording for key, gap in r["gaps"].items()
                                         if key.startswith("follower/"))
    out["near_contact_ticks"] = sum(any(0 < gap < NEAR for gap in r["gaps"].values()) for r in rows)
    out["near_contact_pct"] = 100 * out["near_contact_ticks"] / n if n else None
    out["visible_ticks"] = sum(r["visible"] for r in rows)
    out["visible_pct"] = 100 * out["visible_ticks"] / n if n else None
    for name in ("intervention", "unresolved", "recovery"):
        out[name + "_ticks"] = sum(bool(r[name]) for r in rows)
        out[name + "_pct"] = 100 * out[name + "_ticks"] / n if n else None
    out["emergency_stops"] = sum(r["mode"] in {"emergency_stops", "emergency_stop", "emergency"} for r in rows)
    out["controller_deadlines_missed"] = sum(r["controller_ms"] > 100. for r in rows)
    out["loop_deadlines_missed"] = sum(r["wall_tick_ms"] > 100. for r in rows)
    for key in ("controller_ms", "inference_ms", "wall_tick_ms", "rss_mib"):
        distribution(out, key, [r[key] for r in rows if r[key] is not None])
    for axis, bound in (("v", .10), ("w", .30)):
        values = np.asarray([r[axis] for r in rows])
        out[f"mean_abs_delta_{axis}"] = float(np.abs(np.diff(values)).mean()) if n > 1 else None
        out[f"mean_abs_residual_{axis}"] = float(np.mean([abs(r["residual_" + axis]) * bound for r in rows])) if n else None
    out["mean_normalized_residual_norm"] = float(np.mean(
        [np.hypot(r["residual_v"], r["residual_w"]) for r in rows])) if n else None
    for owner in ("follower", "target"):
        obtained = np.asarray([motion(a, b, owner) for a, b in zip(recording, rows)])
        requested = np.asarray([[r["v"], r["w"]] if owner == "follower" else r["command"] for r in rows])
        for i, axis in enumerate(("v", "w")):
            out[f"{owner}_motion_mae_{axis}"] = float(np.abs(obtained - requested).mean(axis=0)[i]) if n else None
    out["elapsed_s"] = result["elapsed_s"]
    active = result["active_s"]
    out["active_rtf"] = n * DT / active if active else None
    out["cpu_pct_one_core"] = 100 * rows[-1]["cpu_s"] / active if active and n else None
    out["peak_sampled_rss_mib"] = out["rss_mib_p100"]
    recovery = result["recovery"]
    out["loss_events"] = len(recovery)
    out["reacquired_events"] = sum(e["reacquired"] is not None for e in recovery)
    out["stable_events"] = sum(e["stable"] is not None for e in recovery)
    out["censored_reacquisition"] = sum(e["censored"] for e in recovery)
    out["censored_stability"] = sum(e["stable_censored"] for e in recovery)
    for key in ("reacquire_s", "stable_s"):
        available = [e[key] for e in recovery if e[key] is not None]
        out[key + "_conditional_mean"] = float(np.mean(available)) if available else None
    return out, dict(native=native, geometric=geometric, initial=initial, recovery=recovery)
