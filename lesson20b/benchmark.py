"""Admission and matched evaluation for the frozen Lesson 20B protocol."""
import argparse
import json
from copy import deepcopy
import os
from pathlib import Path
import signal
from time import monotonic, perf_counter
import traceback

import numpy as np
import pandas as pd

from backends import IR as HistoricalIR, LAYOUTS, measure, sim
from checkpoint21 import checkpoint, install as install_checkpoint
from contact_routes import install as install_contacts
from controller import Policy
from scenario_design import case_key, make_registration
from episode import dump, resources, TARGET_LOSS_DISTANCE
from gazebo_backend import Gazebo as HistoricalGazebo
from geometry import clearance
from refinement import RefinementPolicy
from src.environments.target_occlusion_eval import events
from store import ROOT, PROJECT, completed, digest, finish, freeze, load, prepare, signature, write

CONFIGS = {
    "C4": ("classical_v4", None),
    "H4-101": ("hybrid_v4", 51000101),
    "H4-102": ("hybrid_v4", 51000102),
    "H4-103": ("hybrid_v4", 51000103),
    "C5": ("classical_v5", None),
    "H5-101": ("hybrid_v5", 51000101),
    "SS-101": ("hybrid_selective_21", 51000101),
}
SMOKE_CONFIGS = {"ir": tuple(CONFIGS), "gazebo": ("C4", "H4-101")}
N = 150
DT = .1


class IR(HistoricalIR):
    def __init__(self, folder, case):
        super().__init__(folder, deepcopy(case))
        self.folder = folder
        self.reset_seed = case["seed"]

    def start(self):
        self.world = sim.Simulation(self.layout, "Classical V4")
        self.objects = self.world.input.objects
        raw, info = self.world.env.task.reset(seed=self.reset_seed)
        (self.folder / "world.yaml").write_text(self.world.yaml)
        return self.sample(raw, info)


class Gazebo(HistoricalGazebo):
    def advance(self, policy, v, w, command):
        f, t, scan, data = super().advance(policy, v, w, command)
        return f, t, scan, dict(data, command_echo=dict(self.echo))


def snapshot(env, f, t):
    return dict(f=f.copy(), t=t.copy(), objects=deepcopy(env.objects))


def assert_sample(state, sensor, metadata, previous=None):
    values = [*state["f"], *state["t"], *sensor]
    values.extend(v for obj in state["objects"] for v in obj["xy"])
    if "scan_time" in metadata:
        values.extend(metadata[k] for k in ("clock", "scan_time", "delay", "skew"))
        if previous and abs(metadata["scan_time"] - previous["scan_time"] - DT) > .011:
            raise RuntimeError("Scan timing discontinuity")
    if not np.isfinite(values).all():
        raise RuntimeError("Nonfinite simulator sample")


def save_tick(stream, row):
    print(dump(row), file=stream, flush=True)


def setup():
    install_checkpoint()
    install_contacts()


def legacy_digests():
    return {str(seed): dict(path=str(path.relative_to(PROJECT)), sha256=sha)
            for seed in (42, 51000101, 51000102, 51000103)
            for path, sha in (checkpoint(seed),)}


def experiment_identity():
    manifest = load(ROOT / "freeze.json")
    for prefix, root in (("project_files", PROJECT), ("workspace_files", Path(os.environ["FOLLOW_WS"])),
                         ("system_files", Path("/"))):
        for name, sha in manifest[prefix].items():
            if digest(root / name) != sha:
                raise ValueError(f"Frozen input changed: {root / name}")
    from manifest import environment
    if manifest["dependencies"] != environment() or manifest["checkpoints"] != legacy_digests():
        raise ValueError("Frozen dependency versions or checkpoints changed")
    return digest(ROOT / "freeze.json")


def checked_registration():
    registration = load(ROOT / "registration.json")
    for entries in (entries for split in registration.values() for entries in split.values()):
        for entry in entries:
            if case_key(entry["case"]) != entry["parameters_sha256"]:
                raise ValueError(f"Scenario digest mismatch: {entry['case']['id']}")
    return registration


def trial(folder, case, repeat, version, *, probe=False):
    identity = dict(version=version, case=case["id"], case_sha256=signature(case), repeat=repeat,
                    role="bumper_positive_control" if probe else "target_only")
    previous = prepare(folder, identity)
    if previous is not None:
        return previous
    trial_case = deepcopy(case)
    if not probe:
        trial_case["layout"]["follower"] = [1., 1., 0.]
    env = Gazebo(folder, trial_case)
    result = dict(reason="horizon", steps=0, accepted=False)
    start = monotonic()
    try:
        f, t, scan, sensors = env.start()
        before = snapshot(env, f, t)
        assert_sample(before, scan, sensors)
        initial = clearance(before, before)
        result.update(initial_clearances_m=initial, initial_native_contacts=sensors["contacts"],
                      target_gap_m=min(g for k, g in initial.items() if k.startswith("target/")),
                      observer_gap_m=min(g for k, g in initial.items() if k.startswith("follower/")))
        seen = set()
        target_travel_m = 0.
        with (folder / "trace.jsonl").open("w") as stream:
            save_tick(stream, dict(step=0, **before, **sensors, gaps=initial))
            if not probe and (sensors["contacts"] or min(initial.values()) <= 0):
                result.update(reason="initial_contact_or_boundary", contacts=sensors["contacts"])
            else:
                for tick, request in enumerate(case["commands"], 1):
                    command = [0., 0.] if probe else request
                    f, t, scan, current = env.advance(None, .45 if probe else 0., 0., command)
                    after = snapshot(env, f, t)
                    assert_sample(after, scan, current, sensors)
                    gaps = clearance(before, after)
                    target_travel_m += float(np.linalg.norm(t[:2] - before["t"][:2]))
                    target_gap = min(g for k, g in gaps.items() if k.startswith("target/"))
                    observer_gap = min(g for k, g in gaps.items() if k.startswith("follower/"))
                    save_tick(stream, dict(step=tick, **after, command=command, gaps=gaps, **current))
                    result.update(steps=tick, target_gap_m=min(target_gap, result["target_gap_m"]),
                                  observer_gap_m=min(observer_gap, result["observer_gap_m"]))
                    if probe:
                        for owner, _, pairs in current["contacts"]:
                            if any(any("follower" in p for p in pair) and any("target" in p for p in pair)
                                   for pair in pairs):
                                seen.add(owner)
                        if seen == {"follower", "target"}:
                            result.update(reason="positive_control", accepted=True, owners=sorted(seen),
                                          contacts=current["contacts"])
                            break
                    elif current["f_contact"] or current["t_contact"] or min(target_gap, observer_gap) <= 0:
                        result.update(reason="contact_or_boundary", contacts=current["contacts"], gaps=gaps)
                        break
                    before, sensors = after, current
        result["target_travel_m"] = target_travel_m
        if not probe and result["reason"] == "horizon" and result["steps"] == N:
            if target_travel_m < 1e-6 and any(v > 0 for v, _ in case["commands"]):
                raise RuntimeError("Target pose stream shows no realized translation")
            result["accepted"] = bool(min(result["target_gap_m"], result["observer_gap_m"]) > .10)
            if not result["accepted"]:
                result["reason"] = "insufficient_physical_clearance"
        if probe and not result["accepted"]:
            raise RuntimeError("Positive control did not detect both body sensors")
    except Exception:
        result.update(reason="error", exception=traceback.format_exc())
    finally:
        env.close()
    result["elapsed_s"] = monotonic() - start
    saved = finish(folder, identity, result)
    print(case["id"], repeat, result["reason"], result["steps"], flush=True)
    if result["reason"] == "error":
        raise RuntimeError(result["exception"])
    return saved


def admit(split, version, registration):
    folder = ROOT / "artifacts" / split / "admission"
    probe = registration["probe"]["empty"][0]["case"]
    positive = trial(folder / "contact-control", probe, 1, version, probe=True)
    accepted, decisions = [], []
    quota = 5 if split == "core" else 1
    for kind, entries in registration[split].items():
        count = 0
        for entry in entries:
            case = entry["case"]
            decision = dict(id=case["id"], seed=case["seed"], parameters_sha256=entry["parameters_sha256"])
            if entry["nominal_pass"]:
                runs = [trial(folder / case["id"] / f"run-{i}", case, i, version) for i in (1, 2)]
                decision.update(accepted=all(r["accepted"] for r in runs),
                                runs=[dict(reason=r["reason"], sha256=digest(
                                    folder / case["id"] / f"run-{i}" / "result.json"))
                                      for i, r in enumerate(runs, 1)])
            else:
                decision.update(accepted=False, reason=entry["nominal_rejection"])
            decisions.append(decision)
            if decision["accepted"]:
                accepted.append(case)
                count += 1
            write(folder / "progress.json", dict(decisions=decisions, accepted=[c["id"] for c in accepted]))
            if count == quota:
                break
        if count != quota:
            raise RuntimeError(f"Registered {kind} queue exhausted ({count}/{quota}); no policy runs allowed")
    freeze(folder / "admitted.json", dict(version=version, accepted=accepted, decisions=decisions,
                                          contact_control_sha256=digest(folder / "contact-control/result.json"),
                                          contact_control_owners=positive["owners"]))


def admission(split, version):
    folder = ROOT / "artifacts" / split / "admission"
    data = load(folder / "admitted.json")
    if data["version"] != version:
        raise ValueError("Admission version differs")
    registration = checked_registration()
    registered = {e["case"]["id"]: e for entries in registration[split].values() for e in entries}
    expected = 30 if split == "core" else 1
    cases = data["accepted"]
    accepted_ids = [c["id"] for c in cases]
    if (len(set(accepted_ids)) != expected or accepted_ids !=
            [d["id"] for d in data["decisions"] if d["accepted"]]):
        raise ValueError("Admission set is incomplete or changed")
    positive_path = folder / "contact-control"
    probe = registration["probe"]["empty"][0]["case"]
    probe_identity = dict(version=version, case=probe["id"], case_sha256=signature(probe),
                          repeat=1, role="bumper_positive_control")
    if (digest(positive_path / "result.json") != data["contact_control_sha256"]
            or not (completed(positive_path, probe_identity) or {}).get("accepted")):
        raise ValueError("Positive control evidence changed")
    quota = 5 if split == "core" else 1
    considered = iter(data["decisions"])
    for entries in registration[split].values():
        count = 0
        for entry in entries:
            case = entry["case"]
            decision = next(considered)
            if decision["id"] != case["id"] or decision["parameters_sha256"] != entry["parameters_sha256"]:
                raise ValueError("Admission order or parameters changed")
            passes = []
            if entry["nominal_pass"]:
                if len(decision["runs"]) != 2:
                    raise ValueError("Missing repeat")
                for i, run in enumerate(decision["runs"], 1):
                    path = folder / case["id"] / f"run-{i}"
                    identity = dict(version=version, case=case["id"], case_sha256=signature(case),
                                    repeat=i, role="target_only")
                    evidence = completed(path, identity)
                    if evidence is None or digest(path / "result.json") != run["sha256"]:
                        raise ValueError(f"Physical admission evidence altered: {path}")
                    passes.append(evidence["accepted"])
            if decision["accepted"] != (len(passes) == 2 and all(passes)):
                raise ValueError("Admission decision differs from evidence")
            if decision["accepted"]:
                count += 1
                if count == quota:
                    break
        if count != quota:
            raise ValueError("Admission category quota not met")
    if next(considered, None) is not None or any(registered[c["id"]]["case"] != c for c in cases):
        raise ValueError("Admission includes unregistered records")
    return cases, digest(folder / "admitted.json")


def identity_for(case, label, engine, version, admitted_hash):
    mode, seed = CONFIGS[label]
    return dict(version=version, admission_sha256=admitted_hash, case=case["id"],
                case_sha256=signature(case), category=case["category"], simulator=engine,
                configuration=label, controller=mode, actor_seed=seed,
                checkpoint_sha256=checkpoint(seed)[1] if seed is not None else None)


def evaluate(folder, case, identity):
    prior_result = prepare(folder, identity)
    if prior_result is not None:
        return prior_result
    engine = identity["simulator"]
    mode, seed = identity["controller"], identity["actor_seed"]
    LAYOUTS[case["layout"]["scenario"]] = case["layout"]["objects"]
    env = IR(folder, case) if engine == "ir" else Gazebo(folder, case)
    result = dict(reason="horizon", steps=0)
    rows = []
    start = monotonic()
    active = None
    try:
        policy_class = RefinementPolicy if mode == "hybrid_selective_21" else Policy
        policy = policy_class(mode, seed)
        if getattr(policy, "digest", None) != identity["checkpoint_sha256"]:
            raise RuntimeError("Controller checkpoint identity differs")
        f, t, raw, sensors = env.start()
        prior = snapshot(env, f, t)
        assert_sample(prior, raw, sensors)
        initial = dict(**prior, sensors=sensors, gaps=clearance(prior, prior))
        write(folder / "initial.json", json.loads(dump(initial)))
        baseline, _ = resources()
        active = monotonic()
        previous = None
        with (folder / "trace.jsonl").open("w") as stream:
            if sensors["f_contact"] or sensors["t_contact"] or min(initial["gaps"].values()) <= 0:
                result["reason"] = "initial_contact_or_boundary"
            else:
                for k, command in enumerate(case["commands"]):
                    tick_start = perf_counter()
                    blackout = any(l <= k < r for l, r in case["windows"])
                    if engine == "ir":
                        info = dict(follower_state=f, target_state=t)
                        for j, obj in enumerate(env.objects):
                            info[f"obs{j}_x"], info[f"obs{j}_y"] = obj["xy"]
                        frame, visible = sim.target_occlusion.detect(raw, info, env.objects, blackout, True)
                    else:
                        frame, visible = measure(raw, f, t, previous, env.objects, blackout)
                    clock = perf_counter()
                    v, w, control = policy.step(frame, bool(visible))
                    if seed is None and (control["residual_v"] != 0 or control["residual_w"] != 0):
                        raise RuntimeError("Nonzero classical residual")
                    controller_ms = (perf_counter() - clock) * 1000
                    previous = f, t
                    f, t, raw, current = env.advance(policy, v, w, command)
                    after = snapshot(env, f, t)
                    assert_sample(after, raw, current, sensors)
                    gaps = clearance(prior, after)
                    distance = float(np.linalg.norm(t[:2] - f[:2]))
                    following = abs(distance - 1.) <= .20
                    cpu, rss = resources()
                    row = dict(step=k + 1, time_s=(k + 1) * DT, **after, command=command, frame=frame,
                               blackout=blackout, distance_m=distance, following=following, gaps=gaps,
                               confirmed=not policy.control.observer.recovering, controller_ms=controller_ms,
                               cpu_s=cpu - baseline, rss_mib=rss, wall_tick_ms=(perf_counter() - tick_start) * 1000,
                               **current, **control)
                    save_tick(stream, row)
                    rows.append(row)
                    if any(value <= 0 for key, value in gaps.items() if key.endswith("/boundary")):
                        result["reason"] = "boundary"
                    elif current["f_contact"] or current["t_contact"]:
                        result["reason"] = "native_contact"
                    elif min(gaps.values()) <= 0:
                        result["reason"] = "geometric_contact"
                    elif distance > TARGET_LOSS_DISTANCE or current.get("terminated"):
                        result["reason"] = "target_lost"
                    if result["reason"] != "horizon":
                        break
                    prior, sensors = after, current
    except Exception:
        result.update(reason="error", exception=traceback.format_exc())
    finally:
        result["active_s"] = monotonic() - active if active is not None else None
        env.close()
    result.update(steps=len(rows), elapsed_s=monotonic() - start,
                  recovery=events(pd.DataFrame(rows), result["reason"]) if rows else [])
    saved = finish(folder, identity, json.loads(dump(result)))
    print(engine, case["id"], identity["configuration"], result["reason"], len(rows), flush=True)
    if result["reason"] == "error":
        raise RuntimeError(result["exception"])
    return saved


def schedule(split, engine, version):
    cases, admitted_hash = admission(split, version)
    labels = tuple(CONFIGS) if split == "core" else SMOKE_CONFIGS[engine]
    for case in cases:
        for label in labels:
            identity = identity_for(case, label, engine, version, admitted_hash)
            folder = ROOT / "artifacts" / split / engine / case["id"] / label
            yield folder, case, identity


def terminate(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("register", "freeze", "admit", "plan", "ir", "gazebo", "report", "historical-plots"))
    parser.add_argument("--split", choices=("core", "smoke"), default="core")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, terminate)
    if args.stage == "register":
        registration = make_registration()
        print({key: sum(e["nominal_pass"] for e in entries) for key, entries in registration["core"].items()})
        return
    if args.stage == "freeze":
        from manifest import create
        create()
        return
    version = experiment_identity()
    setup()
    if args.stage == "historical-plots":
        from publication import historical_figures
        historical_figures(ROOT / "publication")
    elif args.stage == "admit":
        admit(args.split, version, checked_registration())
    elif args.stage == "report":
        from analysis import report
        report(args.split, version)
    else:
        engine = args.stage
        if engine == "plan":
            for backend in ("ir", "gazebo"):
                jobs = list(schedule(args.split, backend, version))
                done = sum(completed(path, identity) is not None for path, _, identity in jobs)
                print(f"{backend}: {done}/{len(jobs)} completed")
        else:
            for folder, case, identity in schedule(args.split, engine, version):
                evaluate(folder, case, identity)


if __name__ == "__main__":
    main()
