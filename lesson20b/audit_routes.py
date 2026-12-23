"""Read-only validation of registered inputs and physical admission receipts.

Never launches a simulator, selects cases, or runs a controller.
"""
import argparse
import csv
import math
from collections import Counter

from benchmark import admission, checked_registration, experiment_identity
from geometry import clearance
from metrics import trace
from register import target_gap
from scenario_design import candidate, spatial_key
from store import ROOT, digest, load, write


def check(ok, context):
    if not ok:
        raise ValueError(context)


def verify_registration(registration):
    history = load(ROOT / "independence.json")
    seeds = set(history["historical_seed_values"])
    hashes = set(history["historical_parameter_hashes"])
    for split, queues in registration.items():
        for category, entries in queues.items():
            for entry in entries:
                case = entry["case"]
                name = case["id"]
                seed = case["seed"]
                key = entry["parameters_sha256"]
                check(seed not in seeds and key not in hashes, f"duplicate seed or parameters {name}")
                seeds.add(seed)
                hashes.add(key)
                check(candidate(category, seed, split) == case, f"generator drift {name}")
                if case["layout"]["objects"]:
                    check(spatial_key(case["layout"]) not in history["historical_geometry_hashes"],
                          f"historical obstacle geometry {name}")
                if entry["nominal_pass"]:
                    gap = target_gap(case)
                    check(gap > .15 and gap == entry["nominal_target_clearance_m"]
                          and entry["initial_clearance_m"] > 0, f"nominal clearance {name}")


def replay(case, rows):
    name = case["id"]
    check(len(rows) == 151 and len(case["commands"]) == 150, f"incomplete {name}")
    target = observer = math.inf
    travel = 0.
    prior = rows[0]
    check(prior["objects"] == case["layout"]["objects"], f"initial obstacles {name}")
    check(math.dist(prior["t"][:2], case["layout"]["target"][:2]) < 1e-6
          and math.dist(prior["f"][:2], [1, 1]) < 1e-6, f"initial positions {name}")
    for tick, row in enumerate(rows):
        context = f"{name} step {tick}"
        check(row["step"] == tick and not (row["contacts"] or row["f_contact"] or row["t_contact"]),
              f"sequence or contact {context}")
        check(all(math.isfinite(x) for x in [*row["f"], *row["t"], row["clock"], row["scan_time"],
                                             row["delay"], row["skew"],
                                             *(x for obj in row["objects"] for x in obj["xy"])]),
              f"nonfinite sample {context}")
        check(0 <= row["skew"] <= .022, f"odometry alignment {context}")
        if tick:
            v, w = case["commands"][tick-1]
            echoes = row["command_echo"]
            check(row["command"] == [v, w] and echoes["target"] == [v, 0, w]
                  and echoes["follower"] == [0, 0, 0], f"command mismatch {context}")
            check(abs(row["scan_time"] - prior["scan_time"] - .1) <= .011, f"scan timing {context}")
            travel += math.dist(prior["t"][:2], row["t"][:2])
        gaps = clearance(prior, row)
        check(gaps == row["gaps"], f"swept geometry mismatch {context}")
        target = min(target, *(v for k, v in gaps.items() if k.startswith("target/")))
        observer = min(observer, *(v for k, v in gaps.items() if k.startswith("follower/")))
        prior = row
    check(min(target, observer) > .10 and travel >= 1e-6, f"physical clearance or travel {name}")
    return dict(target_gap_m=target, observer_gap_m=observer, target_travel_m=travel)


def audit(split):
    version = experiment_identity()
    registration = checked_registration()
    verify_registration(registration)
    cases, manifest_hash = admission(split, version)
    folder = ROOT / "artifacts" / split / "admission"
    decisions = load(folder / "admitted.json")["decisions"]
    probe = load(folder / "contact-control/result.json")
    owners = {owner for owner, _, pairs in probe["contacts"] for pair in pairs
              if {item.split("::")[0] for item in pair} == {"follower", "target"}}
    check(owners == {"follower", "target"}, "missing scoped contact evidence")
    partitions = {load(folder / "contact-control/backend.json")["partition"]}
    nominal = {e["case"]["id"]: e for queue in registration[split].values() for e in queue}
    records = []
    for case in cases:
        name = case["id"]
        for repeat in (1, 2):
            path = folder / name / f"run-{repeat}"
            partition = load(path / "backend.json")["partition"]
            check(partition not in partitions, f"reused transport partition {name}")
            partitions.add(partition)
            receipt = load(path / "result.json")
            check(receipt["steps"] == 150 and receipt["reason"] == "horizon", f"receipt {name}")
            verified = replay(case, trace(path))
            check(all(math.isclose(value, receipt[key], abs_tol=1e-12) for key, value in verified.items()),
                  f"summary mismatch {name}")
            records.append(dict(case=name, category=case["category"], seed=case["seed"], repeat=repeat,
                                nominal_gap_m=nominal[name]["nominal_target_clearance_m"], **verified,
                                partition=partition, result_sha256=digest(path / "result.json")))
    with (folder / "verified_routes.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    summary = dict(version=version, admission_sha256=manifest_hash, split=split,
                   categories=Counter(case["category"] for case in cases),
                   nominal_rejects_considered=sum("runs" not in d for d in decisions),
                   physical_rejects=sum("runs" in d and not d["accepted"] for d in decisions),
                   accepted_repeats=len(records), command_pairs_checked=150 * len(records),
                   minimum_m={k: min(row[k] for row in records)
                              for k in ("nominal_gap_m", "target_gap_m", "observer_gap_m")},
                   positive_control_owners=sorted(owners), positive_control_step=probe["steps"],
                   routes_sha256=digest(folder / "verified_routes.csv"))
    write(folder / "verified.json", summary)
    print(summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("split", choices=["smoke", "core"])
    audit(parser.parse_args().split)
