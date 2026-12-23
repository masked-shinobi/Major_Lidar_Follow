"""Supplement nested scenario fingerprints with older flat scenario manifests."""
from scenario_design import case_key, normalized
from store import PROJECT, ROOT, digest, freeze, load, signature


def flat_cases(node, constant=None, horizon=150):
    if isinstance(node, list):
        for item in node:
            yield from flat_cases(item, constant, horizon)
    elif isinstance(node, dict):
        constant = node.get("target_command", constant)
        horizon = node.get("horizon", horizon)
        if {"follower", "target"} <= node.keys() and ("objects" in node or "obstacles" in node):
            commands = node.get("commands")
            if commands is None and isinstance(constant, (list, tuple)) and len(constant) == 2:
                commands = [constant] * horizon
            if commands is not None:
                objects = node.get("objects")
                if objects is None:
                    objects = [dict(xy=spec[:2], radius=spec[2], velocity=[0, 0])
                               for spec in node["obstacles"]]
                if not all({"xy", "radius", "velocity"} <= obj.keys() for obj in objects):
                    raise ValueError(f"Unrecognized obstacle record: {node.get('scenario')}")
                yield dict(layout=dict(follower=node["follower"], target=node["target"], objects=objects),
                           commands=commands, windows=node.get("windows", []))
        for value in node.values():
            if isinstance(value, (list, dict)) and (value is not node.get("commands")):
                yield from flat_cases(value, constant, horizon)


def audit():
    reference = load(ROOT / "independence.json")
    plan = load(ROOT / "registration.json")
    registered = [entry["case"] for split in plan.values() for entries in split.values() for entry in entries]
    history = set(reference["historical_parameter_hashes"])
    direct, profiles, manifests = set(), set(), {}
    for filename in ("scenario_manifest.json", "registered.json", "historical_manifest.json"):
        for path in sorted((PROJECT / "results/metrics").rglob(filename)):
            count = 0
            for case in flat_cases(load(path)):
                count += 1
                direct.add(case_key(case))
                profiles.add(signature(normalized(case["commands"])))
            manifests[path.relative_to(PROJECT).as_posix()] = dict(sha256=digest(path), materialized=count)
    collisions = [case["id"] for case in registered if case_key(case) in direct | history]
    command_duplicates = [case["id"] for case in registered
                          if signature(normalized(case["commands"])) in profiles]
    if collisions or command_duplicates:
        raise ValueError(f"Unindependent historical parameters: {collisions}, commands: {command_duplicates}")
    result = dict(tested_registered_cases=len(registered), unique_historical_full_scenarios=len(direct | history),
                  distinct_older_command_schedules=len(profiles),
                  archived_manifests=manifests, scenario_matches=collisions, command_matches=command_duplicates)
    freeze(ROOT / "independence-supplement.json", result)
    print(f"Checked {len(registered)} registered cases against {len(direct | history)} historical fingerprints.")


if __name__ == "__main__":
    audit()
