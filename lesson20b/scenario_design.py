"""Generate preordered candidate queues and audit observable historical inputs."""
from copy import deepcopy
import re
import random

import yaml

from apps.interactive_robot_sim.worlds import LAYOUTS, disk, scene, validate
from geometry import clearance
from register import target_gap
from store import PROJECT, ROOT, freeze, load, signature

CATEGORIES = ("empty", "single", "multiple", "dynamic", "varied", "occlusion")
CORE_BASE = 206200000
SMOKE_BASE = 206300000
PROBE_SEED = 206400000
QUEUE_SIZE = 24
DYNAMIC_QUEUE_SIZE = 96


def normalized(value):
    """Normalize float serialization noise and irrelevant object order."""
    if isinstance(value, dict):
        return {k: normalized(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [normalized(v) for v in value]
    if isinstance(value, (float, int)) and not isinstance(value, bool):
        q = round(float(value), 6)
        return q if q else 0.
    return value


def geometry_key(follower, target, objects):
    disks = [[*o["xy"], o["radius"], *o["velocity"]] for o in objects]
    return [follower, target, sorted(disks)]


def case_key(case):
    layout = case["layout"]
    return signature(normalized([geometry_key(layout["follower"], layout["target"], layout["objects"]),
                                 case["commands"], case["windows"]]))


def geometry_from_world(world):
    robots = world.get("robot", [])
    if len(robots) != 2:
        return None
    disks = []
    obstacles = world.get("obstacle", []) or []
    if isinstance(obstacles, dict):
        obstacles = [obstacles]
    for obj in obstacles:
        shape, xy = obj.get("shape", {}), obj.get("state", [])
        if shape.get("name") != "circle" or len(xy) < 2:
            return None
        disks.append([*xy[:2], shape["radius"]])
    return [robots[0]["state"][:3], robots[1]["state"][:3], sorted(disks)]


def spatial_key(layout):
    return signature(normalized([layout["follower"], layout["target"],
                                sorted([*o["xy"], o["radius"]] for o in layout["objects"])]))


def history():
    """Read archived manifests, fixed/world YAML, legacy generators and seed declarations."""
    from backends import scenarios
    from src.environments.multiseed_training import used_seeds

    scenarios_seen, static_seen, sources = {}, {}, []
    seeds = used_seeds() | {42, 180001}
    seed_pattern = re.compile(r'["\']?\b\w*seed\w*["\']?\s*[:=]\s*(\d+)', re.I)
    roots = ("src", "tests", "configs", "notebooks", "models", "results", "simulations",
             "scripts", "apps", "interactive_sessions", "lesson19d", "lesson19e", "lesson19f",
             "lesson20a", "lesson20a1")

    def visit(obj, source, seed_field=False):
        if isinstance(obj, int) and seed_field and not isinstance(obj, bool):
            seeds.add(obj)
        elif isinstance(obj, list):
            for item in obj:
                visit(item, source, seed_field)
        elif isinstance(obj, dict):
            if {"layout", "commands", "windows"} <= obj.keys():
                scenarios_seen.setdefault(case_key(obj), source)
            for name, item in obj.items():
                visit(item, source, seed_field or "seed" in name.lower())

    for root in roots:
        for path in sorted((PROJECT / root).rglob("*")):
            if not path.is_file() or "__pycache__" in path.parts:
                continue
            source = path.relative_to(PROJECT).as_posix()
            if path.suffix == ".json" and path.name in {
                "plan.json", "development.json", "registered.json", "rejected.json",
                "scenario_manifest.json", "seed_manifest.json", "training_seeds.json", "config.json",
                "training.json", "historical_manifest.json", "model_manifest.json",
            }:
                visit(load(path), source)
                sources.append(source)
            elif path.suffix in (".py", ".ipynb", ".toml"):
                seeds.update(map(int, seed_pattern.findall(path.read_text(encoding="utf-8-sig"))))
                sources.append(source)
            elif path.suffix in (".yaml", ".yml") and ("worlds" in path.parts or root == "configs"):
                world = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
                if isinstance(world, dict):
                    expr = geometry_from_world(world)
                    if expr is not None:
                        static_seen.setdefault(signature(normalized(expr)), source)
                sources.append(source)
    for case in scenarios():
        scenarios_seen[case_key(case)] = "lesson19e/backends.py:scenarios"
    return seeds, scenarios_seen, static_seen, sources


def candidate(category, seed, split):
    rng = random.Random(seed)
    identifier = f"{split}-{category}-{seed}"
    # Use familiar task categories with independent disk layouts, applied speeds,
    # yaw requests and segment boundaries drawn directly from the registered seed.
    objects = []
    if category == "single":
        objects = [disk(rng.uniform(5.2, 7.1), rng.uniform(5.9, 7.0), .4)]
    elif category == "multiple":
        objects = [disk(rng.uniform(2.8, 3.7), rng.uniform(3.2, 4.1)),
                   disk(rng.uniform(5.0, 6.2), rng.uniform(5.9, 6.9)),
                   disk(rng.uniform(7.3, 8.1), rng.uniform(3.2, 4.3))]
    elif category == "dynamic":
        objects = [disk(rng.uniform(4.7, 6.5), rng.uniform(2.5, 3.7), vy=rng.uniform(.10, .21)),
                   disk(rng.uniform(7.3, 8.3), rng.uniform(6.6, 8.), vy=-rng.uniform(.10, .19))]
    elif category == "occlusion":
        objects = [disk(rng.uniform(4.8, 6.2), rng.uniform(5.8, 6.8)),
                   disk(rng.uniform(6.8, 8.1), rng.uniform(3.6, 4.4))]
    LAYOUTS[identifier] = objects
    layout = scene(identifier)
    speed = rng.uniform(.21, .35)
    turn = rng.uniform(.055, .14)
    direction = rng.choice((-1, 1))
    cuts = [0, rng.randrange(23, 38), rng.randrange(53, 68),
            rng.randrange(83, 98), rng.randrange(113, 128), 150]
    profiles = [(speed * rng.uniform(.91, 1.07), direction * turn * sign)
                for sign in (1, -1, -1, 1, 0)]
    if category == "varied":
        profiles = [(speed, 0), (0, direction * rng.uniform(.35, .62)),
                    (rng.uniform(.33, .43), 0), (rng.uniform(.12, .21), -direction * rng.uniform(.42, .67)),
                    (rng.uniform(.26, .37), direction * turn)]
    commands = [[round(v, 8), round(w, 8)] for i, (v, w) in enumerate(profiles)
                for _ in range(cuts[i], cuts[i + 1])]
    start = rng.randrange(30, 66)
    windows = [[start, start + rng.randrange(16, 33)]] if category == "occlusion" else []
    return dict(id=identifier, category=category, seed=seed, layout=layout,
                commands=commands, windows=windows)


def make_registration():
    seeds, prior_cases, prior_spatial, sources = history()
    used = set(prior_cases)
    design = {}
    for split, selections, base in (("core", CATEGORIES, CORE_BASE),
                                     ("smoke", ("dynamic",), SMOKE_BASE),
                                     ("probe", ("empty",), PROBE_SEED)):
        batches = {}
        for idx, kind in enumerate(selections):
            entries = []
            size = DYNAMIC_QUEUE_SIZE if kind == "dynamic" else QUEUE_SIZE
            for offset in range(size if split == "core" else 1):
                seed = base + idx * 1000 + offset
                if seed in seeds:
                    raise ValueError(f"Historical seed collision: {seed}")
                case = candidate(kind, seed, split)
                key = case_key(case)
                if key in used:
                    raise ValueError(f"Duplicate complete scenario: {case['id']}")
                # Empty layouts deliberately reuse the common arena and starts.
                if case["layout"]["objects"] and spatial_key(case["layout"]) in prior_spatial:
                    raise ValueError(f"Duplicate historical obstacle layout: {case['id']}")
                used.add(key)
                entry = dict(case=case, parameters_sha256=key)
                try:
                    validate(case["layout"])
                    state = dict(f=case["layout"]["follower"], t=case["layout"]["target"],
                                 objects=case["layout"]["objects"])
                    entry["initial_clearance_m"] = min(clearance(state, state).values())
                    entry["nominal_target_clearance_m"] = target_gap(case)
                    entry["nominal_pass"] = entry["nominal_target_clearance_m"] > .15
                    if not entry["nominal_pass"]:
                        entry["nominal_rejection"] = "target swept clearance <= 0.15 m"
                except ValueError as exc:
                    entry.update(nominal_pass=False, nominal_rejection=str(exc))
                entries.append(entry)
            batches[kind] = entries
        design[split] = batches
    audit = dict(seed_values=len(seeds), explicit_scenarios=len(prior_cases),
                 fixed_or_materialized_worlds=len(prior_spatial), sources=sources,
                 historical_parameter_hashes=prior_cases, historical_geometry_hashes=prior_spatial,
                 historical_seed_values=sorted(seeds))
    freeze(ROOT / "independence.json", audit)
    freeze(ROOT / "registration.json", design)
    freeze(ROOT / "nominal-shortlist.json", {
        kind: [e["case"]["id"] for e in entries if e["nominal_pass"]][:5]
        for kind, entries in design["core"].items()
    })
    if any(sum(e["nominal_pass"] for e in entries) < 5 for entries in design["core"].values()):
        raise ValueError("Registered queue has fewer than five nominally viable cases")
    return design
