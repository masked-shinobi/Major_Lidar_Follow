"""Interactive layouts in metres. Only validated layouts reach IR-SIM."""

from copy import deepcopy
from math import dist, isfinite

import yaml

from src.environments.moving_target_following_env_v2 import DEFAULT_WORLD

TEMPLATE = yaml.safe_load(DEFAULT_WORLD.read_text(encoding="utf-8"))
FOLLOWER, TARGET = TEMPLATE["robot"]
SIZE = TEMPLATE["world"]["width"]
MARGIN = 0.10
CUSTOM = "Custom layout"


def disk(x, y, radius=0.36, vy=0.0):
    return dict(xy=[x, y], radius=radius, moving=bool(vy), velocity=[0.0, vy])


LAYOUTS = {
    "Empty world": [],
    "Single static obstacle": [disk(6, 5.3, 0.4)],
    "Multiple static obstacles": [
        disk(3, 6.3), disk(5.2, 3.8), disk(6.8, 5.5), disk(7.7, 7.4)
    ],
    "Narrow passage": [disk(x, y, 0.45) for x in (5.4, 6.5, 7.6) for y in (4, 6)],
    "Moving obstacles": [disk(5.8, 3.7, vy=0.2), disk(7.4, 7.1, vy=-0.16)],
    "Target occlusion": [disk(5.6, 6.1), disk(6.4, 3.8)],
    CUSTOM: [],
}


def scene(name, custom=None):
    if name not in LAYOUTS:
        raise ValueError("Unknown scenario")
    objects = custom if name == CUSTOM and custom is not None else LAYOUTS[name]
    # Lesson 16 detector uses phase B for line-of-sight testing. The occlusion
    # preset adds a 2 s detector blackout so stationary demos also exercise search.
    return dict(scenario=name, seed=180001, phase="B", follower=[2., 5., 0.],
                target=[4., 5., 0.], objects=deepcopy(objects),
                windows=[[30, 50]] if name == "Target occlusion" else [])


def validate(layout):
    """Reject malformed imports, intersecting footprints and insufficient space."""
    name = layout["scenario"]
    objects = layout["objects"]
    if not isinstance(objects, list) or layout != scene(name, objects):
        raise ValueError("Layout differs from supported start, motion or sensor settings")
    footprints = []
    for label, robot in (("follower", FOLLOWER), ("target", TARGET)):
        footprints.append((layout[label][:2], robot["shape"]["radius"], label))
    for i, obj in enumerate(objects):
        xy, radius = obj["xy"], obj["radius"]
        if name == CUSTOM and obj != disk(*xy):
            raise ValueError("Custom layouts support static 0.36 m disks")
        footprints.append((xy, radius, f"disk {i + 1}"))
    for i, (xy, radius, label) in enumerate(footprints):
        if len(xy) != 2 or not all(type(x) in (int, float) and isfinite(x) for x in xy):
            raise ValueError("Expected finite coordinates")
        if min(*xy, SIZE - xy[0], SIZE - xy[1]) < radius + MARGIN:
            raise ValueError(f"Move {label} farther from the wall")
        for other, r, key in footprints[:i]:
            if dist(xy, other) < radius + r + MARGIN:
                raise ValueError(f"Move {label} farther from {key}")


def world_yaml(layout):
    validate(layout)
    world = deepcopy(TEMPLATE)
    for robot, key in zip(world["robot"], ("follower", "target"), strict=True):
        robot["state"] = layout[key]
    for spec in layout["objects"]:
        obj = dict(kinematics=dict(name="omni" if spec["moving"] else "static"),
                   state=[*spec["xy"], 0.0], shape=dict(name="circle", radius=spec["radius"]))
        if spec["moving"]:
            obj.update(vel_min=[-0.3, -0.3], vel_max=[0.3, 0.3], static=False)
        world.setdefault("obstacle", []).append(obj)
    return yaml.safe_dump(world, sort_keys=False)


class Editor:
    """Stage edits separately. Commit one valid change per mouse release."""

    def __init__(self, objects):
        self.objects = deepcopy(objects)
        self.dragging = None

    def press(self, point, remove=False):
        self.dragging = None
        for i, obj in enumerate(self.objects):
            if dist(point, obj["xy"]) <= obj["radius"]:
                if remove:
                    self.objects.pop(i)
                else:
                    self.dragging = i
                return
        if not remove:
            self.dragging = len(self.objects)

    def preview(self, point):
        objects = self.objects.copy()
        if self.dragging is not None and point is not None:
            objects[self.dragging:self.dragging + 1] = [disk(*point)]
        return objects

    def release(self, point):
        objects = self.preview(point)
        self.dragging = None
        validate(scene(CUSTOM, objects))
        self.objects = objects
