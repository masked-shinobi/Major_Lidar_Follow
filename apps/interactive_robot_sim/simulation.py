"""One live IR-SIM world, with the same controller and sensor path as Lesson 18."""

from copy import deepcopy
from dataclasses import asdict
from functools import lru_cache
from math import cos, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
import torch

from src.environments import (
    dynamic_environment_evaluation as dynamic,
    multiseed_training as training,
    occlusion_safety_v4,
    occlusion_safety_v5,
    target_occlusion,
)
from src.environments.moving_target_following_env import DESIRED_DISTANCE, decode_action
from src.environments.moving_target_following_env_v2 import DT, LIDAR_MAX
from src.environments.moving_target_following_env_v3 import MovingTargetFollowingEnvV3
from src.environments.moving_target_following_env_v4 import _V4Task
from src.environments.occlusion_safety_replay import swept

from .keyboard import STOP, command_pair
from .worlds import SIZE, TARGET, world_yaml

ROOT = Path(__file__).resolve().parents[2]
PRODUCTION = ROOT / "models/lesson18/production_79a4f98456"
EVALUATION = ROOT / "results/metrics/target_occlusion_multiseed_49e900b49b3d"
CONTROLLERS = ("Classical V4", "Classical V5", "Hybrid V3", "Hybrid V4", "Hybrid V5")
SEEDS = (42, *training.SEEDS)
DEFAULT_SEED = 51000101
DEFAULT_CONTROLLER = "Hybrid V5"


def checkpoint(seed):
    if seed not in SEEDS:
        raise ValueError("Unknown checkpoint")
    path = (training.h.FILES[training.h.HYBRID] if seed == 42
            else PRODUCTION / str(seed) / "step_080000/model.zip")
    manifest = training.read(EVALUATION / "model_manifest.json")
    record = manifest[("Historical" if seed == 42 else f"Seed {SEEDS.index(seed)}")]
    if (record["seed"] != seed or record["steps"] != 80000
            or Path(record["path"]).name != path.name
            or training.h.digest(path) != record["sha256"]):
        raise ValueError(f"Lesson 18 checkpoint verification failed for {seed}")
    return path, record["sha256"]


@lru_cache(maxsize=4)
def load_model(path, seed, digest):
    # The cache key includes the verified content hash. Check before SB3 deserialization.
    if training.h.digest(path) != digest:
        raise ValueError("Checkpoint changed before loading")
    torch.set_num_threads(1)
    model = training.h.SAC.load(path, device="cpu")
    training.check(model, seed, 80000)
    model.policy.set_training_mode(False)
    return model


class LiveWorld(MovingTargetFollowingEnvV3):
    """Use the evaluated dynamic-circle geometry without a finite action schedule."""

    _validate_obstacle = staticmethod(dynamic.ScheduledV3._validate_obstacle)

    def _observe(self, previous_states=None):
        raw, info = super()._observe(previous_states)
        moving, static = set(), set()
        for i, obj in enumerate(self.sim.obstacle_list):
            (static if obj.static else moving).add(obj.id)
            info[f"obs{i}_x"], info[f"obs{i}_y"] = obj.state[:2, 0]
        info.update(dynamic.classify(info, moving, static))
        return raw, info


class LiveInput:
    """Replace only the exogenous actions at the same IR-SIM call as ScheduledSimulator."""

    def __init__(self, sim, layout):
        self.sim = sim
        self.objects = deepcopy(layout["objects"])
        self.command = STOP

    def __getattr__(self, key):
        return getattr(self.sim, key)

    def step(self, action, action_id):
        ids = list(action_id)
        actions = [action[0], np.array(self.command)[:, None]]
        for obj, spec in zip(self.sim.obstacle_list, self.objects, strict=True):
            if spec["moving"]:
                # Vertical shuttles reverse velocity before crossing a wall.
                y = obj.state[1, 0] + DT * spec["velocity"][1]
                if not obj.radius <= y <= SIZE - obj.radius:
                    spec["velocity"][1] *= -1
                ids.append(obj.id)
                actions.append(np.array(spec["velocity"])[:, None])
        self.sim.step(action=actions, action_id=ids)
        for obj, spec in zip(self.sim.obstacle_list, self.objects, strict=True):
            spec["xy"] = obj.state[:2, 0].tolist()


def bounded_target(pose, request):
    v, w = command_pair(request)
    x, y, yaw = pose
    radius = TARGET["shape"]["radius"]
    next_xy = (x + DT * v * cos(yaw), y + DT * v * sin(yaw))
    if any(p < radius or p > SIZE - radius for p in next_xy):
        return 0., w
    return v, w


def make_loop(task, layout, controller, policy):
    version = controller.split()[1]
    if version == "V3":
        return target_occlusion.VisibilityEnv(task, layout, policy, "search")
    adapter = occlusion_safety_v4 if version == "V4" else occlusion_safety_v5
    return adapter.CandidateEnv(task, layout, policy)


class Simulation:
    """One owner per world. Only censored observations reach the original controllers."""

    def __init__(self, layout, controller=DEFAULT_CONTROLLER, seed=DEFAULT_SEED):
        if controller not in CONTROLLERS or seed not in SEEDS:
            raise ValueError("Unknown controller or seed")
        self.layout = deepcopy(layout)
        self.yaml = world_yaml(layout)
        self.controller, self.seed = controller, seed
        self.model = self.model_info = None
        if controller.startswith("Hybrid"):
            path, sha = checkpoint(seed)
            self.model = load_model(path, seed, sha)
            self.model_info = dict(path=path.relative_to(ROOT).as_posix(), seed=seed,
                                   sha256=sha, steps=80000)
        self._temp = TemporaryDirectory(prefix="lesson18a-")
        self.child = None
        try:
            path = Path(self._temp.name) / "interactive.yaml"
            path.write_text(self.yaml, encoding="utf-8")
            self.child = LiveWorld(path, max_episode_steps=2**31 - 1)
            self.input = LiveInput(self.child.sim, self.layout)
            self.child.sim = self.input
            task = _V4Task(self.child, training.h.COMMON)
            self.env = make_loop(task, self.layout, controller, self._predict if self.model else None)
            self.reset()
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.child is not None:
            self.child.close()
            self.child = None
        self._temp.cleanup()

    def configuration(self):
        control = self.env.control
        return dict(controller=self.controller, selected_seed=self.seed, model=self.model_info,
                    world=self.layout, dt=DT, strategy=control.strategy,
                    shield=asdict(control.shield), forecast=asdict(control.tracker.cfg),
                    recovery=asdict(control.observer.cfg), reward=asdict(training.h.COMMON))

    def reset(self):
        self.input.objects = deepcopy(self.layout["objects"])
        self.input.command = STOP
        self.error_sum = self.in_band = 0
        self.interventions = self.unresolved = 0
        self.paused = True
        self.done = False
        self._previous = None
        self.min_clearance = float("inf")
        info, data = self.env.reset()
        self.row = self._sample(info, data)
        return self.row

    def _predict(self, features):
        if not self.model.observation_space.contains(features):
            raise ValueError("Invalid 50-dimensional SAC input")
        start = perf_counter()
        result = self.model.predict(features, deterministic=True)[0]
        self.inference_ms = (perf_counter() - start) * 1000
        if not self.model.action_space.contains(result):
            raise ValueError("Invalid SAC action")
        self.base = decode_action(features[-2:]).ravel().tolist()
        return result

    def step(self, request):
        if self.paused or self.done:
            return self.row
        start = perf_counter()
        self.input.command = bounded_target(self.row["target"], request)
        self.inference_ms = 0.
        control = self.env.control
        self.base = [0., 0.]
        if self.model is None and not control.observer.recovering:
            # The historical interface omits the base. Read it from the same
            # pure classical function on the same pre-step sensor frame.
            encoded = target_occlusion.obstacle_aware_controller(
                control.obs[:42], control.shield.controller)
            self.base = decode_action(encoded).ravel().tolist()
        info, data, self.done = self.env.step()
        self.row = self._sample(info, data)
        self.row.update(target_request=list(request), step_ms=(perf_counter() - start) * 1000)
        if self.done:
            self.paused = True
        return self.row

    def _clearance(self, info):
        # Same swept relative-segment clearance as the evaluation scorer.
        follower = info["follower_state"][:2]
        centers = [info["target_state"][:2], *(o["xy"] for o in self.input.objects)]
        radii = [self.child.target.radius, *(o["radius"] for o in self.input.objects)]
        relative = np.asarray(centers) - follower
        previous = relative if self._previous is None else self._previous
        gap = min(swept(np.array([a, b]))[-1] - self.child.follower.radius - r
                  for a, b, r in zip(previous, relative, radii, strict=True))
        self._previous = relative
        return float(min(gap, info["boundary_clearance"]))

    def _sample(self, info, data):
        k = self.env.tick
        control = self.env.control
        p = info["follower_state"]
        estimate = None
        if not data["visible"] and control.observer.last is not None:
            estimate = (p[:2] + target_occlusion.v3.rotation(p[2]) @ control.observer.p).tolist()
        error = float(info["distance_error"])
        if k:
            self.error_sum += error
            self.in_band += int(error <= training.h.COMMON.following_tolerance)
            self.interventions += int(data["intervention"])
            self.unresolved += int(data["unresolved"])
        gap = self._clearance(info)
        self.min_clearance = min(self.min_clearance, gap)
        mode = data.get("mode", "")
        return dict(
            step=k, time_s=k * DT, follower=p.tolist(), target=info["target_state"].tolist(),
            objects=deepcopy(self.input.objects), scan=(control.obs[:36] * LIDAR_MAX).tolist(),
            visible=bool(data["visible"]), confirmed=bool(data["confirmed"]),
            state=data["observed_state"], estimate=estimate, uncertainty_m=data["uncertainty_m"],
            decision_state=data.get("state"), recovery=data.get("recovery", False),
            distance=float(info["distance"]), desired=DESIRED_DISTANCE, error=error,
            following_pct=100 * self.in_band / k if k else None,
            mae=self.error_sum / k if k else None, clearance=gap, min_clearance=self.min_clearance,
            target_command=list(self.input.command) if k else None,
            classical=self.base if k else None,
            raw_residual=[float(data["residual_v"]), float(data["residual_w"])] if k else None,
            residual=[float(data["residual_v"]) * control.shield.linear,
                      float(data["residual_w"]) * control.shield.angular] if k else None,
            proposed=[float(data["proposed_v"]), float(data["proposed_w"])] if k else None,
            executed=[info["commanded_linear_velocity"], info["commanded_angular_velocity"]] if k else None,
            intervention=bool(data.get("intervention")), interventions=self.interventions,
            mode=mode, reason=data.get("reason", ""), emergency=mode == "emergency_stops",
            unresolved=bool(data.get("unresolved")), unresolved_count=self.unresolved,
            collisions=int(info["collision"] or info["target_collision"]),
            boundaries=int(info["boundary_violation"]), termination=info["termination_reason"] or "",
            follower_contacts=list(map(int, info["follower_collision_partner_ids"])),
            target_contacts=list(map(int, info["target_collision_partner_ids"])),
            events={name: bool(info[name]) for name in (
                "collision", "target_collision", "static_collision", "dynamic_collision",
                "robot_to_robot_collision", "follower_boundary_violation",
                "target_boundary_violation", "target_lost")},
            inference_ms=self.inference_ms if k else None, filter_ms=data.get("filter_us", 0.) / 1000,
            step_ms=None, period_ms=None, missed=0)
