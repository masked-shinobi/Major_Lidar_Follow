"""Lesson 16. Simulator-only detector, causal observer and shielded control."""

from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from . import dynamic_predictive_safety_filter as v3
from .hybrid_residual import obstacle_aware_controller
from .predictive_safety_filter import DISTANCE_SCALE, RELATIVE_VELOCITY_SCALE
from .moving_target_following_env_v2 import LIDAR_MIN

DT, V, W = v3.DT, v3.V, v3.W


@dataclass(frozen=True)
class Recovery:
    confirmation: int = 3
    predict_ticks: int = 15
    growth: float = 0.12
    speed: float = 0.18
    turn: float = 0.65
    sweep_ticks: int = 14
    stable_ticks: int = 5

    def __post_init__(self):
        counts = (
            self.confirmation,
            self.predict_ticks,
            self.sweep_ticks,
            self.stable_ticks,
        )
        if not all(type(n) is int and n > 0 for n in counts):
            raise ValueError("Positive tick counts required")
        if not (0 < self.growth <= 1 and 0 < self.speed <= V and 0 < self.turn <= W):
            raise ValueError("Invalid recovery bounds")


def blocked(a, b, center, radius):
    """Closed segment to detector point at target center, including tangency."""
    d = np.subtract(b, a)
    offset = np.subtract(center, a)
    u = np.clip(offset @ d / max(d @ d, 1e-12), 0.0, 1.0)
    return np.linalg.norm(offset - u * d) <= radius + 1e-10


def obstacle_scan(circles):
    """Simulate World 05 beams against obstacle disks in follower axes only."""
    ranges = np.full(36, v3.LIDAR_MAX)
    for p, radius in circles:
        along = v3.BEAM_DIRECTIONS @ p
        disc = along**2 - p @ p + radius**2
        hit = (along > 0) & (disc >= 0)
        ranges[hit] = np.minimum(ranges[hit], along[hit] - np.sqrt(disc[hit]))
    return np.maximum(LIDAR_MIN, ranges) / v3.LIDAR_MAX


def detect(raw, info, objects, blackout=False, geometric=False):
    """Privileged simulation boundary. No info fields or object IDs escape."""
    x, y, yaw = np.ravel(info["follower_state"])[:3]
    centers = [
        np.array([info[f"obs{i}_x"], info[f"obs{i}_y"]]) for i in range(len(objects))
    ]
    obstructed = geometric and any(
        blocked([x, y], np.ravel(info["target_state"])[:2], p, o["radius"])
        for p, o in zip(centers, objects)
    )
    if not blackout and not obstructed:
        return raw.copy(), True
    obs = np.zeros_like(raw)
    obs[40:] = raw[40:]  # measured ego, wall ranges and last command
    obs[:36] = obstacle_scan(
        (v3.rotation(-yaw) @ (p - [x, y]), o["radius"])
        for p, o in zip(centers, objects)
    )
    return obs, False


class Observer:
    """All estimates in current body axes. Velocity excludes ego translation."""

    def __init__(self, cfg=Recovery()):
        self.cfg = cfg
        self.last = None
        self.age = self.hits = 0
        self.sigma = 0.0
        self.state = "TRACKING"
        self.recovering = False

    def update(self, obs, visible):
        c = self.cfg
        if visible:
            self.p, self.velocity = v3.target_state(obs)
            self.last = self.p.copy(), self.velocity.copy()
            self.age = 0
            self.sigma = 0.0
            self.hits += 1
            if self.recovering and self.hits >= c.confirmation:
                self.recovering = False
                self.state = "REACQUIRED"
            elif not self.recovering:
                self.state = "TRACKING"
            return obs.copy()

        self.hits = 0
        self.recovering = True
        self.age += 1
        self.sigma = c.growth * self.age * DT
        self.state = (
            "TARGET_LOST"
            if self.age == 1
            else (
                "PREDICTION"
                if self.last and self.age <= c.predict_ticks
                else "SEARCHING"
            )
        )
        rot = v3.rotation(-float(obs[41]) * W * DT)
        ego = np.array([float(obs[40]) * V, 0.0])
        if self.last is None:
            # No bearing prior. A zero range forces unresolved target risk.
            self.p = self.velocity = np.zeros(2)
        else:
            if self.age > c.predict_ticks:
                self.velocity = np.zeros(2)
            self.p = rot @ (self.p + DT * (self.velocity - ego))
            self.velocity = rot @ self.velocity
        out = obs.copy()
        out[36:38] = np.clip(self.p / DISTANCE_SCALE, -1, 1)
        out[38:40] = np.clip(
            (self.velocity - rot @ ego) / RELATIVE_VELOCITY_SCALE, -1, 1
        )
        return out


def search(obs, observer):
    c = observer.cfg
    p = observer.p
    bearing = np.arctan2(p[1], p[0])
    sweeping = observer.state == "SEARCHING"
    if sweeping:
        sign = (-1) ** ((observer.age - 1) // c.sweep_ticks)
        bearing += sign * 0.8
    turn = np.clip(1.3 * bearing, -c.turn, c.turn)
    clearance = obs[:36][v3.BEAM_DIRECTIONS[:, 0] > 0.75].min() * v3.LIDAR_MAX
    confidence = np.exp(-3 * observer.sigma)
    advance = min(
        c.speed * confidence, max(0.0, np.linalg.norm(p) - 1.0 - observer.sigma)
    )
    if clearance < 0.8 or abs(bearing) > 0.6 or observer.state == "TARGET_LOST":
        advance = 0.0
    return np.array([advance, turn])


class Controller:
    """Receives only censored sensor frames. Rebuild for each reset."""

    def __init__(self, policy, strategy, cfg=Recovery()):
        if strategy not in ("stop", "search"):
            raise ValueError(strategy)
        self.policy, self.strategy = policy, strategy
        self.observer = Observer(cfg)
        self.tracker = v3.Tracker()
        self.shield = v3.ResidualConfig()

    def observe(self, frame, visible):
        self.obs = self.observer.update(frame, visible)

    def command(self):
        start = perf_counter_ns()
        obs, observer, shield = self.obs, self.observer, self.shield
        residual = np.zeros(2)
        if observer.recovering:
            base = np.zeros(2)
            candidate = search(obs, observer) if self.strategy == "search" else base
            encoded = v3.encode(base)
        else:
            encoded = obstacle_aware_controller(obs[:42], shield.controller)
            base = v3.decode_action(encoded).ravel()
            if self.policy is not None:
                features = np.concatenate((obs, encoded))
                assert features.shape == (50,) and np.all(np.abs(features) <= 1)
                residual = np.asarray(self.policy(features), dtype=np.float32)
                if residual.shape != (2,) or not np.all(np.abs(residual) <= 1):
                    raise ValueError("Invalid frozen residual")
            candidate = np.clip(
                base + residual * [shield.linear, shield.angular], [0, -W], [V, W]
            )
        gate = perf_counter_ns()
        self.tracker.update(obs)
        # Inflate the target envelope at the input to the unchanged V3 scorer.
        self.tracker.allowance += observer.sigma
        command, d = v3.decide(obs, candidate, base, self.tracker, shield)
        sent = encoded.copy() if np.array_equal(command, base) else v3.encode(command)
        end = perf_counter_ns()
        return sent, dict(
            state=observer.state,
            recovery=observer.recovering,
            residual_v=residual[0],
            residual_w=residual[1],
            proposed_v=candidate[0],
            proposed_w=candidate[1],
            mode=d["mode"],
            intervention=d["intervention"],
            reason=d["intervention_reason"],
            unresolved=d["unresolved"],
            stop_rejection=d["stop_rejection"],
            filter_us=(end - gate) / 1000,
            control_us=(end - start) / 1000,
        )


class VisibilityEnv:
    """Closed-loop adapter. Only the evaluator receives truth and rewards."""

    def __init__(self, task, scene, policy, strategy, cfg=Recovery()):
        self.task, self.scene = task, scene
        self.args = policy, strategy, cfg

    def _sense(self, raw, info):
        start = perf_counter_ns()
        s = self.scene
        blackout = any(a <= self.tick < b for a, b in s["windows"])
        frame, visible = detect(raw, info, s["objects"], blackout, s["phase"] == "B")
        self.control.observe(frame, visible)
        o = self.control.observer
        elapsed = (perf_counter_ns() - start) / 1000
        return dict(
            visible=visible,
            confirmed=not o.recovering,
            sensor_us=elapsed,
            observed_state=o.state,
            uncertainty_m=o.sigma,
            age=o.age,
            estimate_x=o.p[0],
            estimate_y=o.p[1],
            prediction_error_m=(
                np.linalg.norm(o.p - info["relative_position"])
                if not visible and o.last
                else np.nan
            ),
        )

    def reset(self):
        self.tick = 0
        self.control = Controller(*self.args)
        raw, info = self.task.reset(seed=self.scene["seed"])
        return info, self._sense(raw, info)

    def step(self):
        sent, decision = self.control.command()
        raw, reward, term, trunc, info = self.task.step(sent)
        self.tick += 1
        assert np.isfinite(reward) and np.isclose(
            reward, sum(info["reward_terms"].values())
        )
        return (
            info,
            dict(**decision, reward=reward, **self._sense(raw, info)),
            term or trunc,
        )
