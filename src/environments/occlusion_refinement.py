"""Lesson 16A. Only the recovery proposal changes. No simulator access."""

from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from . import target_occlusion as old


@dataclass(frozen=True)
class Bounds:
    confidence_limit_m: float = 0.42
    speed: float = 0.18
    yaw_rate: float = 0.65
    lead_s: float = 0.65
    corridor_m: float = 0.35
    brake_m: float = 0.48
    lookahead_m: float = 1.10


BOUNDS = Bounds()
ANGLES = np.linspace(-1.35, 1.35, 31)
DIRECTIONS = np.column_stack([np.cos(ANGLES), np.sin(ANGLES)])


def proposal(obs, o):
    """Score short free corridors near a velocity-led bearing in current axes."""
    c = BOUNDS
    stop = np.zeros(2)
    if o.last is None or o.sigma >= c.confidence_limit_m:
        return stop, "low_confidence"
    if o.hits:
        # Live measurements during confirmation, still no learned residual.
        return stop, "confirming"
    confidence = 1 - o.sigma / c.confidence_limit_m
    aim = o.p + confidence * c.lead_s * o.velocity
    heading = np.arctan2(aim[1], aim[0])
    ranges = obs[:36] * old.v3.LIDAR_MAX
    points = old.v3.BEAM_DIRECTIONS * ranges[:, None]
    forward = DIRECTIONS @ points.T
    lateral = (
        DIRECTIONS[:, 0, None] * points[:, 1] - DIRECTIONS[:, 1, None] * points[:, 0]
    )
    blocked = (forward > 0) & (np.abs(lateral) < c.corridor_m) & (obs[:36] < 1)
    room = np.where(blocked, forward, c.lookahead_m).min(axis=1)
    clear = np.clip((room - c.brake_m) / (c.lookahead_m - c.brake_m), 0, 1)
    # A small signed preference follows transverse motion around ties.
    transverse = (o.p[0] * o.velocity[1] - o.p[1] * o.velocity[0]) / max(
        np.linalg.norm(o.p), 0.01
    )
    score = (
        np.cos(ANGLES - heading)
        + 0.75 * clear
        - 0.07 * np.abs(ANGLES)
        + 0.4 * transverse * ANGLES
    )
    angle = ANGLES[np.argmax(score)]
    yaw = np.clip(1.4 * angle, -c.yaw_rate, c.yaw_rate)
    cap = max(0.0, np.linalg.norm(o.p) - 1.0 - o.sigma)
    speed = min(
        cap,
        c.speed
        * confidence
        * clear[len(ANGLES) // 2]
        * max(0.0, 1 - abs(angle) / 0.85),
    )
    if o.age == 1:
        speed = 0.0
    return np.array([speed, yaw]), "advance" if speed else "orient"


class Refined(old.Controller):
    def __init__(self, policy):
        super().__init__(policy, "stop")

    def command(self):
        if not self.observer.recovering:
            return super().command()
        start = perf_counter_ns()
        candidate, intent = proposal(self.obs, self.observer)
        gate = perf_counter_ns()
        self.tracker.update(self.obs)
        self.tracker.allowance += self.observer.sigma
        # Same V3 emergency search and unresolved fallback, even at zero speed.
        command, d = old.v3.decide(
            self.obs, candidate, np.zeros(2), self.tracker, self.shield
        )
        sent = old.v3.encode(command)
        end = perf_counter_ns()
        return sent, dict(
            state=self.observer.state,
            recovery=True,
            intent=intent,
            residual_v=0.0,
            residual_w=0.0,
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


class RefinedEnv(old.VisibilityEnv):
    def __init__(self, task, scene, policy):
        super().__init__(task, scene, policy, "stop")

    def reset(self):
        self.tick = 0
        self.control = Refined(self.args[0])
        raw, info = self.task.reset(seed=self.scene["seed"])
        return info, self._sense(raw, info)
