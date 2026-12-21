"""Residual action adapter for the 0.2 m follower in Worlds 05--07."""
from dataclasses import dataclass

import gymnasium as gym
import numpy as np

from src.agents.obstacle_aware_controller import (
    AvoidanceConfig, BEAM_DIRECTIONS, obstacle_aware_controller,
)
from .moving_target_following_env import (
    MAX_LINEAR_VELOCITY as V, MAX_ANGULAR_VELOCITY as W, decode_action,
)
from .moving_target_following_env_v2 import DT, LIDAR_MAX
from .moving_target_following_env_v4 import BOUNDARY_SCALE


@dataclass(frozen=True)
class ResidualConfig:
    linear: float = 0.10
    angular: float = 0.30
    shield: bool = True
    ticks: int = 3
    margin: float = 0.025
    radius: float = 0.20
    controller: AvoidanceConfig = AvoidanceConfig()

    def __post_init__(self):
        if not (0 < self.linear <= V and 0 < self.angular <= W
                and 0 <= self.margin < 1 and self.radius == 0.20
                and type(self.ticks) is int and 1 <= self.ticks <= 10
                and type(self.shield) is bool):
            raise ValueError("Invalid residual limits, footprint or shield configuration")


def encode(command):
    v, w = command
    return np.clip([2 * v / V - 1, w / W], -1, 1).astype(np.float32)


def rejection(obs, command, cfg):
    """Predict translate-then-turn motion at constant command.

    The diamond joining the four footprint-adjusted boundary rays lies inside
    the rectangle. A margin is reserved on each axis. Inflate static LiDAR
    returns by the controller stopping radius and half a tick of travel to
    cover between-sample motion. Sparse beams can miss surfaces and moving
    objects can enter the path. An immediate stop cannot prevent all impacts.
    """
    v, w = command
    if v <= 0:
        return ""
    angles = np.arange(cfg.ticks) * w * DT
    path = np.cumsum(np.column_stack((np.cos(angles), np.sin(angles))) * v * DT, axis=0)
    x, y = path.T
    f, l, b, r = np.maximum(obs[42:46] * BOUNDARY_SCALE - cfg.margin, 1e-9)
    if np.any(abs(x) / np.where(x >= 0, f, b) + abs(y) / np.where(y >= 0, l, r) >= 1):
        return "boundary"
    scan = obs[:36]
    hits = BEAM_DIRECTIONS[scan < 1] * (scan[scan < 1, None] * LIDAR_MAX)
    guard = max(cfg.radius + cfg.margin, cfg.controller.stop_distance) + v * DT / 2
    if np.any(np.linalg.norm(path[:, None, :] - hits, axis=2) <= guard):
        return "lidar"
    return ""


class HybridResidualEnv(gym.Wrapper):
    """Wrap direct or mixed V4. Last two features are normalized base actions.

    Commands and applied residuals in info use m/s and rad/s. Proposed
    residuals are normalized. Counts are per episode. V4 owns the simulator.
    """

    def __init__(self, env, config=ResidualConfig()):
        super().__init__(env)
        self.config = config
        self.observation_space = gym.spaces.Box(
            np.r_[env.observation_space.low, env.action_space.low],
            np.r_[env.observation_space.high, env.action_space.high], dtype=np.float32)
        self._obs = None

    def _augment(self, obs):
        self._base = obstacle_aware_controller(obs[:42], self.config.controller)
        self._obs = obs.copy()
        return np.concatenate((obs, self._base))

    def reset(self, *, seed=None, options=None):
        self._obs = None
        self.counts = dict(interventions=0, classical_fallbacks=0, emergency_stops=0)
        obs, info = self.env.reset(seed=seed, options=options)
        return self._augment(obs), {**info, **self.counts}

    def step(self, action):
        if self._obs is None:
            raise RuntimeError("Reset before stepping")
        a = np.asarray(action, dtype=float)
        if a.shape != (2,) or not np.all(np.abs(a) <= 1):
            raise ValueError("Expected two finite residuals in [-1, 1]")
        cfg = self.config
        base = decode_action(self._base).ravel()
        candidate = np.clip(base + a * [cfg.linear, cfg.angular], [0, -W], [V, W])
        sent = encode(candidate) if a.any() else self._base.copy()
        reason = rejection(self._obs, decode_action(sent).ravel(), cfg) if cfg.shield else ""
        fallback_reason = ""
        mode = "candidate"
        if reason:
            fallback_reason = rejection(self._obs, base, cfg)
            if fallback_reason:
                sent = encode((0, 0))
                mode = "emergency_stops"
            else:
                sent = self._base.copy()
                mode = "classical_fallbacks"
        self._obs = None
        obs, reward, term, trunc, info = self.env.step(sent)
        if reason:
            self.counts["interventions"] += 1
            self.counts[mode] += 1
        actual = np.array([info["commanded_linear_velocity"], info["commanded_angular_velocity"]])
        info.update(nominal_command=base, candidate_command=candidate, executed_command=actual,
                    proposed_residual=a.copy(), applied_residual=actual-base,
                    intervention=bool(reason), intervention_reason=reason,
                    nominal_rejection=fallback_reason, mode=mode, **self.counts)
        result = self._augment(obs)
        if term or trunc:
            self._obs = None
        return result, reward, term, trunc, info

    @property
    def total_transitions(self):
        return self.env.total_transitions

    def get_accounting(self):
        return self.env.get_accounting()

    def close(self):
        self._obs = None
        super().close()
