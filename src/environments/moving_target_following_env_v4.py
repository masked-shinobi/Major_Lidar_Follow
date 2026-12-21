"""V4 boundary observations and configurable following reward."""

from dataclasses import dataclass, fields
import math
from numbers import Real

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from .moving_target_following_env import (
    DESIRED_DISTANCE,
    MAX_ANGULAR_VELOCITY,
    MAX_EPISODE_STEPS,
    MAX_LINEAR_VELOCITY,
    WORLD_HEIGHT,
    WORLD_WIDTH,
)
from .moving_target_following_env_v3 import MovingTargetFollowingEnvV3


BOUNDARY_SCALE = 10.0  # meters, fixed across worlds


@dataclass(frozen=True)
class V4RewardConfig:
    """Reward magnitudes are nonnegative; clearances and tolerance are in meters."""

    tracking_weight: float = 2.0
    tracking_decay: float = 2.0
    following_bonus: float = 1.0
    following_tolerance: float = 0.2
    heading_weight: float = 0.2
    linear_change_weight: float = 0.2
    angular_change_weight: float = 0.3
    obstacle_weight: float = 3.0
    obstacle_margin: float = 0.5
    boundary_weight: float = 2.0
    boundary_margin: float = 0.5
    physical_penalty: float = 50.0
    target_loss_penalty: float = 30.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, Real):
                raise ValueError(f"{field.name} must be a real number.")
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{field.name} must be finite and nonnegative.")
        if self.obstacle_margin == 0 or self.boundary_margin == 0:
            raise ValueError("Clearance margins must be positive.")

    def terms(self, info, delta_v, delta_w):
        """Calculate each V4 reward component from one completed transition."""
        error = abs(info["distance"] - DESIRED_DISTANCE)
        obstacle = info["obstacle_clearance"]
        boundary = info["boundary_clearance"]
        physical = info["collision"] or info["target_collision"] or info["boundary_violation"]
        return {
            "tracking": self.tracking_weight * math.exp(-self.tracking_decay * error),
            "following_bonus": self.following_bonus if error <= self.following_tolerance else 0.0,
            "heading": -self.heading_weight * abs(info["bearing"]),
            "linear_smoothness": -self.linear_change_weight * abs(delta_v),
            "angular_smoothness": -self.angular_change_weight * abs(delta_w),
            "obstacle_clearance": (
                0.0 if obstacle is None else
                -self.obstacle_weight * float(np.clip(1 - obstacle / self.obstacle_margin, 0, 1))
            ),
            "boundary_clearance": (
                -self.boundary_weight * float(np.clip(1 - boundary / self.boundary_margin, 0, 1))
            ),
            "physical_termination": -self.physical_penalty if physical else 0.0,
            "target_loss": -self.target_loss_penalty if info["target_lost"] else 0.0,
        }


def _reward_config(config):
    if config is None:
        return V4RewardConfig()
    if not isinstance(config, V4RewardConfig):
        raise TypeError("reward_config must be a V4RewardConfig.")
    return config


def _boundary_clearances(state, radius, world):
    """Return forward, left, back, right ray distances and signed minimum gap."""
    origin = np.asarray(world.get("offset") or [0.0, 0.0], dtype=float)
    dimensions = np.array([world.get("width", WORLD_WIDTH), world.get("height", WORLD_HEIGHT)])
    lower = origin + radius
    upper = origin + dimensions - radius
    position = state[:2]
    minimum_gap = float(min(np.min(position - lower), np.min(upper - position)))
    if minimum_gap < 0:
        return np.zeros(4), minimum_gap

    cosine, sine = math.cos(state[2]), math.sin(state[2])
    rays = np.array([[cosine, sine], [-sine, cosine], [-cosine, -sine], [sine, -cosine]])
    walls = np.where(rays > 0, upper, lower)
    hits = np.full_like(rays, np.inf)
    np.divide(walls - position, rays, out=hits, where=np.abs(rays) > 1e-12)
    return np.maximum(hits.min(axis=1), 0.0), minimum_gap


class _V4Task(gym.Wrapper):
    """Apply identical V4 features and reward to direct or mixed V3 episodes."""

    def __init__(self, env, reward_config):
        super().__init__(env)
        self.reward_config = reward_config
        low = np.concatenate((env.observation_space.low, np.array([0, 0, 0, 0, -1, -1], dtype=np.float32)))
        self.observation_space = spaces.Box(low, np.ones_like(low))
        self._command = (0.0, 0.0)

    @property
    def _active_v3(self):
        return self.env

    def _augment(self, observation, info):
        child = self._active_v3
        rays, minimum = _boundary_clearances(
            info["follower_state"], child.follower.radius, child.sim.config.get("world", {})
        )
        info = {**info, "boundary_clearances": rays, "boundary_clearance": minimum}
        v, w = self._command
        extra = np.array([
            *np.clip(rays / BOUNDARY_SCALE, 0, 1),
            2 * v / MAX_LINEAR_VELOCITY - 1,
            w / MAX_ANGULAR_VELOCITY,
        ], dtype=np.float32)
        return np.concatenate((observation, extra)), info

    def reset(self, *, seed=None, options=None):
        observation, info = super().reset(seed=seed, options=options)
        self._command = (0.0, 0.0)
        observation, info = self._augment(observation, info)
        info.pop("obstacle_penalty", None)
        return observation, info

    def step(self, action):
        observation, _, terminated, truncated, info = super().step(action)
        previous_v, previous_w = self._command
        v, w = info["commanded_linear_velocity"], info["commanded_angular_velocity"]
        self._command = (v, w)
        observation, info = self._augment(observation, info)
        terms = self.reward_config.terms(info, v - previous_v, w - previous_w)
        info.update(reward_terms=terms, obstacle_penalty=terms["obstacle_clearance"])
        return observation, sum(terms.values()), terminated, truncated, info


class MovingTargetFollowingEnvV4(_V4Task):
    """V3 dynamics with ground-truth localization and map boundary features.

    Four rays originate at the follower center and hit the footprint-adjusted
    rectangle. Distances are divided by 10 m and clipped to [0, 1]. A follower
    outside the rectangle receives four zeros and a negative signed gap.
    The final two features are the commands that produced the current state,
    normalized to [-1, 1]. Reset starts at the normalized stop action.
    """

    def __init__(
        self, world_path=None, render_mode=None, max_episode_steps=MAX_EPISODE_STEPS,
        reward_config=None,
    ):
        config = _reward_config(reward_config)
        child = MovingTargetFollowingEnvV3(world_path, render_mode, max_episode_steps)
        try:
            super().__init__(child, config)
        except BaseException:
            child.close()
            raise
