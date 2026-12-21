"""Deterministic target tracking and avoidance from the V2/V3 observation."""

from dataclasses import dataclass

import numpy as np

from src.environments.moving_target_following_env import (
    DESIRED_DISTANCE,
    DISTANCE_SCALE,
    MAX_ANGULAR_VELOCITY,
    MAX_LINEAR_VELOCITY,
)
from src.environments.moving_target_following_env_v2 import LIDAR_BEAMS, LIDAR_MAX


BEAM_ANGLES = np.linspace(-np.pi, np.pi, LIDAR_BEAMS)
BEAM_DIRECTIONS = np.column_stack((np.cos(BEAM_ANGLES), np.sin(BEAM_ANGLES)))


@dataclass(frozen=True)
class AvoidanceConfig:
    """Controller gains and distances in SI units, angles in radians."""

    desired_distance: float = DESIRED_DISTANCE
    distance_gain: float = 1.0
    heading_gain: float = 2.8
    angular_damping: float = 0.12
    corridor_half_width: float = 0.34
    stop_distance: float = 0.30
    slow_distance: float = 0.85
    lookahead: float = 0.76
    reaction_time: float = 0.20
    heading_samples: int = 36
    preferred_turn: int = -1  # Clockwise (-1) or counterclockwise (+1) on ties.

    def __post_init__(self):
        if self.heading_samples < 4 or self.heading_samples % 2:
            raise ValueError("heading_samples must be an even integer of at least four.")
        if self.preferred_turn not in (-1, 1):
            raise ValueError("preferred_turn must be -1 or 1.")
        if not 0 < self.stop_distance < self.slow_distance <= LIDAR_MAX:
            raise ValueError("Require 0 < stop_distance < slow_distance <= LiDAR maximum.")
        if not 0 < self.lookahead <= LIDAR_MAX or self.corridor_half_width <= 0:
            raise ValueError("Require positive corridor dimensions within LiDAR lookahead.")



def obstacle_aware_controller(observation, config=AvoidanceConfig()):
    """Return a normalized action using target attraction and LiDAR corridors.

    Test headings on both sides of the target bearing and choose the closest
    one that clears the lookahead corridor. If all are blocked, turn toward
    the heading with the longest corridor. Equal choices use preferred_turn.
    Forward speed uses the current heading corridor because IR-SIM translates
    along that heading before turning. Measured speed extends the stopping
    margin, and measured yaw rate damps steering.

    Treat all finite hits below maximum range as potentially obstructing,
    including target and blind-zone returns. The goal is a stand-off distance
    from the target, so filtering ambiguous hits is unnecessary. Sparse beams
    and finite lookahead limit the safety of this controller. It is stateless.
    """
    observation = np.asarray(observation, dtype=float)
    if observation.shape != (42,) or not np.isfinite(observation).all():
        raise ValueError("Expected a finite 42-feature observation.")
    normalized_ranges = observation[:LIDAR_BEAMS]
    if np.any((normalized_ranges < 0) | (normalized_ranges > 1)):
        raise ValueError("Expected normalized LiDAR ranges in [0, 1].")

    hit_mask = normalized_ranges < 1.0
    hits = BEAM_DIRECTIONS[hit_mask] * (LIDAR_MAX * normalized_ranges[hit_mask, None])
    target = observation[36:38] * DISTANCE_SCALE
    distance = np.linalg.norm(target)
    bearing = np.arctan2(target[1], target[0])
    linear = observation[40] * MAX_LINEAR_VELOCITY
    angular = observation[41] * MAX_ANGULAR_VELOCITY

    offsets = np.arange(1, config.heading_samples // 2 + 1) * (
        2 * np.pi / config.heading_samples
    )
    offsets *= config.preferred_turn
    offsets = np.r_[0, np.column_stack((offsets, -offsets)).ravel()]
    candidates = (bearing + offsets + np.pi) % (2 * np.pi) - np.pi
    headings = np.r_[candidates, 0.0]
    forward = np.column_stack((np.cos(headings), np.sin(headings)))
    lateral = np.column_stack((-forward[:, 1], forward[:, 0]))
    along = forward @ hits.T
    across = np.abs(lateral @ hits.T)
    in_corridor = (along > 0) & (across < config.corridor_half_width)
    clearance = np.min(np.where(in_corridor, along, LIDAR_MAX), axis=1, initial=LIDAR_MAX)
    safe = clearance[:-1] >= config.lookahead
    if safe.any():
        selected = int(np.flatnonzero(safe)[0])
    else:
        selected = int(np.argmax(clearance[:-1]))
    heading = candidates[selected]

    stop_distance = config.stop_distance + config.reaction_time * linear
    speed_scale = np.clip(
        (clearance[-1] - stop_distance) / (config.slow_distance - config.stop_distance),
        0.0,
        1.0,
    )
    speed = np.clip(config.distance_gain * (distance - config.desired_distance),
                    0.0, MAX_LINEAR_VELOCITY)
    speed *= speed_scale * max(0.0, np.cos(heading))
    if not safe.any():
        speed = 0.0
    turn = np.clip(config.heading_gain * heading - config.angular_damping * angular,
                   -MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY)
    return np.array(
        [2 * speed / MAX_LINEAR_VELOCITY - 1, turn / MAX_ANGULAR_VELOCITY],
        dtype=np.float32,
    )
