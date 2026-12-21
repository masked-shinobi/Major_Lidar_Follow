"""Moving-target following with live IR-SIM LiDAR and measured motion."""

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from .moving_target_following_env import (
    DEFAULT_WORLD as V1_WORLD,
    DISTANCE_SCALE,
    MAX_ANGULAR_VELOCITY,
    MAX_EPISODE_STEPS,
    MAX_LINEAR_VELOCITY,
    TARGET_ANGULAR_VELOCITY,
    TARGET_LINEAR_VELOCITY,
    WORLD_HEIGHT,
    WORLD_WIDTH,
    MovingTargetFollowingEnv,
    calculate_reward,
    decode_action,
    wrap_angle,
)


DEFAULT_WORLD = V1_WORLD.with_name("05_moving_target_lidar.yaml")
DT = 0.1
LIDAR_BEAMS = 36
LIDAR_MIN = 0.05
LIDAR_MAX = 6.0
TARGET_LOSS_DISTANCE = 6.0
RELATIVE_VELOCITY_SCALE = MAX_LINEAR_VELOCITY + TARGET_LINEAR_VELOCITY
WORLD_SIZE = np.array([WORLD_WIDTH, WORLD_HEIGHT])


class MovingTargetFollowingEnvV2(MovingTargetFollowingEnv):
    """Use ground-truth target kinematics alongside live LiDAR.

    Target loss uses center distance as a proxy for visibility. Occlusion
    and sensor-based target identification are outside this lesson.
    """

    def __init__(
        self, world_path=None, render_mode=None, max_episode_steps=MAX_EPISODE_STEPS
    ):
        super().__init__(world_path or DEFAULT_WORLD, render_mode, max_episode_steps)
        low = np.full(42, -1.0, dtype=np.float32)
        low[:LIDAR_BEAMS] = 0.0
        low[40] = 0.0
        self.observation_space = spaces.Box(low, np.ones_like(low))

    def _refresh_robot_references(self):
        super()._refresh_robot_references()
        if self.sim.step_time != DT:
            raise ValueError("Environment V2 requires a 0.1 s simulator timestep.")
        lidar = self.follower.lidar
        if lidar is None or (lidar.number, lidar.range_min, lidar.range_max) != (
            LIDAR_BEAMS, LIDAR_MIN, LIDAR_MAX
        ):
            raise ValueError("Follower requires a 36-beam LiDAR with range [0.05, 6.0] m.")

    def _read_lidar_ranges(self):
        scan = self.follower.get_lidar_scan()
        if not isinstance(scan, dict) or not {"ranges", "valid"} <= scan.keys():
            raise RuntimeError("Malformed IR-SIM LiDAR scan.")
        ranges = np.asarray(scan["ranges"])
        valid = np.asarray(scan["valid"])
        if (
            ranges.shape != (LIDAR_BEAMS,)
            or ranges.dtype.kind not in "fiu"
            or valid.shape != ranges.shape
            or valid.dtype.kind != "b"
        ):
            raise RuntimeError("Malformed IR-SIM LiDAR range or validity array.")
        # Direct scans encode misses at range_max and blind-zone hits at
        # range_min. Both are finite and marked invalid by the sensor.
        if (
            not np.isfinite(ranges).all()
            or np.any((ranges < LIDAR_MIN) | (ranges > LIDAR_MAX))
            or np.any(~valid & (ranges != LIDAR_MIN) & (ranges != LIDAR_MAX))
        ):
            raise RuntimeError("Invalid range data in direct IR-SIM LiDAR scan.")
        return ranges.copy()

    @staticmethod
    def _outside_world(state, radius):
        position = state[:2]
        return bool(np.any(position < radius) or np.any(position > WORLD_SIZE - radius))

    def _observe(self, previous_states=None):
        info = super()._get_info()
        follower = info["follower_state"]
        target = info["target_state"]
        cosine, sine = np.cos(follower[2]), np.sin(follower[2])
        rotation = np.array([[cosine, sine], [-sine, cosine]])
        relative_position = rotation @ (target[:2] - follower[:2])
        relative_velocity = np.zeros(2)
        linear = angular = 0.0
        if previous_states is not None:
            previous_follower, previous_target = previous_states
            follower_velocity = (follower[:2] - previous_follower[:2]) / DT
            target_velocity = (target[:2] - previous_target[:2]) / DT
            relative_velocity = rotation @ (target_velocity - follower_velocity)
            # IR-SIM's differential Euler step translates along the old heading.
            heading = previous_follower[2]
            linear = float(follower_velocity @ [np.cos(heading), np.sin(heading)])
            angular = wrap_angle(follower[2] - heading) / DT

        ranges = self._read_lidar_ranges()
        follower_boundary = self._outside_world(follower, self.follower.radius)
        target_boundary = self._outside_world(target, self.target.radius)
        info.update(
            lidar_ranges=ranges,
            follower_boundary_violation=follower_boundary,
            target_boundary_violation=target_boundary,
            boundary_violation=follower_boundary or target_boundary,
            target_lost=info["distance"] > TARGET_LOSS_DISTANCE,
            # Public scans do not identify which body produced each return.
            obstacle_clearance=None,
            relative_position=relative_position,
            relative_velocity=relative_velocity,
            measured_linear_velocity=linear,
            measured_angular_velocity=angular,
            termination_reason=None,
        )
        observation = np.concatenate((
            ranges / LIDAR_MAX,
            relative_position / DISTANCE_SCALE,
            relative_velocity / RELATIVE_VELOCITY_SCALE,
            [linear / MAX_LINEAR_VELOCITY, angular / MAX_ANGULAR_VELOCITY],
        ))
        observation = np.clip(
            observation, self.observation_space.low, self.observation_space.high
        ).astype(np.float32)
        return observation, info

    def reset(self, *, seed=None, options=None):
        if self._closed:
            raise RuntimeError("Environment is closed.")
        gym.Env.reset(self, seed=seed)
        self._needs_reset = True
        if seed is not None:
            self.sim.set_random_seed(seed, reload=False)
        # IR-SIM reset refreshes geometry and sensors without ticking the clock.
        self.sim.reset(random=False)
        self._refresh_robot_references()
        self.step_count = self.following_steps = 0
        self.previous_linear_velocity = self.previous_angular_velocity = 0.0
        observation, info = self._observe()
        self._needs_reset = False
        self.render()
        return observation, info

    def step(self, action):
        """Advance one tick and apply boundary, collision, then loss precedence.

        All event flags remain available for simultaneous events. Boundary
        and collision share one physical-event penalty. Target loss adds its
        own penalty even on a physical terminal step.
        """
        if self._closed:
            raise RuntimeError("Environment is closed.")
        if self._needs_reset:
            raise RuntimeError("Call reset() before stepping the environment.")

        follower_action = decode_action(action)
        target_action = np.array([[TARGET_LINEAR_VELOCITY], [TARGET_ANGULAR_VELOCITY]])
        previous_states = self._read_states()
        # A failed simulator update or sensor read requires a fresh reset.
        self._needs_reset = True
        self.sim.step(
            action=[follower_action, target_action],
            action_id=[self.follower_id, self.target_id],
        )
        self.step_count += 1
        observation, info = self._observe(previous_states)

        linear, angular = map(float, follower_action[:, 0])
        collision = info["collision"] or info["target_collision"]
        boundary = info["boundary_violation"]
        target_lost = info["target_lost"]
        reward = calculate_reward(
            distance=info["distance"],
            bearing=info["bearing"],
            velocity_change=linear - self.previous_linear_velocity,
            angular_change=angular - self.previous_angular_velocity,
            collision=boundary or collision,
            target_lost=target_lost,
        )
        self.previous_linear_velocity = linear
        self.previous_angular_velocity = angular
        self.following_steps += int(info["following"])
        info.update(
            following_ratio=self.following_steps / self.step_count,
            commanded_linear_velocity=linear,
            commanded_angular_velocity=angular,
        )

        terminated = boundary or collision or target_lost
        truncated = not terminated and self.step_count >= self.max_episode_steps
        if boundary:
            info["termination_reason"] = "boundary_violation"
        elif collision:
            info["termination_reason"] = "collision"
        elif target_lost:
            info["termination_reason"] = "target_lost"
        elif truncated:
            info["termination_reason"] = "time_limit"
        self._needs_reset = terminated or truncated
        self.render()
        return observation, reward, terminated, truncated, info
