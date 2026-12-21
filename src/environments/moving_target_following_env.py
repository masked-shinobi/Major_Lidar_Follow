
"""Initial IR-SIM Gymnasium environment for moving-target following."""

from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import irsim
import numpy as np


# ============================================================
# 1. PROJECT PATHS
# ============================================================

PROJECT_ROOT = Path(__file__).resolve().parents[2]

DEFAULT_WORLD = (
    PROJECT_ROOT
    / "simulations"
    / "2d"
    / "worlds"
    / "04_moving_target.yaml"
)


# ============================================================
# 2. EXISTING EXPERIMENTAL PARAMETERS
# ============================================================

WORLD_WIDTH = 10.0
WORLD_HEIGHT = 10.0

DISTANCE_SCALE = np.hypot(WORLD_WIDTH, WORLD_HEIGHT)

DESIRED_DISTANCE = 1.0
FOLLOWING_TOLERANCE = 0.2

MAX_LINEAR_VELOCITY = 0.6
MAX_ANGULAR_VELOCITY = 1.5

TARGET_LINEAR_VELOCITY = 0.25
TARGET_ANGULAR_VELOCITY = 0.2

MAX_EPISODE_STEPS = 150


# ============================================================
# 3. MATHEMATICAL UTILITIES
# ============================================================

def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""

    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def get_relative_target(follower_state, target_state):
    """Calculate target distance and relative bearing."""

    dx = target_state[0] - follower_state[0]
    dy = target_state[1] - follower_state[1]

    distance = float(np.hypot(dx, dy))

    absolute_bearing = np.arctan2(dy, dx)

    relative_bearing = wrap_angle(
        absolute_bearing - follower_state[2]
    )

    return distance, relative_bearing


def build_observation(distance, bearing):
    """Build the simplified three-feature observation."""

    normalized_distance = np.clip(
        distance / DISTANCE_SCALE,
        0.0,
        1.0,
    )

    return np.array(
        [
            normalized_distance,
            np.sin(bearing),
            np.cos(bearing),
        ],
        dtype=np.float32,
    )


def decode_action(action):
    """Convert normalized actions to physical velocities."""

    action = np.asarray(action, dtype=np.float64)

    if action.shape != (2,):
        raise ValueError(
            f"Expected action shape (2,), received {action.shape}"
        )

    if not np.all(np.isfinite(action)):
        raise ValueError("Action contains NaN or infinity.")

    action = np.clip(action, -1.0, 1.0)

    linear_velocity = (
        MAX_LINEAR_VELOCITY
        * (action[0] + 1.0)
        / 2.0
    )

    angular_velocity = (
        MAX_ANGULAR_VELOCITY * action[1]
    )

    return np.array(
        [
            [linear_velocity],
            [angular_velocity],
        ],
        dtype=np.float64,
    )


# ============================================================
# 4. ORIGINAL REWARD FORMULATION
# ============================================================

def calculate_reward(
    distance,
    bearing,
    obstacle_clearance=np.inf,
    velocity_change=0.0,
    angular_change=0.0,
    collision=False,
    target_lost=False,
):
    """Calculate reward using the original coefficients."""

    reward = (
        1.0 - abs(distance - DESIRED_DISTANCE)
        - 0.2 * abs(bearing)
        - 2.0 * max(0.0, 0.5 - obstacle_clearance)
        - 0.1 * abs(velocity_change)
        - 0.05 * abs(angular_change)
    )

    if collision:
        reward -= 20.0

    if target_lost:
        reward -= 10.0

    return float(reward)


# ============================================================
# 5. CLASSICAL BASELINE CONTROLLER
# ============================================================

def following_controller(distance, bearing):
    """Return the original proportional controller action."""

    distance_gain = 1.0
    heading_gain = 2.0

    linear_velocity = np.clip(
        distance_gain * (distance - DESIRED_DISTANCE),
        0.0,
        MAX_LINEAR_VELOCITY,
    )

    linear_velocity *= max(0.0, np.cos(bearing))

    angular_velocity = np.clip(
        heading_gain * bearing,
        -MAX_ANGULAR_VELOCITY,
        MAX_ANGULAR_VELOCITY,
    )

    # Convert physical commands back to normalized RL actions.
    normalized_linear = (
        2.0 * linear_velocity / MAX_LINEAR_VELOCITY - 1.0
    )

    normalized_angular = (
        angular_velocity / MAX_ANGULAR_VELOCITY
    )

    return np.array(
        [normalized_linear, normalized_angular],
        dtype=np.float32,
    )


# ============================================================
# 6. GYMNASIUM ENVIRONMENT
# ============================================================

class MovingTargetFollowingEnv(gym.Env):
    """Stage A: obstacle-free moving-target environment."""

    metadata = {
        "render_modes": ["human"],
        "render_fps": 10,
    }

    def __init__(
        self,
        world_path=None,
        render_mode=None,
        max_episode_steps=MAX_EPISODE_STEPS,
    ):
        super().__init__()

        if render_mode not in (None, "human"):
            raise ValueError("Unsupported render mode.")

        if max_episode_steps <= 0:
            raise ValueError(
                "max_episode_steps must be positive."
            )

        self.render_mode = render_mode
        self.max_episode_steps = int(max_episode_steps)

        self.world_path = Path(
            world_path or DEFAULT_WORLD
        ).resolve()

        if not self.world_path.is_file():
            raise FileNotFoundError(self.world_path)

        # Normalized continuous actions.
        self.action_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(2,),
            dtype=np.float32,
        )

        # Distance, sine of bearing, cosine of bearing.
        self.observation_space = spaces.Box(
            low=np.array(
                [0.0, -1.0, -1.0],
                dtype=np.float32,
            ),
            high=np.array(
                [1.0, 1.0, 1.0],
                dtype=np.float32,
            ),
            dtype=np.float32,
        )

        self.sim = irsim.make(
            str(self.world_path),
            headless=(render_mode is None),
            display=(render_mode == "human"),
        )

        self._closed = False
        self._needs_reset = True

        try:
            self._refresh_robot_references()
        except Exception:
            self.close()
            raise

        self.step_count = 0
        self.following_steps = 0

        self.previous_linear_velocity = 0.0
        self.previous_angular_velocity = 0.0

    # --------------------------------------------------------
    # Simulator utilities
    # --------------------------------------------------------

    def _refresh_robot_references(self):
        """Refresh robot references and actual object IDs."""

        if len(self.sim.robot_list) != 2:
            raise RuntimeError(
                "The initial world must contain exactly two robots."
            )

        self.follower = self.sim.robot_list[0]
        self.target = self.sim.robot_list[1]

        self.follower_id = self.follower.id
        self.target_id = self.target.id

    def _read_states(self):
        """Return independent robot state snapshots."""

        follower_state = np.asarray(
            self.follower.state,
            dtype=np.float64,
        ).flatten().copy()

        target_state = np.asarray(
            self.target.state,
            dtype=np.float64,
        ).flatten().copy()

        if follower_state.size < 3 or target_state.size < 3:
            raise RuntimeError("Invalid robot state dimensions.")

        if not (
            np.all(np.isfinite(follower_state))
            and np.all(np.isfinite(target_state))
        ):
            raise RuntimeError("Non-finite simulator state.")

        return follower_state, target_state

    def _get_observation(self):
        follower_state, target_state = self._read_states()

        distance, bearing = get_relative_target(
            follower_state,
            target_state,
        )

        return build_observation(distance, bearing)

    def _get_info(self):
        follower_state, target_state = self._read_states()

        distance, bearing = get_relative_target(
            follower_state,
            target_state,
        )

        following = bool(
            abs(distance - DESIRED_DISTANCE)
            <= FOLLOWING_TOLERANCE + 1e-9
        )

        return {
            "distance": distance,
            "bearing": bearing,
            "distance_error": abs(
                distance - DESIRED_DISTANCE
            ),
            "collision": bool(self.follower.collision),
            "target_collision": bool(self.target.collision),
            "following": following,
            "follower_state": follower_state,
            "target_state": target_state,
            "step_count": self.step_count,
            "following_ratio": (
                self.following_steps / self.step_count
                if self.step_count > 0
                else 0.0
            ),
        }

    # --------------------------------------------------------
    # Gymnasium reset
    # --------------------------------------------------------

    def reset(self, *, seed=None, options=None):
        """Restore the initial simulation and episode state."""

        if self._closed:
            raise RuntimeError("Environment is closed.")

        super().reset(seed=seed)

        if seed is not None:
            self.sim.set_random_seed(seed, reload=False)

        self.sim.reset(random=False)

        self._refresh_robot_references()

        self.step_count = 0
        self.following_steps = 0

        self.previous_linear_velocity = 0.0
        self.previous_angular_velocity = 0.0

        self._needs_reset = False

        observation = self._get_observation()
        info = self._get_info()

        if self.render_mode == "human":
            self.render()

        return observation, info

    # --------------------------------------------------------
    # Gymnasium step
    # --------------------------------------------------------

    def step(self, action):
        """Advance both robots by one simulator timestep."""

        if self._closed:
            raise RuntimeError("Environment is closed.")

        if self._needs_reset:
            raise RuntimeError(
                "Call reset() before stepping the environment."
            )

        follower_action = decode_action(action)

        target_action = np.array(
            [
                [TARGET_LINEAR_VELOCITY],
                [TARGET_ANGULAR_VELOCITY],
            ],
            dtype=np.float64,
        )

        self.sim.step(
            action=[
                follower_action,
                target_action,
            ],
            action_id=[
                self.follower_id,
                self.target_id,
            ],
        )

        self.step_count += 1

        observation = self._get_observation()
        info = self._get_info()

        linear_velocity = float(follower_action[0, 0])
        angular_velocity = float(follower_action[1, 0])

        velocity_change = (
            linear_velocity
            - self.previous_linear_velocity
        )

        angular_change = (
            angular_velocity
            - self.previous_angular_velocity
        )

        collision = info["collision"]

        reward = calculate_reward(
            distance=info["distance"],
            bearing=info["bearing"],
            obstacle_clearance=np.inf,
            velocity_change=velocity_change,
            angular_change=angular_change,
            collision=collision,
            target_lost=False,
        )

        self.previous_linear_velocity = linear_velocity
        self.previous_angular_velocity = angular_velocity

        if info["following"]:
            self.following_steps += 1

        info["following_ratio"] = (
            self.following_steps / self.step_count
        )

        info["commanded_linear_velocity"] = linear_velocity
        info["commanded_angular_velocity"] = angular_velocity

        terminated = bool(collision)

        truncated = bool(
            self.step_count >= self.max_episode_steps
        )

        info["termination_reason"] = (
            "collision"
            if terminated
            else "time_limit"
            if truncated
            else None
        )

        self._needs_reset = terminated or truncated

        if self.render_mode == "human":
            self.render()

        return (
            observation,
            reward,
            terminated,
            truncated,
            info,
        )

    # --------------------------------------------------------
    # Rendering and cleanup
    # --------------------------------------------------------

    def render(self):
        if not self._closed and self.render_mode == "human":
            self.sim.render(interval=0.01)

    def close(self):
        if not self._closed:
            try:
                self.sim.close(ending_time=0.0)
            finally:
                self._closed = True
