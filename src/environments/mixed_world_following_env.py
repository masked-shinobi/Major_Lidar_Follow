"""Episode-level world selection for the unchanged V3 following task."""

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from .moving_target_following_env import MAX_EPISODE_STEPS
from .moving_target_following_env_v2 import DEFAULT_WORLD as WORLD_05, LIDAR_BEAMS
from .moving_target_following_env_v3 import DEFAULT_WORLD as WORLD_06, MovingTargetFollowingEnvV3


WORLD_PATHS = {
    5: WORLD_05,
    6: WORLD_06,
    7: WORLD_06.with_name("07_multiple_static_obstacles.yaml"),
}


class MixedWorldFollowingEnv(gym.Env):
    """Own at most one V3 simulator, opened lazily on reset.

    An explicit reset seed restarts the wrapper RNG. Each reset draws a
    world, then draws a child seed uniformly from [0, 2**32) using that
    same RNG. Resets with seed=None continue the stream. The child receives
    the derived seed and the original options via its normal reset API.

    A failed child reset leaves no playable episode. A child cleanup
    failure closes the wrapper to prevent creating a second simulator.
    """

    metadata = MovingTargetFollowingEnvV3.metadata.copy()

    def __init__(
        self,
        world_probabilities=(1 / 3, 1 / 3, 1 / 3),
        render_mode=None,
        max_episode_steps=MAX_EPISODE_STEPS,
    ):
        super().__init__()
        try:
            probabilities = np.asarray(world_probabilities)
            if np.iscomplexobj(probabilities):
                raise ValueError("Complex probabilities are unsupported.")
            probabilities = probabilities.astype(np.float64)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError("world_probabilities must contain three real numbers.") from error
        if probabilities.shape != (3,):
            raise ValueError("world_probabilities must contain exactly three values.")
        if not np.isfinite(probabilities).all() or np.any(probabilities < 0):
            raise ValueError("world_probabilities must be finite and nonnegative.")
        if np.any(probabilities > 1.0 + 1e-7):
            raise ValueError("world_probabilities must sum to one.")
        total = probabilities.sum()
        if not np.isclose(total, 1.0, rtol=0.0, atol=1e-7):
            raise ValueError("world_probabilities must sum to one.")
        if render_mode not in (None, "human"):
            raise ValueError("Unsupported render mode.")
        if int(max_episode_steps) <= 0:
            raise ValueError("max_episode_steps must be positive.")

        self._probabilities = probabilities / total
        self.render_mode = render_mode
        self.max_episode_steps = int(max_episode_steps)
        low = np.full(42, -1.0, dtype=np.float32)
        low[:LIDAR_BEAMS] = 0.0
        low[40] = 0.0
        self.observation_space = spaces.Box(low, np.ones_like(low))
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

        self._child = None
        self._world_id = None
        self._episode_active = False
        self._closed = False
        self._counts = {
            name: dict.fromkeys(WORLD_PATHS, 0)
            for name in (
                "successful_resets", "finished_episodes", "terminated_episodes",
                "truncated_episodes", "interrupted_episodes", "transitions",
            )
        }

    @property
    def current_world_id(self):
        """World with a loaded child, including after an episode finishes."""
        return self._world_id

    @property
    def total_transitions(self):
        """Number of successful step calls across all worlds."""
        return sum(self._counts["transitions"].values())

    def get_accounting(self):
        """Return independent per-world count dictionaries and scalar totals.

        A successful reset starts an episode. A terminal or truncated step
        finishes it. Reset or close before either marks it interrupted.
        Only steps that return a transition contribute to transition counts.
        """
        return {
            **{name: counts.copy() for name, counts in self._counts.items()},
            "current_world_id": self.current_world_id,
            "total_transitions": self.total_transitions,
        }

    def _interrupt_episode(self):
        if self._episode_active:
            self._counts["interrupted_episodes"][self._world_id] += 1
            self._episode_active = False

    def _close_child(self):
        if self._child is not None:
            try:
                self._child.close()
            except BaseException:
                self._closed = True
                raise
            finally:
                self._child = None
                self._world_id = None

    def reset(self, *, seed=None, options=None):
        if self._closed:
            raise RuntimeError("Environment is closed.")
        super().reset(seed=seed)
        world_id = int(self.np_random.choice(tuple(WORLD_PATHS), p=self._probabilities))
        child_seed = int(self.np_random.integers(0, 2**32))
        self._interrupt_episode()

        try:
            if self._world_id != world_id:
                self._close_child()
                self._child = MovingTargetFollowingEnvV3(
                    world_path=WORLD_PATHS[world_id],
                    render_mode=self.render_mode,
                    max_episode_steps=self.max_episode_steps,
                )
                self._world_id = world_id
            observation, info = self._child.reset(seed=child_seed, options=options)
        except BaseException:
            self._close_child()
            raise

        self._counts["successful_resets"][world_id] += 1
        self._episode_active = True
        return observation, {**info, "world_id": world_id}

    def step(self, action):
        if self._closed:
            raise RuntimeError("Environment is closed.")
        if not self._episode_active:
            raise RuntimeError("Call reset() before stepping the environment.")

        world_id = self._world_id
        observation, reward, terminated, truncated, info = self._child.step(action)
        self._counts["transitions"][world_id] += 1
        if terminated or truncated:
            self._counts["finished_episodes"][world_id] += 1
            self._counts["terminated_episodes"][world_id] += int(terminated)
            self._counts["truncated_episodes"][world_id] += int(truncated)
            self._episode_active = False
        return observation, reward, terminated, truncated, {**info, "world_id": world_id}

    def render(self):
        if self._child is not None:
            return self._child.render()
        return None

    def close(self):
        if not self._closed:
            self._interrupt_episode()
            self._closed = True
            self._close_child()
