"""Episode-level mixing over the three existing worlds with the V4 task."""

from .mixed_world_following_env import MixedWorldFollowingEnv
from .moving_target_following_env import MAX_EPISODE_STEPS
from .moving_target_following_env_v4 import _V4Task, _reward_config


class MixedWorldFollowingEnvV4(_V4Task):
    """Reuse V3 world selection, simulator ownership, and episode accounting."""

    def __init__(
        self, world_probabilities=(1 / 3, 1 / 3, 1 / 3), render_mode=None,
        max_episode_steps=MAX_EPISODE_STEPS, reward_config=None,
    ):
        config = _reward_config(reward_config)
        super().__init__(MixedWorldFollowingEnv(
            world_probabilities, render_mode, max_episode_steps
        ), config)

    @property
    def _active_v3(self):
        return self.env._child

    @property
    def current_world_id(self):
        return self.env.current_world_id

    @property
    def total_transitions(self):
        return self.env.total_transitions

    def get_accounting(self):
        """Return the mixed-world environment's independent count snapshot."""
        return self.env.get_accounting()
