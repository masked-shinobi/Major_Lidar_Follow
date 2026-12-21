"""Mixed-world V4 integration and single-simulator lifecycle tests."""

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env as gym_check_env
from stable_baselines3.common.env_checker import check_env as sb3_check_env
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv

from src.environments import mixed_world_following_env as base
from src.environments.mixed_world_following_env_v4 import MixedWorldFollowingEnvV4
from src.environments.moving_target_following_env_v4 import V4RewardConfig


STOP = [-1, 0]


@pytest.mark.parametrize(("probabilities", "world", "count"), [
    ((1, 0, 0), 5, 0), ((0, 1, 0), 6, 1), ((0, 0, 1), 7, 3),
])
def test_world_selection_and_accounting(probabilities, world, count):
    with MixedWorldFollowingEnvV4(probabilities, max_episode_steps=2) as env:
        assert env.current_world_id is None
        observation, info = env.reset(seed=42)
        assert info["world_id"] == world and info["obstacle_count"] == count
        assert env.observation_space.contains(observation)
        first = env.step(STOP)
        second = env.step(STOP)
        assert first[4]["world_id"] == second[4]["world_id"] == world
        assert second[2:4] == (False, True)
        accounting = env.get_accounting()
        assert env.total_transitions == accounting["transitions"][world] == 2
        assert accounting["finished_episodes"][world] == accounting["truncated_episodes"][world] == 1
        env.reset()
        env.close()
        env.close()
        assert env.get_accounting()["interrupted_episodes"][world] == 1


def test_world_switches_and_failed_reset_cleanup(monkeypatch):
    live = set()
    fail = False

    class TrackedV3(base.MovingTargetFollowingEnvV3):
        def __init__(self, **kwargs):
            assert not live
            super().__init__(**kwargs)
            live.add(self)

        def reset(self, **kwargs):
            if fail:
                raise RuntimeError("injected child reset failure")
            return super().reset(**kwargs)

        def close(self):
            super().close()
            live.discard(self)

    monkeypatch.setattr(base, "MovingTargetFollowingEnvV3", TrackedV3)
    with MixedWorldFollowingEnvV4() as env:
        first = [env.reset(seed=42 if index == 0 else None)[1]["world_id"] for index in range(8)]
        assert set(first) == {5, 6, 7}
        second = [env.reset(seed=42 if index == 0 else None)[1]["world_id"] for index in range(8)]
        assert first == second and len(live) == 1
        fail = True
        with pytest.raises(RuntimeError, match="injected"):
            env.reset()
        assert not live and env.current_world_id is None
        assert sum(env.get_accounting()["successful_resets"].values()) == 16
        with pytest.raises(RuntimeError, match="Call reset"):
            env.step(STOP)
        fail = False
        env.reset(seed=42)
        assert len(live) == 1
    assert not live


@pytest.mark.parametrize("terminate", [False, True])
def test_monitor_vecenv_final_observation_and_config(terminate):
    env = MixedWorldFollowingEnvV4(max_episode_steps=1,
                                  reward_config=V4RewardConfig(physical_penalty=63))
    vec = DummyVecEnv([lambda: Monitor(env, info_keywords=("world_id",))])
    try:
        for seed in range(50):
            rng = np.random.default_rng(seed)
            first = rng.choice([5, 6, 7], p=[1 / 3] * 3)
            rng.integers(0, 2**32)
            second = rng.choice([5, 6, 7], p=[1 / 3] * 3)
            if first != second:
                break
        else:
            pytest.fail("No seed produced a world switch in the test range.")
        vec.seed(seed)
        initial = vec.reset()
        old_world = vec.reset_infos[0]["world_id"]
        action = [0, 0.5]
        if terminate:
            env.env._child.follower.set_state([0.2, 2, np.pi])
        obs, reward, done, infos = vec.step(np.array([action], dtype=np.float32))
        info = infos[0]
        assert initial.shape == obs.shape == (1, 48)
        assert done.tolist() == [True] and info["TimeLimit.truncated"] is (not terminate)
        assert info["episode"]["world_id"] == info["world_id"] == old_world
        assert old_world == first and vec.reset_infos[0]["world_id"] == second
        np.testing.assert_array_equal(info["terminal_observation"][-2:], action)
        np.testing.assert_array_equal(obs[0, -2:], STOP)
        assert info["reward_terms"]["physical_termination"] == (-63 if terminate else 0)
        assert reward[0] == pytest.approx(sum(info["reward_terms"].values()))
    finally:
        vec.close()


@pytest.mark.parametrize("checker", [gym_check_env, sb3_check_env])
def test_environment_checkers(checker):
    with MixedWorldFollowingEnvV4() as env:
        checker(env, skip_render_check=True)
