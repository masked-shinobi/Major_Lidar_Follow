"""Sequential integration tests for mixed-world episode selection."""

from pathlib import Path

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env as gym_check_env
from stable_baselines3 import SAC
from stable_baselines3.common.env_checker import check_env as sb3_check_env
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv

from src.environments import mixed_world_following_env as mixed
from src.environments.moving_target_following_env_v3 import MovingTargetFollowingEnvV3


ROOT = Path(__file__).resolve().parents[1]
RECOVERY = ROOT / "models/sac_v3_20261219_115808_583238/single.zip"
STOP = np.array([-1.0, 0.0], dtype=np.float32)
FORWARD = np.array([1.0, 0.0], dtype=np.float32)
WORLDS = (5, 6, 7)


def world_probabilities(world):
    return tuple(float(candidate == world) for candidate in WORLDS)


def draws(seed, count):
    rng = np.random.default_rng(seed)
    return [
        (int(rng.choice(WORLDS, p=[1 / 3] * 3)), int(rng.integers(0, 2**32)))
        for _ in range(count)
    ]


def compare_info(actual, expected, world):
    assert actual["world_id"] == world
    assert type(actual["world_id"]) is int
    assert actual.keys() == expected.keys() | {"world_id"}
    for key, value in expected.items():
        if isinstance(value, np.ndarray):
            np.testing.assert_array_equal(actual[key], value)
        else:
            assert actual[key] == value


def test_constructor_opens_no_simulator(monkeypatch):
    def forbidden(**kwargs):
        pytest.fail("Constructor opened a V3 child")

    monkeypatch.setattr(mixed, "MovingTargetFollowingEnvV3", forbidden)
    env = mixed.MixedWorldFollowingEnv()
    try:
        assert env.current_world_id is None
        assert env.total_transitions == 0
        assert env.render() is None
        with pytest.raises(RuntimeError, match="Call reset"):
            env.step(STOP)
    finally:
        env.close()
        env.close()
    for call in (env.reset, lambda: env.step(STOP)):
        with pytest.raises(RuntimeError, match="closed"):
            call()


@pytest.mark.parametrize("probabilities", [(1 / 3,) * 3, (0.1, 0.3, 0.6), np.array([0.1, 0.2, 0.7], dtype=np.float32)])
def test_valid_probabilities(probabilities):
    env = mixed.MixedWorldFollowingEnv(probabilities)
    env.close()


@pytest.mark.parametrize("probabilities", [(), (0.5, 0.5), (0.25,) * 4, [[0, 1, 0]]])
def test_probability_shape_rejected(probabilities):
    with pytest.raises(ValueError, match="exactly three"):
        mixed.MixedWorldFollowingEnv(probabilities)


@pytest.mark.parametrize(
    ("probabilities", "message"),
    [
        ((-0.1, 0.1, 1), "nonnegative"),
        ((float("nan"), 0, 1), "finite"),
        ((0, float("inf"), 0), "finite"),
        ((0.1, 0.2, 0.3), "sum to one"),
        ((1, 1, 0), "sum to one"),
        ((0, 0, 0), "sum to one"),
        (("bad", 0, 1), "real numbers"),
        (np.array([1 + 1j, 0, 0]), "real numbers"),
        ((1e308, 1e308, 1e308), "sum to one"),
    ],
)
def test_invalid_probabilities(probabilities, message):
    with pytest.raises(ValueError, match=message):
        mixed.MixedWorldFollowingEnv(probabilities)


@pytest.mark.parametrize(("world", "obstacles"), [(5, 0), (6, 1), (7, 3)])
def test_one_hot_world_and_spaces(world, obstacles):
    direct = MovingTargetFollowingEnvV3(mixed.WORLD_PATHS[world])
    try:
        observation_space = direct.observation_space
        action_space = direct.action_space
    finally:
        direct.close()

    with mixed.MixedWorldFollowingEnv(world_probabilities(world)) as env:
        observation, info = env.reset(seed=42)
        assert env.observation_space == observation_space
        assert env.action_space == action_space
        assert observation.shape == (42,) and observation.dtype == np.float32
        assert env.action_space.shape == (2,) and env.action_space.dtype == np.float32
        assert env.observation_space.contains(observation)
        assert info["world_id"] == env.current_world_id == world
        assert info["obstacle_count"] == obstacles
        child = env._child
        for seed in (None, 7):
            assert env.reset(seed=seed)[1]["world_id"] == world
            assert env._child is child


def test_seeded_sequence_cleanup_and_child_seeds(monkeypatch):
    resets = []
    live = set()

    class TrackedV3(MovingTargetFollowingEnvV3):
        def __init__(self, **kwargs):
            assert not live, "Previous simulator still live"
            super().__init__(**kwargs)
            live.add(self)

        def reset(self, *, seed=None, options=None):
            result = super().reset(seed=seed, options=options)
            resets.append((int(self.world_path.name[:2]), seed, options))
            return result

        def close(self):
            super().close()
            live.discard(self)

    monkeypatch.setattr(mixed, "MovingTargetFollowingEnvV3", TrackedV3)
    expected = draws(42, 9)
    assert {world for world, _ in expected} == set(WORLDS)
    options = {"audit": True}
    with mixed.MixedWorldFollowingEnv() as env:
        for _ in range(2):
            actual = [
                env.reset(seed=42 if index == 0 else None, options=options)[1]["world_id"]
                for index in range(9)
            ]
            assert actual == [world for world, _ in expected]
            assert len(live) == 1
    assert not live
    assert resets == [(world, seed, options) for world, seed in expected] * 2


@pytest.mark.parametrize(
    ("world", "horizon", "actions", "expected_end"),
    [
        (7, 150, [STOP, [0.4, 0.2], [0.8, -0.5]], (False, False)),
        (6, 150, [FORWARD] * 10, (True, False)),
        (5, 2, [STOP, STOP], (False, True)),
    ],
)
def test_direct_v3_parity(world, horizon, actions, expected_end):
    wrapper_seed = 17
    rng = np.random.default_rng(wrapper_seed)
    assert rng.choice(WORLDS, p=world_probabilities(world)) == world
    child_seed = int(rng.integers(0, 2**32))
    direct = MovingTargetFollowingEnvV3(mixed.WORLD_PATHS[world], max_episode_steps=horizon)
    try:
        initial_obs, initial_info = direct.reset(seed=child_seed)
        records = []
        for action in actions:
            result = direct.step(action)
            records.append(result)
            if result[2] or result[3]:
                break
        assert records[-1][2:4] == expected_end
    finally:
        direct.close()

    with mixed.MixedWorldFollowingEnv(world_probabilities(world), max_episode_steps=horizon) as env:
        observation, info = env.reset(seed=wrapper_seed)
        np.testing.assert_array_equal(observation, initial_obs)
        compare_info(info, initial_info, world)
        for action, expected in zip(actions, records):
            actual = env.step(action)
            np.testing.assert_array_equal(actual[0], expected[0])
            assert actual[1:4] == expected[1:4]
            compare_info(actual[4], expected[4], world)
        assert env.total_transitions == len(records)
        counts = env.get_accounting()
        assert counts["successful_resets"][world] == 1
        assert counts["transitions"][world] == len(records)
        assert counts["finished_episodes"][world] == int(any(expected_end))
        assert counts["terminated_episodes"][world] == int(expected_end[0])
        assert counts["truncated_episodes"][world] == int(expected_end[1])
        if any(expected_end):
            with pytest.raises(RuntimeError, match="Call reset"):
                env.step(STOP)


def test_interrupted_episodes_and_independent_snapshots():
    env = mixed.MixedWorldFollowingEnv(world_probabilities(6), max_episode_steps=2)
    try:
        env.reset(seed=1)
        env.step(STOP)
        env.reset()
        env.step(STOP)
        env.step(STOP)
        env.reset()
        snapshot = env.get_accounting()
        assert snapshot["successful_resets"] == {5: 0, 6: 3, 7: 0}
        assert snapshot["finished_episodes"][6] == snapshot["truncated_episodes"][6] == 1
        assert snapshot["terminated_episodes"][6] == 0
        assert snapshot["interrupted_episodes"][6] == 1
        assert snapshot["transitions"][6] == snapshot["total_transitions"] == 3
        snapshot["successful_resets"][6] = -1
        assert env.get_accounting()["successful_resets"][6] == 3
    finally:
        env.close()
        env.close()
    assert env.current_world_id is None
    assert env.get_accounting()["interrupted_episodes"][6] == 2


@pytest.mark.parametrize("termination", [False, True])
def test_monitor_and_dummy_vec_env_autoreset(monkeypatch, termination):
    final = []

    class CapturingV3(MovingTargetFollowingEnvV3):
        def step(self, action):
            result = super().step(action)
            final.append(result[0].copy())
            return result

    monkeypatch.setattr(mixed, "MovingTargetFollowingEnvV3", CapturingV3)
    seed = next(i for i in range(50) if draws(i, 2)[0][0] != draws(i, 2)[1][0])
    old, new = [world for world, _ in draws(seed, 2)]
    env = mixed.MixedWorldFollowingEnv(max_episode_steps=1)
    monitor = Monitor(env, info_keywords=("world_id",))
    vec = DummyVecEnv([lambda: monitor])
    try:
        vec.seed(seed)
        vec.reset()
        assert vec.reset_infos[0]["world_id"] == old
        action = STOP
        if termination:
            env._child.follower.set_state([0.2, 2, np.pi])
            action = FORWARD
        obs, _, dones, infos = vec.step(action[None, :])
        info = infos[0]
        assert dones.tolist() == [True]
        assert info["world_id"] == info["episode"]["world_id"] == old
        assert info["episode"]["l"] == 1
        assert info["TimeLimit.truncated"] is (not termination)
        assert info["termination_reason"] == ("boundary_violation" if termination else "time_limit")
        np.testing.assert_array_equal(info["terminal_observation"], final[0])
        assert not np.array_equal(obs[0], final[0])
        assert len(final) == 1
        assert vec.reset_infos[0]["world_id"] == env.current_world_id == new
        assert vec.reset_infos[0]["step_count"] == 0
        assert env._child.sim.time == 0
        counts = env.get_accounting()
        assert counts["finished_episodes"][old] == counts["transitions"][old] == 1
        assert counts["terminated_episodes"][old] == int(termination)
        assert counts["truncated_episodes"][old] == int(not termination)
        assert counts["successful_resets"][old] == counts["successful_resets"][new] == 1
        assert counts["interrupted_episodes"][old] == 0
    finally:
        vec.close()
    assert env.get_accounting()["interrupted_episodes"][new] == 1


@pytest.mark.parametrize("checker", [gym_check_env, sb3_check_env])
def test_environment_checker(checker):
    with mixed.MixedWorldFollowingEnv() as env:
        checker(env, skip_render_check=True)


def test_recovery_checkpoint_inference():
    model = SAC.load(RECOVERY, device="cpu")
    with mixed.MixedWorldFollowingEnv(world_probabilities(7)) as env:
        model.set_env(env, force_reset=True)
        assert model.num_timesteps == 49152
        assert model.observation_space == env.observation_space
        assert model.action_space == env.action_space
        vec = model.get_env()
        try:
            vec.seed(42)
            observation = vec.reset()
            for _ in range(5):
                action, _ = model.predict(observation, deterministic=True)
                assert np.isfinite(action).all() and env.action_space.contains(action[0])
                observation, reward, done, info = vec.step(action)
                assert np.isfinite(reward).all()
                assert done.tolist() == [False]
                assert info[0]["world_id"] == 7
            assert env.total_transitions == 5
            assert model.num_timesteps == 49152
        finally:
            vec.close()


@pytest.mark.parametrize("failure", ["construct", "reset", "reuse_reset"])
def test_exception_safe_cleanup(monkeypatch, failure):
    live = set()
    fail = False

    class FailingV3(MovingTargetFollowingEnvV3):
        def __init__(self, **kwargs):
            assert not live
            if fail and failure == "construct":
                raise RuntimeError("injected constructor failure")
            super().__init__(**kwargs)
            live.add(self)

        def reset(self, **kwargs):
            if fail:
                raise RuntimeError("injected reset failure")
            return super().reset(**kwargs)

        def close(self):
            super().close()
            live.discard(self)

    monkeypatch.setattr(mixed, "MovingTargetFollowingEnvV3", FailingV3)
    seed = next(i for i in range(50) if draws(i, 2)[0][0] != draws(i, 2)[1][0])
    with mixed.MixedWorldFollowingEnv() as env:
        world = env.reset(seed=seed)[1]["world_id"]
        fail = True
        kwargs = {"seed": seed} if failure == "reuse_reset" else {}
        with pytest.raises(RuntimeError, match="injected"):
            env.reset(**kwargs)
        assert not live and env.current_world_id is None
        counts = env.get_accounting()
        assert sum(counts["successful_resets"].values()) == 1
        assert counts["interrupted_episodes"][world] == 1
        with pytest.raises(RuntimeError, match="Call reset"):
            env.step(STOP)
        fail = False
        assert env.reset(seed=seed)[1]["world_id"] == world
        assert len(live) == 1
    assert not live
