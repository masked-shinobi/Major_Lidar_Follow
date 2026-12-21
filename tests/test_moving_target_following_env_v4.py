"""V4 geometry, reward, simulator and regression checks."""

import math

from gymnasium.utils.env_checker import check_env as gym_check_env
import numpy as np
import pytest
from stable_baselines3.common.env_checker import check_env as sb3_check_env

from src.environments.mixed_world_following_env import WORLD_PATHS
from src.environments.moving_target_following_env_v3 import MovingTargetFollowingEnvV3
from src.environments.moving_target_following_env_v4 import (
    MovingTargetFollowingEnvV4, V4RewardConfig, _boundary_clearances,
)


STOP = [-1, 0]


@pytest.fixture
def env():
    with MovingTargetFollowingEnvV4(WORLD_PATHS[5]) as instance:
        yield instance


def test_original_features_and_terminal_parity():
    actions = [[0.5, -0.4], STOP, [2.0, 0.7]]
    records = []
    with MovingTargetFollowingEnvV3(WORLD_PATHS[6], max_episode_steps=3) as direct:
        initial, _ = direct.reset(seed=42)
        for action in actions:
            observation, _, terminated, truncated, info = direct.step(action)
            records.append((observation, terminated, truncated, info["termination_reason"]))
    with MovingTargetFollowingEnvV4(WORLD_PATHS[6], max_episode_steps=3) as v4:
        observation, _ = v4.reset(seed=42)
        np.testing.assert_array_equal(observation[:42], initial)
        np.testing.assert_array_equal(observation[-2:], STOP)
        assert observation.shape == (48,) and observation.dtype == np.float32
        assert v4.observation_space.contains(observation)
        np.testing.assert_array_equal(v4.observation_space.low[42:], [0, 0, 0, 0, -1, -1])
        np.testing.assert_array_equal(v4.observation_space.high, 1)
        assert v4.action_space.shape == (2,)
        for action, expected in zip(actions, records, strict=True):
            obs, reward, term, trunc, info = v4.step(action)
            np.testing.assert_array_equal(obs[:42], expected[0])
            np.testing.assert_array_equal(obs[-2:], np.clip(action, -1, 1).astype(np.float32))
            assert (term, trunc, info["termination_reason"]) == expected[1:]
            assert v4.observation_space.contains(obs)
            assert reward == sum(info["reward_terms"].values())
        assert info["reward_terms"]["physical_termination"] == 0
        assert info["reward_terms"]["target_loss"] == 0


@pytest.mark.parametrize(
    ("state", "distances"),
    [
        ([2, 3, 0], [7.8, 6.8, 1.8, 2.8]),
        ([2, 3, math.pi / 2], [6.8, 1.8, 2.8, 7.8]),
        ([5, 5, math.pi / 4], [4.8 * math.sqrt(2)] * 4),
        ([0.25, 5, 0], [9.55, 4.8, 0.05, 4.8]),
        ([9.75, 5, 0], [0.05, 4.8, 9.55, 4.8]),
        ([5, 0.25, 0], [4.8, 9.55, 4.8, 0.05]),
        ([5, 9.75, 0], [4.8, 0.05, 4.8, 9.55]),
        ([0.19, 5, 0], [0, 0, 0, 0]),
    ],
)
def test_boundary_geometry(state, distances):
    rays, signed = _boundary_clearances(np.array(state), 0.2, {"width": 10, "height": 10})
    np.testing.assert_allclose(rays, distances, atol=1e-12)
    expected = min(state[0], state[1], 10 - state[0], 10 - state[1]) - 0.2
    assert signed == pytest.approx(expected)


def test_rectangular_map_with_offset():
    rays, signed = _boundary_clearances(
        np.array([6, 0, 0]), 0.2, {"width": 20, "height": 6, "offset": [5, -2]}
    )
    np.testing.assert_allclose(rays, [18.8, 3.8, 0.8, 1.8])
    assert signed == pytest.approx(0.8)


@pytest.mark.parametrize(
    "changes", [{"obstacle_margin": 0}, {"boundary_margin": -1}, {"heading_weight": np.inf},
                {"tracking_weight": np.nan}, {"following_bonus": "1"}],
)
def test_invalid_reward_config(changes):
    with pytest.raises(ValueError):
        V4RewardConfig(**changes)


def test_reward_terms_representative_cases():
    config = V4RewardConfig()
    info = dict(distance=1.2, bearing=0.5, obstacle_clearance=0.25, boundary_clearance=0.1,
                collision=False, target_collision=False, boundary_violation=False, target_lost=False)
    terms = config.terms(info, 0.2, -0.5)
    assert terms == pytest.approx(dict(
        tracking=2 * math.exp(-0.4), following_bonus=1, heading=-0.1,
        linear_smoothness=-0.04, angular_smoothness=-0.15,
        obstacle_clearance=-1.5, boundary_clearance=-1.6, physical_termination=0,
        target_loss=0,
    ))
    unsafe = config.terms(dict(info, distance=1.21, obstacle_clearance=-0.1,
                               boundary_clearance=-0.1, collision=True,
                               boundary_violation=True, target_lost=True), 0, 0)
    assert unsafe["following_bonus"] == 0
    assert unsafe["obstacle_clearance"] == -3 and unsafe["boundary_clearance"] == -2
    assert unsafe["physical_termination"] == -50 and unsafe["target_loss"] == -30
    safe = config.terms(dict(info, obstacle_clearance=None, boundary_clearance=0.5), 0, 0)
    assert safe["obstacle_clearance"] == safe["boundary_clearance"] == 0


def test_one_tick_and_command_smoothness(env):
    obs, info = env.reset(seed=42)
    np.testing.assert_allclose(obs[42:46], [0.78, 0.78, 0.18, 0.18])
    assert info["boundary_clearance"] == pytest.approx(1.8)
    for step, action in enumerate(([0, 1], [0, 1], [1, -1]), 1):
        _, reward, _, _, info = env.step(action)
        assert env.env.sim.time == pytest.approx(step * 0.1)
        assert reward == sum(info["reward_terms"].values())
        linear, angular = ((-0.06, -0.45), (0.0, 0.0), (-0.06, -0.9))[step - 1]
        assert info["reward_terms"]["linear_smoothness"] == pytest.approx(linear)
        assert info["reward_terms"]["angular_smoothness"] == pytest.approx(angular)


@pytest.mark.parametrize("event", ["collision", "target_lost", "boundary_violation"])
def test_actual_terminal_reward(env, event):
    env.reset()
    action = STOP
    if event == "collision":
        env.env.target.set_state([2.46, 2, math.pi])
    elif event == "target_lost":
        env.env.target.set_state([8.1, 2, 0])
    else:
        env.env.follower.set_state([0.2, 2, math.pi])
        action = [1, 0]
    observation, reward, terminated, truncated, info = env.step(action)
    assert terminated and not truncated and info["termination_reason"] == event
    terms = info["reward_terms"]
    assert terms["physical_termination"] == (-50 if event != "target_lost" else 0)
    assert terms["target_loss"] == (-30 if event == "target_lost" else 0)
    if event == "boundary_violation":
        assert info["boundary_clearance"] < 0
        np.testing.assert_array_equal(observation[42:46], 0)
        assert terms["boundary_clearance"] == -2
    assert reward == sum(terms.values())


def test_configured_obstacle_reward_and_reset(env):
    first, _ = env.reset(seed=42)
    env.step([0.4, 0.3])
    again, _ = env.reset(seed=42)
    np.testing.assert_array_equal(first, again)
    env.close()

    with MovingTargetFollowingEnvV4(
        WORLD_PATHS[6], reward_config=V4RewardConfig(obstacle_weight=8)
    ) as instance:
        instance.reset()
        _, reward, _, _, info = instance.step(STOP)
        assert info["obstacle_clearance"] == pytest.approx(0.45)
        assert info["obstacle_penalty"] == pytest.approx(-0.8)
        assert reward == sum(info["reward_terms"].values())


@pytest.mark.parametrize("checker", [gym_check_env, sb3_check_env])
def test_environment_checkers(env, checker):
    checker(env, skip_render_check=True)
