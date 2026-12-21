"""Sequential integration tests for Lesson 13 against the installed IR-SIM."""

from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest
from stable_baselines3.common.env_checker import check_env
import yaml

from src.environments.moving_target_following_env import following_controller
from src.environments import moving_target_following_env_v2 as v2


ROOT = Path(__file__).resolve().parents[1]
STOP = np.array([-1.0, 0.0], dtype=np.float32)
V1 = ROOT / "src/environments/moving_target_following_env.py"


@pytest.fixture
def env():
    instance = v2.MovingTargetFollowingEnvV2()
    try:
        yield instance
    finally:
        instance.close()


def test_original_hashes():
    config = json.loads(
        (ROOT / "models/ppo_20261219_011739_379515/config.json").read_text()
    )
    for path, key in ((V1, "module_sha256"), (v2.V1_WORLD, "world_sha256")):
        assert sha256(path.read_bytes()).hexdigest() == config[key]


def test_world_configuration():
    original = yaml.safe_load(v2.V1_WORLD.read_text())
    actual = yaml.safe_load(v2.DEFAULT_WORLD.read_text())
    reference = yaml.safe_load(v2.V1_WORLD.with_name("03_lidar_world.yaml").read_text())
    assert actual["robot"][0].pop("sensors") == reference["robot"]["sensors"]
    assert actual == original


def test_initialization_and_spaces(env):
    observation, info = env.reset(seed=42)
    assert env.action_space.shape == (2,)
    assert env.action_space.contains(STOP)
    assert observation.shape == (42,)
    assert observation.dtype == np.float32
    assert env.observation_space.contains(observation)
    np.testing.assert_array_equal(env.observation_space.low[:36], 0)
    np.testing.assert_array_equal(env.observation_space.low[36:], [-1, -1, -1, -1, 0, -1])
    assert env.follower.lidar in env.follower.sensors
    assert env.target.lidar is None
    assert info["obstacle_clearance"] is None


def test_live_range_geometry_normalization_and_freshness(env):
    observation, info = env.reset()
    scan = env.follower.get_lidar_scan()
    assert env.sim.get_lidar_scan()["ranges"] is scan["ranges"]
    assert env.follower.get_lidar_offset() == [0, 0, 0]
    assert env.follower.get_lidar_points().shape == (2, 2)
    ranges = info["lidar_ranges"]
    assert ranges.shape == (36,)
    assert np.isfinite(ranges).all()
    assert np.all((ranges >= 0.05) & (ranges <= 6.0))
    np.testing.assert_array_equal(ranges, scan["ranges"])
    np.testing.assert_array_equal(observation[:36], (ranges / 6).astype(np.float32))
    angles = np.linspace(scan["angle_min"], scan["angle_max"], 36)
    np.testing.assert_allclose(angles, np.linspace(-np.pi, np.pi, 36))
    hits = np.array([17, 18])
    expected = 2 * np.cos(angles[hits]) - np.sqrt(0.25**2 - (2 * np.sin(angles[hits]))**2)
    np.testing.assert_allclose(ranges[hits], expected, atol=0.001, rtol=0)
    np.testing.assert_array_equal(np.flatnonzero(scan["valid"]), hits)
    np.testing.assert_array_equal(ranges[~scan["valid"]], 6.0)

    assert env.sim.time == 0
    moved_obs, _, _, _, moved = env.step(STOP)
    assert env.sim.time == pytest.approx(0.1)
    assert moved["lidar_ranges"][17] > ranges[17]
    np.testing.assert_array_equal(moved["lidar_ranges"], env.follower.get_lidar_scan()["ranges"])
    np.testing.assert_array_equal(moved_obs[:36], (moved["lidar_ranges"] / 6).astype(np.float32))
    assert ranges[17] == pytest.approx(expected[0], abs=0.001)
    moved["lidar_ranges"][:] = 0
    moved["follower_state"][:] = 0
    assert env.follower.get_lidar_scan()["ranges"].min() > 0
    assert env.follower.state[0, 0] == 2
    reset_obs, reset_info = env.reset()
    np.testing.assert_array_equal(reset_obs, observation)
    np.testing.assert_array_equal(reset_info["lidar_ranges"], ranges)
    assert env.sim.time == 0


def test_nonfinite_scan_is_reported(env, monkeypatch):
    env.reset()
    original_scan = env.follower.get_lidar_scan

    def invalid_scan():
        scan = original_scan()
        ranges = scan["ranges"].copy()
        ranges[0] = np.inf
        return {**scan, "ranges": ranges}

    monkeypatch.setattr(env.follower, "get_lidar_scan", invalid_scan)
    with pytest.raises(RuntimeError, match="Invalid range"):
        env.step(STOP)


def test_follower_frame_and_measured_velocity(env):
    env.reset()
    # Cross the heading wrap while both robots translate.
    heading = np.pi - 0.05
    env.follower.set_state([2, 2, heading])
    env.target.set_state([4, 3, np.pi / 2])
    observation, _, _, _, info = env.step([1.0, 1.0])
    after_heading = -np.pi + 0.10
    frame = np.exp(-1j * after_heading)
    physical_position = frame * (
        2 + 1j + 0.025j - 0.06 * np.exp(1j * heading)
    )
    physical_velocity = frame * (0.25j - 0.6 * np.exp(1j * heading))
    expected_position = [physical_position.real, physical_position.imag]
    expected_velocity = [physical_velocity.real, physical_velocity.imag]
    np.testing.assert_allclose(info["relative_position"], expected_position, atol=1e-12)
    np.testing.assert_allclose(info["relative_velocity"], expected_velocity, atol=1e-12)
    np.testing.assert_allclose(observation[36:38], np.array(expected_position) / np.sqrt(200))
    np.testing.assert_allclose(observation[38:40], np.array(expected_velocity) / 0.85)
    assert info["measured_linear_velocity"] == pytest.approx(0.6)
    assert info["measured_angular_velocity"] == pytest.approx(1.5)
    np.testing.assert_array_equal(observation[40:], [1, 1])


@pytest.mark.parametrize("violator", ["follower", "target"])
def test_independent_footprint_boundary_flags(env, violator):
    env.reset()
    env.follower.set_state([0.2, 2, np.pi] if violator == "follower" else [7, 2, 0])
    env.target.set_state([3, 2, 0] if violator == "follower" else [9.75, 2, 0])
    _, reward, terminated, truncated, info = env.step([1, 0] if violator == "follower" else STOP)
    assert terminated and not truncated
    assert info["boundary_violation"]
    for robot in ("follower", "target"):
        assert info[f"{robot}_boundary_violation"] == (robot == violator)
    x = info[f"{violator}_state"][0]
    assert x == pytest.approx(0.14 if violator == "follower" else 9.775)
    assert info["termination_reason"] == "boundary_violation"
    smoothness = 0.06 if violator == "follower" else 0.0
    assert reward == pytest.approx(
        1 - info["distance_error"] - 0.2 * abs(info["bearing"]) - smoothness - 20
    )


@pytest.mark.parametrize(("target_x", "lost"), [(7.999, False), (8.0, False), (8.001, True)])
def test_target_loss_threshold(env, target_x, lost):
    env.reset()
    env.target.set_state([target_x - 0.025, 2, 0])
    _, reward, terminated, truncated, info = env.step(STOP)
    assert info["distance"] == pytest.approx(target_x - 2)
    assert info["target_lost"] == terminated == lost
    assert not truncated
    assert info["termination_reason"] == ("target_lost" if lost else None)
    assert reward == pytest.approx(1 - info["distance_error"] - (10 if lost else 0))


@pytest.mark.parametrize("boundary", [False, True])
def test_actual_collision_and_terminal_precedence(env, boundary):
    env.max_episode_steps = 1
    env.reset()
    follower_x = 0.19 if boundary else 2.0
    env.follower.set_state([follower_x, 2, 0])
    env.target.set_state([follower_x + 0.46, 2, np.pi])
    _, reward, terminated, truncated, info = env.step(STOP)
    assert terminated and not truncated
    assert info["collision"] and info["target_collision"]
    assert info["boundary_violation"] == boundary
    assert info["termination_reason"] == ("boundary_violation" if boundary else "collision")
    assert reward == pytest.approx(1 - info["distance_error"] - 20)
    observation, reset = env.reset()
    assert not reset["collision"] and not reset["target_collision"]
    assert not reset["boundary_violation"] and not reset["target_lost"]
    np.testing.assert_array_equal(observation[38:], 0)


def test_time_limit_and_history_reset(env):
    env.max_episode_steps = 1
    first, _ = env.reset()
    _, reward, terminated, truncated, info = env.step([1, 1])
    assert truncated and not terminated
    assert info["termination_reason"] == "time_limit"
    with pytest.raises(RuntimeError, match="Call reset"):
        env.step(STOP)
    reset_observation, reset = env.reset()
    np.testing.assert_array_equal(first, reset_observation)
    assert reset["measured_linear_velocity"] == reset["measured_angular_velocity"] == 0.0
    assert reset["step_count"] == reset["following_ratio"] == 0
    assert reset["termination_reason"] is None
    assert env.step([1, 1])[1] == reward


def test_deterministic_seed_and_actions(env):
    actions = np.random.default_rng(7).uniform(-1, 1, (30, 2)).astype(np.float32)

    def replay():
        first, _ = env.reset(seed=29)
        observations = [first]
        outcomes = []
        for action in actions:
            observation, reward, terminated, truncated, info = env.step(action)
            observations.append(observation)
            outcomes.append((reward, terminated, truncated, info["termination_reason"]))
            if terminated or truncated:
                break
        return observations, outcomes

    expected, outcomes = replay()
    actual, actual_outcomes = replay()
    np.testing.assert_array_equal(actual, expected)
    assert actual_outcomes == outcomes


def test_random_actions_remain_finite(env):
    env.action_space.seed(42)
    env.reset(seed=42)
    for _ in range(300):
        observation, reward, terminated, truncated, _ = env.step(env.action_space.sample())
        assert np.isfinite(observation).all() and np.isfinite(reward)
        assert env.observation_space.contains(observation)
        if terminated or truncated:
            env.reset()


def test_stable_baselines_check_env(env):
    check_env(env, warn=True)


def test_classical_controller_rollout(env):
    _, info = env.reset(seed=42)
    following_steps = 0
    for _ in range(150):
        action = following_controller(info["distance"], info["bearing"])
        observation, reward, terminated, truncated, info = env.step(action)
        assert env.observation_space.contains(observation) and np.isfinite(reward)
        assert not terminated
        following_steps += int(info["following"])
        if truncated:
            break
    assert truncated and info["step_count"] == 150
    assert following_steps > 0
    assert info["following_ratio"] == following_steps / 150


def test_idempotent_close(env):
    env.reset()
    env.close()
    env.close()
    assert env.render() is None
    with pytest.raises(RuntimeError, match="closed"):
        env.reset()
    with pytest.raises(RuntimeError, match="closed"):
        env.step(STOP)
