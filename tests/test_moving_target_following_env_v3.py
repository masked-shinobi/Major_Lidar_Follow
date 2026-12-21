"""Sequential integration checks for static-obstacle following."""

from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
from stable_baselines3.common.env_checker import check_env
import yaml

from src.agents.obstacle_aware_controller import obstacle_aware_controller
from src.environments.moving_target_following_env import DISTANCE_SCALE, calculate_reward
from src.environments.moving_target_following_env_v2 import MovingTargetFollowingEnvV2
from src.environments.moving_target_following_env_v3 import (
    DEFAULT_WORLD,
    V2_WORLD,
    MovingTargetFollowingEnvV3,
)


ROOT = Path(__file__).resolve().parents[1]
MULTIPLE = DEFAULT_WORLD.with_name("07_multiple_static_obstacles.yaml")
STOP = np.array([-1, 0], dtype=np.float32)
FORWARD = np.array([1, 0], dtype=np.float32)
SINGLE_LAYOUT = [(3, 2, 0.35)]
MULTIPLE_LAYOUT = SINGLE_LAYOUT + [(3, 3.35, 0.40), (4.4, 1.05, 0.32)]


@pytest.fixture
def env():
    instance = MovingTargetFollowingEnvV3()
    try:
        yield instance
    finally:
        instance.close()


def test_original_hashes():
    expected = {
        "src/environments/moving_target_following_env.py":
            "79cda3e9dae14af24b54704df6acdfb9d5df4e172d4d814106f79b0235942b99",
        "simulations/2d/worlds/04_moving_target.yaml":
            "d11df74f6511343aa07bc101434f99c6f90637c2ce53bf91931a3c148e9c5b07",
        "src/environments/moving_target_following_env_v2.py":
            "27c912d6f64ff0df018b6298c3ddc9ef939387e0cffe0b8ee8690564e4c80b7d",
        "simulations/2d/worlds/05_moving_target_lidar.yaml":
            "01752f29c74212323daaf088afc74e37473210a0a136a1a2530ce37caf14dc72",
    }
    for path, digest in expected.items():
        assert sha256((ROOT / path).read_bytes()).hexdigest() == digest


@pytest.mark.parametrize(
    ("world", "layout"), [(V2_WORLD, []), (DEFAULT_WORLD, SINGLE_LAYOUT), (MULTIPLE, MULTIPLE_LAYOUT)]
)
def test_world_configuration_and_observation(world, layout):
    actual = yaml.safe_load(world.read_text())
    actual.pop("obstacle", None)
    assert actual == yaml.safe_load(V2_WORLD.read_text())
    instance = MovingTargetFollowingEnvV3(world)
    try:
        observation, info = instance.reset(seed=42)
        assert observation.shape == (42,) and observation.dtype == np.float32
        assert instance.observation_space.contains(observation)
        assert instance.action_space.shape == (2,)
        np.testing.assert_array_equal(observation[:36], (info["lidar_ranges"] / 6).astype(np.float32))
        obstacles = instance.sim.obstacle_list
        assert len(obstacles) == info["obstacle_count"] == len(layout)
        for obstacle, (x, y, radius) in zip(obstacles, layout, strict=True):
            assert obstacle.static and obstacle.shape == "circle"
            np.testing.assert_array_equal(obstacle.state[:, 0], [x, y, 0])
            assert obstacle.radius == radius
            for robot in instance.sim.robot_list:
                assert np.linalg.norm(obstacle.state[:2] - robot.state[:2]) > obstacle.radius + robot.radius
            assert radius < min(x, y, 10 - x, 10 - y)
    finally:
        instance.close()


@pytest.mark.parametrize("world", [DEFAULT_WORLD, MULTIPLE])
def test_target_swept_footprint_and_static_obstacles(world):
    instance = MovingTargetFollowingEnvV3(world)
    try:
        _, info = instance.reset()
        previous = info["target_state"][:2]
        obstacles = instance.sim.obstacle_list
        starts = [obj.state.copy() for obj in obstacles]
        for step in range(1, 151):
            _, _, terminated, truncated, info = instance.step(STOP)
            assert not terminated and truncated == (step == 150)
            current = info["target_state"][:2]
            segment = current - previous
            for obj, start in zip(obstacles, starts, strict=True):
                np.testing.assert_array_equal(obj.state, start)
                center = obj.state[:2, 0]
                fraction = np.clip((center - previous) @ segment / (segment @ segment), 0, 1)
                gap = np.linalg.norm(previous + fraction * segment - center)
                assert gap > obj.radius + instance.target.radius
            previous = current
        instance.reset()
        for obj, start in zip(instance.sim.obstacle_list, starts, strict=True):
            np.testing.assert_array_equal(obj.state, start)
    finally:
        instance.close()


def test_exact_clearance_and_info_copy(env):
    _, info = env.reset()
    obstacle = env.sim.obstacle_list[0]
    assert info["nearest_obstacle_id"] == obstacle.id
    assert info["obstacle_clearances"] == {obstacle.id: pytest.approx(0.45)}
    assert info["obstacle_clearance"] == pytest.approx(0.45)
    assert info["obstacle_penalty"] == pytest.approx(-0.10)
    info["obstacle_clearances"][obstacle.id] = -99
    _, reward, _, _, info = env.step(FORWARD)
    assert env.sim.time == pytest.approx(0.1)
    assert info["obstacle_clearance"] == pytest.approx(0.39)
    assert info["obstacle_penalty"] == pytest.approx(-0.22)
    assert reward == pytest.approx(
        calculate_reward(info["distance"], info["bearing"], velocity_change=0.6) - 0.22
    )


def test_target_excluded_even_when_closer(env):
    env.reset()
    env.target.set_state([2, 2.55, np.pi / 2])
    _, _, terminated, _, info = env.step(STOP)
    assert not terminated
    assert info["distance"] - env.follower.radius - env.target.radius < 0.45
    assert info["obstacle_clearance"] == pytest.approx(0.45)


def test_empty_world_matches_v2():
    def collect(environment):
        instance = environment(world_path=V2_WORLD)
        try:
            obs, info = instance.reset(seed=42)
            if environment is MovingTargetFollowingEnvV3:
                assert info["obstacle_clearance"] is info["nearest_obstacle_id"] is None
                assert info["obstacle_clearances"] == {} and info["obstacle_penalty"] == 0.0
                assert info["lidar_ranges"].min() < 6
            records = []
            for action in (STOP, FORWARD, [0.1, -0.2]):
                obs, reward, terminated, truncated, info = instance.step(action)
                records.append((obs.tolist(), reward, terminated, truncated))
            return records
        finally:
            instance.close()

    assert collect(MovingTargetFollowingEnvV2) == collect(MovingTargetFollowingEnvV3)


@pytest.mark.parametrize("robot", ["follower", "target"])
def test_actual_obstacle_collision_partners(env, robot):
    env.reset()
    if robot == "follower":
        env.follower.set_state([2.43, 2, 0])
    else:
        env.target.set_state([3.61, 2, np.pi])
    action = FORWARD if robot == "follower" else STOP
    _, reward, terminated, truncated, info = env.step(action)
    assert terminated and not truncated and info["termination_reason"] == "collision"
    obstacle_id = env.sim.obstacle_list[0].id
    assert info[f"{robot}_obstacle_collision"]
    assert info[f"{robot}_collision_partner_ids"] == (obstacle_id,)
    other = "target" if robot == "follower" else "follower"
    assert not info[f"{other}_obstacle_collision"]
    assert not info["robot_to_robot_collision"]
    assert reward == pytest.approx(calculate_reward(
        info["distance"], info["bearing"],
        velocity_change=0.6 if robot == "follower" else 0.0,
        obstacle_clearance=info["obstacle_clearance"], collision=True,
    ))


def test_robot_collision_is_distinct_and_resets(env):
    env.reset()
    env.target.set_state([2, 2.46, -np.pi / 2])
    _, _, terminated, _, info = env.step(STOP)
    assert terminated and info["robot_to_robot_collision"]
    assert not info["follower_obstacle_collision"] and not info["target_obstacle_collision"]
    assert info["follower_collision_partner_ids"] == (env.target_id,)
    assert info["target_collision_partner_ids"] == (env.follower_id,)
    _, reset = env.reset()
    assert not reset["robot_to_robot_collision"]
    assert reset["follower_collision_partner_ids"] == reset["target_collision_partner_ids"] == ()
    assert reset["obstacle_clearance"] == pytest.approx(0.45)


@pytest.mark.parametrize("event", ["boundary_violation", "target_lost", "time_limit"])
def test_terminal_and_truncation_behavior(env, event):
    env.max_episode_steps = 1
    original, _ = env.reset()
    action = STOP
    if event == "boundary_violation":
        env.follower.set_state([0.2, 2, np.pi])
        action = FORWARD
    if event == "target_lost":
        env.target.set_state([8.1, 2, 0])
    _, _, terminated, truncated, info = env.step(action)
    assert truncated == (event == "time_limit")
    assert terminated == (event != "time_limit")
    assert info["termination_reason"] == event
    reset, info = env.reset()
    np.testing.assert_array_equal(reset, original)
    assert info["step_count"] == 0 and info["termination_reason"] is None


def test_unsupported_shape_rejected(env):
    env.reset()
    obj = env.sim.create_obstacle(state=[7, 7, 0], shape={"name": "rectangle", "length": 1, "width": 1})
    env.sim.add_object(obj)
    with pytest.raises(ValueError, match="must be a static circle"):
        env.reset()


def test_finite_and_deterministic_random_replay(env):
    actions = np.random.default_rng(33).uniform(-1, 1, (150, 2)).astype(np.float32)

    def rollout():
        env.reset(seed=33)
        records = []
        for action in actions:
            obs, reward, terminated, truncated, info = env.step(action)
            assert env.observation_space.contains(obs) and np.isfinite(reward)
            records.append((obs.tolist(), reward, info["obstacle_clearance"]))
            if terminated or truncated:
                env.reset(seed=33)
        return records

    assert rollout() == rollout()


def test_stable_baselines_check_env(env):
    check_env(env, warn=True)


def test_controller_valid_and_deterministic(env):
    observation, _ = env.reset()
    action = obstacle_aware_controller(observation)
    assert action.dtype == np.float32 and env.action_space.contains(action)
    np.testing.assert_array_equal(obstacle_aware_controller(observation), action)


def test_controller_conservatively_handles_ambiguous_return():
    observation = np.zeros(42, dtype=np.float32)
    observation[:36] = 1
    observation[36] = 1.75 / DISTANCE_SCALE
    free = obstacle_aware_controller(observation)
    # A very close pair of returns straddles the target bearing.
    observation[17:19] = 0.24 / 6
    blocked = obstacle_aware_controller(observation)
    assert free[0] > blocked[0] == -1
    assert blocked[1] != 0


def test_idempotent_cleanup(env):
    env.close()
    env.close()
    assert env.render() is None
    with pytest.raises(RuntimeError, match="closed"):
        env.reset()
