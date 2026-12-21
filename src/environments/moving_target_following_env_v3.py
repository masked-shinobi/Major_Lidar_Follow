"""Moving-target following with static circular obstacle rewards."""

import numpy as np

from .moving_target_following_env import MAX_EPISODE_STEPS
from .moving_target_following_env_v2 import (
    DEFAULT_WORLD as V2_WORLD,
    MovingTargetFollowingEnvV2,
)


DEFAULT_WORLD = V2_WORLD.with_name("06_single_static_obstacle.yaml")


class MovingTargetFollowingEnvV3(MovingTargetFollowingEnvV2):
    """Keep V2 observations and add privileged geometric clearance to reward.

    Exact circular clearance can differ slightly from the simulator's
    polygonal collision geometry near tangency. Collision flags and partner
    IDs come from the simulator.
    """

    def __init__(
        self, world_path=None, render_mode=None, max_episode_steps=MAX_EPISODE_STEPS
    ):
        super().__init__(world_path or DEFAULT_WORLD, render_mode, max_episode_steps)

    def _refresh_robot_references(self):
        super()._refresh_robot_references()
        for obstacle in self.sim.obstacle_list:
            self._validate_obstacle(obstacle)

    @staticmethod
    def _validate_obstacle(obstacle):
        if not obstacle.static or obstacle.shape != "circle":
            raise ValueError(f"Obstacle {obstacle.id} must be a static circle.")
        if not np.isfinite(obstacle.radius) or obstacle.radius <= 0:
            raise ValueError(f"Obstacle {obstacle.id} must have a finite positive radius.")

    def _observe(self, previous_states=None):
        observation, info = super()._observe(previous_states)
        follower_xy = info["follower_state"][:2]
        clearances = {}
        for obstacle in self.sim.obstacle_list:
            self._validate_obstacle(obstacle)
            obstacle_xy = obstacle.state[:2, 0]
            if not np.isfinite(obstacle_xy).all():
                raise RuntimeError(f"Non-finite position for obstacle {obstacle.id}.")
            clearances[obstacle.id] = float(
                np.linalg.norm(follower_xy - obstacle_xy)
                - self.follower.radius
                - obstacle.radius
            )

        nearest_id = min(clearances, key=clearances.get, default=None)
        clearance = clearances.get(nearest_id)
        follower_partners = tuple(
            sorted(obj.id for obj in self.follower.collision_obj)
        ) if info["collision"] else ()
        target_partners = tuple(
            sorted(obj.id for obj in self.target.collision_obj)
        ) if info["target_collision"] else ()
        info.update(
            obstacle_clearance=clearance,
            obstacle_clearances=clearances,
            obstacle_count=len(clearances),
            nearest_obstacle_id=nearest_id,
            follower_obstacle_collision=any(pid in clearances for pid in follower_partners),
            target_obstacle_collision=any(pid in clearances for pid in target_partners),
            robot_to_robot_collision=(
                self.target_id in follower_partners or self.follower_id in target_partners
            ),
            follower_collision_partner_ids=follower_partners,
            target_collision_partner_ids=target_partners,
            obstacle_penalty=0.0 if clearance is None else -2.0 * max(0.0, 0.5 - clearance),
        )
        return observation, info

    def step(self, action):
        observation, reward, terminated, truncated, info = super().step(action)
        return observation, reward + info["obstacle_penalty"], terminated, truncated, info
