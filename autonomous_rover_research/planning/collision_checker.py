"""
Time-dependent collision checking and spatial clearance evaluation.
"""

from typing import Tuple, List, Optional, Dict, Any
import numpy as np
from ..simulation.environment import Environment
from ..simulation.obstacles import DynamicObstacle


class CollisionChecker:
    """Evaluates time-dependent collision risks and distances to closest approach (DCA)."""

    def __init__(self, rover_radius: float = 0.45, safety_margin: float = 0.2):
        self.rover_radius = float(rover_radius)
        self.safety_margin = float(safety_margin)

    def check_static_point(self, x: float, y: float, env: Environment) -> bool:
        """Returns True if (x, y) with rover radius collides with static obstacles or boundaries."""
        return not env.is_collision_free(x, y, self.rover_radius)

    def compute_distance_to_dynamic_obstacle(
        self,
        rx: float,
        ry: float,
        obs: DynamicObstacle
    ) -> float:
        """Calculates instantaneous surface-to-surface distance to dynamic obstacle."""
        center_dist = float(np.hypot(rx - obs.x, ry - obs.y))
        clearance = center_dist - (self.rover_radius + obs.radius)
        return max(0.0, clearance)

    def compute_time_to_closest_approach(
        self,
        rx: float,
        ry: float,
        rvx: float,
        rvy: float,
        ox: float,
        oy: float,
        ovx: float,
        ovy: float
    ) -> Tuple[float, float]:
        """
        Calculates time to closest approach (TCA) and distance at closest approach (DCA)
        assuming constant velocities.
        """
        # Relative position and velocity: r = p_o - p_r, v = v_o - v_r
        dx = ox - rx
        dy = oy - ry
        dvx = ovx - rvx
        dvy = ovy - rvy

        v_rel_sq = dvx ** 2 + dvy ** 2
        if v_rel_sq < 1e-6:
            # Parallel or zero relative velocity
            dca = float(np.hypot(dx, dy))
            return 0.0, dca

        # TCA: dot(r, v_rel) / |v_rel|^2
        tca = -(dx * dvx + dy * dvy) / v_rel_sq

        if tca < 0.0:
            # Closest approach already passed in the past
            dca = float(np.hypot(dx, dy))
            return 0.0, dca

        # Position at TCA
        closest_rx = rx + rvx * tca
        closest_ry = ry + rvy * tca
        closest_ox = ox + ovx * tca
        closest_oy = oy + ovy * tca
        dca = float(np.hypot(closest_ox - closest_rx, closest_oy - closest_ry))

        return float(tca), dca

    def is_trajectory_safe(
        self,
        rover_traj: List[Tuple[float, float, float]],
        env: Environment,
        dynamic_obstacles: List[DynamicObstacle],
        dt: float,
        extra_safety_buffer: float = 0.0
    ) -> Tuple[bool, float, Optional[int]]:
        """
        Evaluates whether a planned rover trajectory is collision-free over its horizon.
        Returns:
            is_safe: bool
            min_clearance: minimum surface clearance observed
            colliding_obs_id: ID of obstacle causing violation (if any)
        """
        min_clearance = float("inf")

        for k, (rx, ry, _) in enumerate(rover_traj):
            tau = (k + 1) * dt

            # Static clearance
            stat_clear = env.get_min_static_clearance(rx, ry) - self.rover_radius
            if stat_clear < 0.0:
                return False, stat_clear, -1
            min_clearance = min(min_clearance, stat_clear)

            # Dynamic clearance
            for obs in dynamic_obstacles:
                pred_ox = obs.x + obs.vx * tau
                pred_oy = obs.y + obs.vy * tau
                req_safe = self.rover_radius + obs.radius + self.safety_margin + extra_safety_buffer
                dist = float(np.hypot(rx - pred_ox, ry - pred_oy)) - req_safe

                if dist < 0.0:
                    return False, dist, obs.id
                min_clearance = min(min_clearance, dist)

        return True, min_clearance, None
