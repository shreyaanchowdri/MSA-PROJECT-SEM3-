"""
Continuous 2D simulation environment, boundaries, and static obstacle models.
"""

from typing import List, Tuple, Dict, Any, Optional
import numpy as np


class StaticObstacle:
    """Represents a static obstacle in 2D space (Circle or Axis-Aligned Bounding Box)."""

    def __init__(
        self,
        obstacle_type: str,
        params: Dict[str, float],
        obstacle_id: int = 0
    ):
        self.type = obstacle_type  # 'circle' or 'rect'
        self.params = params
        self.id = obstacle_id

    def is_colliding_circle(self, x: float, y: float, radius: float) -> bool:
        """Checks if a circular query footprint collides with this static obstacle."""
        if self.type == "circle":
            cx = self.params["x"]
            cy = self.params["y"]
            cr = self.params["radius"]
            dist_sq = (x - cx) ** 2 + (y - cy) ** 2
            return dist_sq <= (radius + cr) ** 2

        elif self.type == "rect":
            rx = self.params["x"]  # min x
            ry = self.params["y"]  # min y
            rw = self.params["width"]
            rh = self.params["height"]

            # Closest point on rectangle to circle center
            closest_x = np.clip(x, rx, rx + rw)
            closest_y = np.clip(y, ry, ry + rh)
            dist_sq = (x - closest_x) ** 2 + (y - closest_y) ** 2
            return dist_sq <= radius ** 2

        return False

    def distance_to_point(self, x: float, y: float) -> float:
        """Returns Euclidean clearance from a point (x, y) to obstacle surface."""
        if self.type == "circle":
            cx = self.params["x"]
            cy = self.params["y"]
            cr = self.params["radius"]
            return max(0.0, float(np.hypot(x - cx, y - cy) - cr))
        elif self.type == "rect":
            rx = self.params["x"]
            ry = self.params["y"]
            rw = self.params["width"]
            rh = self.params["height"]
            dx = max(rx - x, 0.0, x - (rx + rw))
            dy = max(ry - y, 0.0, y - (ry + rh))
            return float(np.hypot(dx, dy))
        return 0.0


class Environment:
    """Represents the 2D workspace with boundaries, static obstacles, and grid occupancy."""

    def __init__(
        self,
        width: float = 50.0,
        height: float = 50.0,
        resolution: float = 0.5,
        dt: float = 0.1
    ):
        self.width = float(width)
        self.height = float(height)
        self.resolution = float(resolution)
        self.dt = float(dt)

        self.static_obstacles: List[StaticObstacle] = []
        self._obstacle_counter = 0

        # Discretized grid dimensions
        self.grid_width = int(np.ceil(self.width / self.resolution))
        self.grid_height = int(np.ceil(self.height / self.resolution))
        self.grid_map = np.zeros((self.grid_height, self.grid_width), dtype=bool)

    def add_static_circle(self, x: float, y: float, radius: float) -> StaticObstacle:
        """Adds a static circular obstacle."""
        obs = StaticObstacle("circle", {"x": float(x), "y": float(y), "radius": float(radius)}, self._obstacle_counter)
        self._obstacle_counter += 1
        self.static_obstacles.append(obs)
        self._update_grid_for_obstacle(obs)
        return obs

    def add_static_rectangle(self, x: float, y: float, width: float, height: float) -> StaticObstacle:
        """Adds a static axis-aligned rectangular obstacle (x, y is lower-left)."""
        obs = StaticObstacle(
            "rect",
            {"x": float(x), "y": float(y), "width": float(width), "height": float(height)},
            self._obstacle_counter
        )
        self._obstacle_counter += 1
        self.static_obstacles.append(obs)
        self._update_grid_for_obstacle(obs)
        return obs

    def clear_static_obstacles(self) -> None:
        """Clears all static obstacles and resets the grid map."""
        self.static_obstacles.clear()
        self._obstacle_counter = 0
        self.grid_map = np.zeros((self.grid_height, self.grid_width), dtype=bool)

    def _update_grid_for_obstacle(self, obs: StaticObstacle) -> None:
        """Updates internal boolean grid map for rapid A* spatial queries."""
        for j in range(self.grid_height):
            y = (j + 0.5) * self.resolution
            for i in range(self.grid_width):
                x = (i + 0.5) * self.resolution
                if obs.is_colliding_circle(x, y, self.resolution * 0.5):
                    self.grid_map[j, i] = True

    def recompute_grid_map(self) -> None:
        """Recomputes full grid map from current static obstacles."""
        self.grid_map = np.zeros((self.grid_height, self.grid_width), dtype=bool)
        for obs in self.static_obstacles:
            self._update_grid_for_obstacle(obs)

    def is_inside(self, x: float, y: float, margin: float = 0.0) -> bool:
        """Checks if a point is within environment bounds considering margin."""
        return (margin <= x <= self.width - margin) and (margin <= y <= self.height - margin)

    def is_collision_free(self, x: float, y: float, radius: float = 0.0) -> bool:
        """Checks if a circular footprint at (x, y) is collision-free with boundaries and static obstacles."""
        if not self.is_inside(x, y, radius):
            return False
        for obs in self.static_obstacles:
            if obs.is_colliding_circle(x, y, radius):
                return False
        return True

    def check_line_clearance(
        self,
        p1: Tuple[float, float],
        p2: Tuple[float, float],
        radius: float = 0.0,
        step_size: float = 0.2
    ) -> bool:
        """Checks if straight segment between p1 and p2 is collision-free."""
        x1, y1 = p1
        x2, y2 = p2
        length = float(np.hypot(x2 - x1, y2 - y1))
        if length == 0.0:
            return self.is_collision_free(x1, y1, radius)

        steps = max(2, int(np.ceil(length / step_size)))
        for k in range(steps + 1):
            alpha = k / steps
            x = x1 + alpha * (x2 - x1)
            y = y1 + alpha * (y2 - y1)
            if not self.is_collision_free(x, y, radius):
                return False
        return True

    def get_min_static_clearance(self, x: float, y: float) -> float:
        """Calculates minimum distance from (x, y) to any boundary or static obstacle."""
        d_bound = min(x, self.width - x, y, self.height - y)
        d_obs = min((obs.distance_to_point(x, y) for obs in self.static_obstacles), default=float("inf"))
        return float(min(d_bound, d_obs))

    def validate_point(self, x: float, y: float, radius: float = 0.45, name: str = "Point") -> Tuple[bool, str]:
        """Validates that a point is inside bounds and collision free."""
        if not self.is_inside(x, y, radius):
            return False, f"{name} ({x:.2f}, {y:.2f}) is outside environment boundaries [0, {self.width:.1f}] x [0, {self.height:.1f}]."
        for obs in self.static_obstacles:
            if obs.is_colliding_circle(x, y, radius):
                return False, f"{name} ({x:.2f}, {y:.2f}) overlaps static obstacle {obs.id} ({obs.type})."
        return True, "Valid"
