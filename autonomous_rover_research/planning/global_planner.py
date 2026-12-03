"""
Global path generation: A* Grid Planning, Manual Waypoint Construction,
and Freehand Drawn Path Conversion.
"""

from typing import List, Tuple, Optional, Dict, Any
import numpy as np
import heapq
from ..simulation.environment import Environment


class GlobalPath:
    """Represents an ordered, arc-length parameterized global trajectory."""

    def __init__(self, waypoints: List[Tuple[float, float]]):
        if len(waypoints) < 2:
            raise ValueError("Global path must have at least 2 waypoints.")
        self.waypoints = [(float(x), float(y)) for x, y in waypoints]
        self.arc_lengths = self._compute_arc_lengths()
        self.total_length = self.arc_lengths[-1]

    def _compute_arc_lengths(self) -> List[float]:
        s = [0.0]
        for i in range(1, len(self.waypoints)):
            x0, y0 = self.waypoints[i - 1]
            x1, y1 = self.waypoints[i]
            ds = float(np.hypot(x1 - x0, y1 - y0))
            s.append(s[-1] + ds)
        return s

    def get_arc_length(self, index: int) -> float:
        """Returns cumulative arc-length at waypoint index."""
        idx = int(np.clip(index, 0, len(self.arc_lengths) - 1))
        return self.arc_lengths[idx]

    def get_nearest_index(self, x: float, y: float) -> int:
        """Returns index of closest waypoint to (x, y)."""
        dists = [np.hypot(wx - x, wy - y) for wx, wy in self.waypoints]
        return int(np.argmin(dists))

    def project_pose(self, x: float, y: float) -> Tuple[float, float, int, Tuple[float, float]]:
        """
        Projects point (x, y) onto path.
        Returns:
            progress_s: cumulative arc-length along path
            cross_track_err: perpendicular distance to path
            segment_idx: active segment index
            closest_point: (px, py) on path segment
        """
        best_dist = float("inf")
        best_s = 0.0
        best_seg = 0
        best_pt = self.waypoints[0]

        for i in range(len(self.waypoints) - 1):
            p1 = np.array(self.waypoints[i])
            p2 = np.array(self.waypoints[i + 1])
            seg_vec = p2 - p1
            seg_len_sq = np.dot(seg_vec, seg_vec)

            if seg_len_sq < 1e-8:
                continue

            pt = np.array([x, y])
            t = np.clip(np.dot(pt - p1, seg_vec) / seg_len_sq, 0.0, 1.0)
            proj = p1 + t * seg_vec
            dist = float(np.linalg.norm(pt - proj))

            if dist < best_dist:
                best_dist = dist
                best_seg = i
                best_pt = (float(proj[0]), float(proj[1]))
                best_s = self.arc_lengths[i] + t * float(np.sqrt(seg_len_sq))

        return best_s, best_dist, best_seg, best_pt

    def get_point_at_s(self, target_s: float) -> Tuple[float, float]:
        """Interpolates point on path at cumulative arc-length s."""
        target_s = float(np.clip(target_s, 0.0, self.total_length))
        for i in range(len(self.arc_lengths) - 1):
            if self.arc_lengths[i] <= target_s <= self.arc_lengths[i + 1]:
                ds = self.arc_lengths[i + 1] - self.arc_lengths[i]
                if ds < 1e-6:
                    return self.waypoints[i]
                alpha = (target_s - self.arc_lengths[i]) / ds
                x0, y0 = self.waypoints[i]
                x1, y1 = self.waypoints[i + 1]
                return (x0 + alpha * (x1 - x0), y0 + alpha * (y1 - y0))
        return self.waypoints[-1]

    def get_heading_at_s(self, target_s: float) -> float:
        """Returns path tangent orientation at cumulative distance s."""
        for i in range(len(self.arc_lengths) - 1):
            if self.arc_lengths[i] <= target_s <= self.arc_lengths[i + 1]:
                x0, y0 = self.waypoints[i]
                x1, y1 = self.waypoints[i + 1]
                return float(np.arctan2(y1 - y0, x1 - x0))
        x0, y0 = self.waypoints[-2]
        x1, y1 = self.waypoints[-1]
        return float(np.arctan2(y1 - y0, x1 - x0))


class AStarPlanner:
    """
    Grid-based A* planner operating on discretized continuous workspace.
    Enforces square/Chebyshev obstacle inflation for rectangular walls/corners,
    progressive fallback margins (1.8m -> 1.4m -> 1.0m -> 0.65m), start-cell
    snapping when standing inside inflation margins, and wall-safe line-of-sight pruning.
    """

    def __init__(self, env: Environment, rover_radius: float = 0.45, obstacle_inflation: float = 1.8):
        self.env = env
        self.rover_radius = rover_radius
        self.obstacle_inflation = obstacle_inflation

    def plan(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float]
    ) -> Optional[GlobalPath]:
        """Plans optimal collision-free path with progressive inflation margins."""
        sx, sy = start
        gx, gy = goal

        # Validate start and goal at physical center footprint (allow near-obstacle start snapping)
        valid_s, _ = self.env.validate_point(sx, sy, min(0.10, self.rover_radius), "Start")
        if not valid_s:
            # Snap start to nearest free point within 1.5m
            snapped_s = None
            for rad in (0.3, 0.6, 1.0, 1.5):
                for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
                    px = sx + rad * math.cos(ang)
                    py = sy + rad * math.sin(ang)
                    val_p, _ = self.env.validate_point(px, py, min(0.10, self.rover_radius), "SnapStart")
                    if val_p:
                        snapped_s = (px, py)
                        break
                if snapped_s is not None:
                    break
            if snapped_s is not None:
                start = snapped_s
            else:
                return None
        valid_g, _ = self.env.validate_point(gx, gy, min(0.10, self.rover_radius), "Goal")
        if not valid_g:
            # Physical collision at goal
            return None

        # Attempt search from preferred wide inflation down to safe clearance margins (0.70m >= barrier margin)
        margins_to_try = [max(self.obstacle_inflation, 1.8), 1.4, 1.0, 0.70, 0.35]
        for margin in margins_to_try:
            path = self._plan_with_inflation(start, goal, self.rover_radius + margin)
            if path is not None:
                return path

        return None

    def _is_cell_free(self, x: float, y: float, effective_radius: float) -> bool:
        """
        Evaluates clearance using Chebyshev (square) corner expansion for static rectangles
        and Euclidean expansion for circular pillars and boundaries.
        """
        # Map boundaries check
        if (x < effective_radius or x > self.env.width - effective_radius or
                y < effective_radius or y > self.env.height - effective_radius):
            return False

        for obs in self.env.static_obstacles:
            if obs.type == "rect":
                rx = obs.params["x"]
                ry = obs.params["y"]
                rw = obs.params["width"]
                rh = obs.params["height"]
                # Square/Chebyshev inflation expands the box uniformly by effective_radius
                if (rx - effective_radius <= x <= rx + rw + effective_radius and
                        ry - effective_radius <= y <= ry + rh + effective_radius):
                    return False
            elif obs.type == "circle":
                cx = obs.params["x"]
                cy = obs.params["y"]
                cr = obs.params["radius"]
                if (x - cx) ** 2 + (y - cy) ** 2 <= (cr + effective_radius) ** 2:
                    return False

        return True

    def _find_nearest_free_cell(
        self,
        start_cell: Tuple[int, int],
        effective_radius: float,
        max_search_dist_m: float = 2.0
    ) -> Optional[Tuple[int, int]]:
        """
        Snaps start cell to the nearest unoccupied neighbor within max_search_dist_m
        when start is only blocked by artificial obstacle inflation margin.
        """
        sx, sy = start_cell
        res = self.env.resolution
        max_r_cells = int(np.ceil(max_search_dist_m / res))

        best_cell = None
        best_dist_sq = float("inf")

        for dj in range(-max_r_cells, max_r_cells + 1):
            for di in range(-max_r_cells, max_r_cells + 1):
                ni, nj = sx + di, sy + dj
                if not (0 <= ni < self.env.grid_width and 0 <= nj < self.env.grid_height):
                    continue
                dist_m = float(np.hypot(di * res, dj * res))
                if dist_m > max_search_dist_m:
                    continue
                nx = (ni + 0.5) * res
                ny = (nj + 0.5) * res
                if self._is_cell_free(nx, ny, effective_radius):
                    if dist_m < best_dist_sq:
                        best_dist_sq = dist_m
                        best_cell = (ni, nj)

        return best_cell

    def _plan_with_inflation(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        effective_radius: float
    ) -> Optional[GlobalPath]:
        sx, sy = start
        gx, gy = goal

        start_idx = (
            int(np.clip(sx / self.env.resolution, 0, self.env.grid_width - 1)),
            int(np.clip(sy / self.env.resolution, 0, self.env.grid_height - 1))
        )
        goal_idx = (
            int(np.clip(gx / self.env.resolution, 0, self.env.grid_width - 1)),
            int(np.clip(gy / self.env.resolution, 0, self.env.grid_height - 1))
        )

        # Check start cell occupancy; if occupied only due to inflation margin, snap to free cell
        start_x_m = (start_idx[0] + 0.5) * self.env.resolution
        start_y_m = (start_idx[1] + 0.5) * self.env.resolution
        if not self._is_cell_free(start_x_m, start_y_m, effective_radius):
            snapped_start = self._find_nearest_free_cell(start_idx, effective_radius, max_search_dist_m=2.0)
            if snapped_start is not None:
                start_idx = snapped_start
            else:
                return None

        # Check goal cell occupancy; snap if occupied only due to inflation
        goal_x_m = (goal_idx[0] + 0.5) * self.env.resolution
        goal_y_m = (goal_idx[1] + 0.5) * self.env.resolution
        if not self._is_cell_free(goal_x_m, goal_y_m, effective_radius):
            snapped_goal = self._find_nearest_free_cell(goal_idx, effective_radius, max_search_dist_m=2.0)
            if snapped_goal is not None:
                goal_idx = snapped_goal
            else:
                return None

        actions = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, np.sqrt(2)), (-1, 1, np.sqrt(2)), (1, -1, np.sqrt(2)), (-1, -1, np.sqrt(2))
        ]

        open_set = []
        heapq.heappush(open_set, (0.0, start_idx))
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {start_idx: 0.0}

        def heuristic(idx: Tuple[int, int]) -> float:
            return float(np.hypot(idx[0] - goal_idx[0], idx[1] - goal_idx[1]))

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal_idx:
                raw_path = self._reconstruct_path(came_from, current)
                world_path = [(start[0], start[1])]
                for cx, cy in raw_path:
                    world_path.append((
                        (cx + 0.5) * self.env.resolution,
                        (cy + 0.5) * self.env.resolution
                    ))
                world_path.append((goal[0], goal[1]))

                pruned = self._prune_path(world_path, effective_radius)
                return GlobalPath(pruned)

            for dx, dy, cost in actions:
                neighbor = (current[0] + dx, current[1] + dy)
                if not (0 <= neighbor[0] < self.env.grid_width and 0 <= neighbor[1] < self.env.grid_height):
                    continue

                nx = (neighbor[0] + 0.5) * self.env.resolution
                ny = (neighbor[1] + 0.5) * self.env.resolution
                if not self._is_cell_free(nx, ny, effective_radius):
                    continue

                tentative_g = g_score[current] + cost * self.env.resolution
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(neighbor) * self.env.resolution
                    heapq.heappush(open_set, (f, neighbor))

        return None

    def _reconstruct_path(
        self,
        came_from: Dict[Tuple[int, int], Tuple[int, int]],
        current: Tuple[int, int]
    ) -> List[Tuple[int, int]]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    def _prune_path(self, waypoints: List[Tuple[float, float]], effective_radius: float) -> List[Tuple[float, float]]:
        """Line-of-sight shortcutting verifying obstacle clearance without cutting box corners."""
        if len(waypoints) <= 2:
            return waypoints

        pruned = [waypoints[0]]
        curr_idx = 0
        safety_radius = max(effective_radius * 0.70, self.rover_radius + 0.6)

        while curr_idx < len(waypoints) - 1:
            next_idx = len(waypoints) - 1
            while next_idx > curr_idx + 1:
                p1 = waypoints[curr_idx]
                p2 = waypoints[next_idx]
                if self.env.check_line_clearance(p1, p2, radius=safety_radius, step_size=0.15):
                    # Verify Chebyshev corner clearance
                    if self._check_chebyshev_line_clearance(p1, p2, min_margin=self.rover_radius + 0.6):
                        break
                next_idx -= 1
            pruned.append(waypoints[next_idx])
            curr_idx = next_idx
        return pruned

    def _check_chebyshev_line_clearance(
        self,
        p1: Tuple[float, float],
        p2: Tuple[float, float],
        min_margin: float = 1.05
    ) -> bool:
        """Verifies that line segment p1 -> p2 maintains min_margin from all static obstacle edges."""
        dist = float(np.hypot(p2[0] - p1[0], p2[1] - p1[1]))
        if dist < 1e-4:
            return True
        num_steps = max(3, int(np.ceil(dist / 0.15)))
        for s in np.linspace(0.0, 1.0, num_steps):
            x = p1[0] + s * (p2[0] - p1[0])
            y = p1[1] + s * (p2[1] - p1[1])
            for obs in self.env.static_obstacles:
                if obs.distance_to_point(x, y) < min_margin:
                    return False
        return True


class ManualWaypointPlanner:
    """Creates a global path from user-specified waypoints with validation."""

    def __init__(self, env: Environment, rover_radius: float = 0.45):
        self.env = env
        self.rover_radius = rover_radius

    def build_path(self, waypoints: List[Tuple[float, float]]) -> Tuple[Optional[GlobalPath], str]:
        if len(waypoints) < 2:
            return None, "Manual path requires at least 2 waypoints (Source and Destination)."

        for i, (wx, wy) in enumerate(waypoints):
            valid, msg = self.env.validate_point(wx, wy, self.rover_radius, f"Waypoint {i}")
            if not valid:
                return None, msg

        for i in range(len(waypoints) - 1):
            p1 = waypoints[i]
            p2 = waypoints[i + 1]
            if not self.env.check_line_clearance(p1, p2, self.rover_radius, step_size=0.2):
                return None, f"Segment between Waypoint {i} {p1} and Waypoint {i+1} {p2} intersects an obstacle or boundary."

        return GlobalPath(waypoints), "Valid manual path constructed."


class DrawnPathPlanner:
    """Converts a continuous freehand drawn stroke into a clean, validated GlobalPath."""

    def __init__(self, env: Environment, rover_radius: float = 0.45):
        self.env = env
        self.rover_radius = rover_radius

    def convert_drawn_stroke(
        self,
        stroke_points: List[Tuple[float, float]],
        resample_spacing: float = 1.0
    ) -> Tuple[Optional[GlobalPath], str]:
        if len(stroke_points) < 2:
            return None, "Drawn path must contain multiple stroke coordinates."

        # Filter duplicates and jitter
        filtered = [stroke_points[0]]
        for pt in stroke_points[1:]:
            if np.hypot(pt[0] - filtered[-1][0], pt[1] - filtered[-1][1]) > 0.1:
                filtered.append(pt)

        if len(filtered) < 2:
            return None, "Drawn stroke length is too short."

        # Resample uniformly
        raw_path = GlobalPath(filtered)
        num_samples = max(2, int(np.ceil(raw_path.total_length / resample_spacing)))
        sample_s = np.linspace(0.0, raw_path.total_length, num_samples)
        resampled_pts = [raw_path.get_point_at_s(s) for s in sample_s]

        # Validate against environment
        for i, pt in enumerate(resampled_pts):
            valid, msg = self.env.validate_point(pt[0], pt[1], self.rover_radius, f"Drawn point {i}")
            if not valid:
                return None, f"Drawn path is invalid: {msg}"

        for i in range(len(resampled_pts) - 1):
            if not self.env.check_line_clearance(resampled_pts[i], resampled_pts[i + 1], self.rover_radius, 0.2):
                return None, f"Drawn path segment {i} intersects an obstacle."

        return GlobalPath(resampled_pts), "Successfully converted and validated drawn path."
