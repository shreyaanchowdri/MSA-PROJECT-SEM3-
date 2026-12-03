"""
Path tracking and pure pursuit guidance along global routes.
"""

from typing import Tuple, Optional
import numpy as np
from .global_planner import GlobalPath
from ..simulation.rover import RoverState


class PathTracker:
    """
    Pure Pursuit and heading alignment controller for following
    an arc-length parameterized GlobalPath.
    """

    def __init__(
        self,
        lookahead_distance: float = 1.5,
        min_lookahead: float = 0.8,
        k_speed: float = 0.5,
        v_desired: float = 1.2
    ):
        self.base_lookahead = float(lookahead_distance)
        self.min_lookahead = float(min_lookahead)
        self.k_speed = float(k_speed)
        self.v_desired = float(v_desired)

    def compute_control(
        self,
        rover_state: RoverState,
        path: GlobalPath,
        w_max: float = 1.2,
        v_desired: Optional[float] = None
    ) -> Tuple[float, float, float, float, Tuple[float, float]]:
        """
        Computes desired (v_cmd, w_cmd) using Pure Pursuit.
        Returns:
            v_cmd: target linear speed
            w_cmd: target angular speed
            progress_s: current arc-length progress
            cross_track_err: perpendicular distance to path
            lookahead_pt: (lx, ly) target pure-pursuit point
        """
        # 1. Project current pose onto path
        progress_s, cross_track_err, seg_idx, proj_pt = path.project_pose(rover_state.x, rover_state.y)

        # 2. Adaptive lookahead distance
        lookahead = max(self.min_lookahead, self.base_lookahead + self.k_speed * rover_state.v)

        # 3. Target point along path
        target_s = min(path.total_length, progress_s + lookahead)
        lookahead_pt = path.get_point_at_s(target_s)

        # 4. Pure pursuit steering geometry
        dx = lookahead_pt[0] - rover_state.x
        dy = lookahead_pt[1] - rover_state.y
        dist = float(np.hypot(dx, dy))

        if dist < 1e-4:
            return 0.0, 0.0, progress_s, cross_track_err, lookahead_pt

        target_angle = float(np.arctan2(dy, dx))
        alpha = RoverState._wrap_to_pi(target_angle - rover_state.theta)

        # Curvature: kappa = 2 * sin(alpha) / dist
        # w = v * kappa
        # Slow down smoothly on sharp turns; full speed on straightaways
        target_v = float(v_desired) if v_desired is not None else self.v_desired

        # For large heading errors (>90 deg), prioritize rapid in-place turning towards path
        if abs(alpha) > (np.pi / 2.0):
            v_cmd = min(target_v, 0.20)
            w_cmd = float(np.sign(alpha) * w_max)
        elif abs(alpha) > 0.8:
            v_cmd = min(target_v, target_v * 0.5 * max(0.2, float(np.cos(alpha))))
            w_cmd = float(np.clip(2.5 * alpha, -w_max, w_max))
        else:
            turn_slowdown = max(0.4, float(np.cos(alpha)))
            v_cmd = target_v * turn_slowdown
            w_cmd = float(np.clip((2.0 * v_cmd * np.sin(alpha)) / dist, -w_max, w_max))

        return v_cmd, w_cmd, progress_s, cross_track_err, lookahead_pt
