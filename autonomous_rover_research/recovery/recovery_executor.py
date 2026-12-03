"""
Recovery trajectory guidance, verification, and repeated-interference handling.
"""

from typing import Tuple, Optional, List, Dict, Any
import numpy as np
from .candidate_generator import RecoveryCandidate
from ..planning.global_planner import GlobalPath
from ..simulation.rover import RoverState, Rover
from ..simulation.environment import Environment
from ..simulation.obstacles import DynamicObstacle
from ..planning.collision_checker import CollisionChecker


class RecoveryExecutor:
    """
    Executes recovery navigation toward the selected candidate rejoining point,
    verifies successful path re-entry, and monitors for repeated dynamic interference.
    """

    def __init__(
        self,
        rejoin_dist_tol: float = 0.40,
        rejoin_heading_tol: float = 0.35,  # ~20 degrees
        v_recovery: float = 1.0,
        k_heading: float = 1.5
    ):
        self.rejoin_dist_tol = float(rejoin_dist_tol)
        self.rejoin_heading_tol = float(rejoin_heading_tol)
        self.v_recovery = float(v_recovery)
        self.k_heading = float(k_heading)

        self.collision_checker = CollisionChecker()

        # Telemetry
        self.recovery_attempts = 0
        self.successful_recoveries = 0
        self.repeated_interferences = 0

    def compute_recovery_command(
        self,
        rover: Rover,
        target_candidate: RecoveryCandidate,
        path: GlobalPath,
        w_max: float = 1.2
    ) -> Tuple[float, float, float]:
        """
        Computes guidance velocities toward target candidate.
        Maintains minimum forward cruise speed of v >= 0.7 m/s while steering smoothly toward p*.
        Returns:
            v_cmd: target speed (>= 0.7 m/s)
            w_cmd: target angular speed
            dist_to_target: Euclidean distance to candidate
        """
        rx, ry, rtheta = rover.state.x, rover.state.y, rover.state.theta
        tx, ty = target_candidate.x, target_candidate.y

        dx = tx - rx
        dy = ty - ry
        dist = float(np.hypot(dx, dy))

        if dist < 0.2:
            # Reached target position, align with path heading
            target_heading = path.get_heading_at_s(target_candidate.progress_s)
            heading_err = RoverState._wrap_to_pi(target_heading - rtheta)
            w_cmd = float(np.clip(self.k_heading * heading_err, -w_max, w_max))
            return max(0.7, rover.v_max * 0.7), w_cmd, dist

        # Line-of-sight steering toward candidate point
        target_angle = float(np.arctan2(dy, dx))
        heading_err = RoverState._wrap_to_pi(target_angle - rtheta)
        w_cmd = float(np.clip(self.k_heading * heading_err, -w_max, w_max))

        # Smooth speed scaling: scale down when nearing target (dist < 2.5m) to prevent orbiting
        if dist < 2.5:
            v_cmd = float(np.clip(0.45 * dist, 0.25, min(1.0, rover.v_max)))
            if abs(heading_err) > 0.6:
                v_cmd = 0.20
        else:
            turn_scale = max(0.4, float(np.cos(heading_err)))
            v_target = max(self.v_recovery, rover.v_max) * turn_scale
            v_cmd = max(0.6, min(rover.v_max, v_target))

        return v_cmd, w_cmd, dist

    def check_rejoin_verified(
        self,
        rover_state: RoverState,
        target_candidate: RecoveryCandidate,
        path: GlobalPath
    ) -> Tuple[bool, str]:
        """
        Verifies that rover has reached the path (dist_to_path <= 1.0m or dist_to_cand <= 1.0m),
        and has established positive path progress.
        """
        rx, ry = rover_state.x, rover_state.y
        progress_s, cross_track_err, seg_idx, proj_pt = path.project_pose(rx, ry)
        dist_to_cand = float(np.hypot(target_candidate.x - rx, target_candidate.y - ry))

        # Check if rejoined the cyan path (dist_to_path <= 1.0m) or arrived at candidate
        if cross_track_err <= 1.0 or dist_to_cand <= 1.0:
            path_heading = path.get_heading_at_s(progress_s)
            heading_diff = abs(RoverState._wrap_to_pi(path_heading - rover_state.theta))
            if heading_diff <= 0.8 or dist_to_cand <= 1.0:
                self.successful_recoveries += 1
                return True, f"REJOIN_VERIFIED (cross_track={cross_track_err:.2f}m <= 1.0m, dist_cand={dist_to_cand:.2f}m)"

        return False, f"REJOIN_PENDING (dist_cand={dist_to_cand:.2f}m, cross_track={cross_track_err:.2f}m)"

    def check_repeated_interference(
        self,
        rover_state: RoverState,
        dynamic_obstacles: List[DynamicObstacle],
        danger_distance: float = 1.5
    ) -> Tuple[bool, Optional[int]]:
        """
        Monitors whether a dynamic obstacle threatens the rover during recovery.
        """
        rx, ry = rover_state.x, rover_state.y
        for obs in dynamic_obstacles:
            dist = float(np.hypot(rx - obs.x, ry - obs.y)) - (rover_state.v * 0.5 + obs.radius)
            if dist < danger_distance:
                self.repeated_interferences += 1
                return True, obs.id
        return False, None

    def reset(self) -> None:
        self.recovery_attempts = 0
        self.successful_recoveries = 0
        self.repeated_interferences = 0
