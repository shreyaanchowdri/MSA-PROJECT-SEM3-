"""
Hard feasibility filtering for recovery candidates.
"""

from typing import List, Tuple, Dict, Any, Optional
import numpy as np
from .candidate_generator import RecoveryCandidate
from ..simulation.environment import Environment
from ..simulation.obstacles import DynamicObstacle
from ..prediction.obstacle_tracker import ObstacleTracker
from ..prediction.uncertainty_estimator import PredictiveUncertaintyEstimator
from ..prediction.reliability_monitor import PredictionReliabilityMonitor


class RecoveryFeasibilityChecker:
    """
    Applies strict kinematic, static, and dynamic collision filters to recovery candidates.
    A candidate is rejected if it violates any safety or kinematic boundary.
    """

    def __init__(
        self,
        rover_radius: float = 0.45,
        safety_margin: float = 0.25,
        max_turn_angle: float = 1.8,  # ~103 degrees
        gamma_risk: float = 2.0
    ):
        self.rover_radius = float(rover_radius)
        self.safety_margin = float(safety_margin)
        self.max_turn_angle = float(max_turn_angle)
        self.gamma_risk = float(gamma_risk)

        self.uncertainty_estimator = PredictiveUncertaintyEstimator(confidence_scale=gamma_risk)

    def filter_candidates(
        self,
        candidates: List[RecoveryCandidate],
        rover_pos: Tuple[float, float],
        departure_s: float,
        env: Environment,
        dynamic_obstacles: List[DynamicObstacle],
        tracker: ObstacleTracker,
        reliability_monitor: PredictionReliabilityMonitor,
        current_s: Optional[float] = None,
        global_path: Optional[Any] = None
    ) -> List[RecoveryCandidate]:
        """
        Evaluates and filters candidates. Modifies candidate.is_feasible and
        candidate.rejection_reason in place. Returns list of feasible candidates.
        Enforces:
        1. Monotonic forward progress beyond both departure_s and current_s.
        2. Strict >= 2.2m clearance from any static wall or pillar edge.
        3. >= 5.0m clear runway along Cyan route immediately ahead of p*.
        4. Kinematic turning limits and >= 3.5m dynamic obstacle clearance currently and at arrival time.
        5. Clear 4.0m Cyan route segment following p*.
        """
        feasible_list: List[RecoveryCandidate] = []
        min_allowed_s = float(departure_s)
        if current_s is not None:
            min_allowed_s = max(min_allowed_s, float(current_s))

        for cand in candidates:
            # 1. Hard Monotonic Forward Progress Check
            if cand.progress_s <= min_allowed_s:
                cand.is_feasible = False
                cand.rejection_reason = "NEGATIVE_PROGRESS (behind departure or current position)"
                continue

            # 2. Strict Static-Obstacle Clearance Filter (>= 2.2m from any static wall or pillar)
            if hasattr(env, 'static_obstacles') and len(env.static_obstacles) > 0:
                d_static = min((obs.distance_to_point(cand.x, cand.y) for obs in env.static_obstacles), default=float("inf"))
                if d_static < 2.2:
                    cand.is_feasible = False
                    cand.rejection_reason = f"STATIC_OBSTACLE_PROXIMITY (dist={d_static:.2f}m < 2.2m)"
                    continue

                # 3. >= 5.0m clear runway immediately ahead of p* along Cyan path
                if global_path is not None:
                    end_runway = min(global_path.total_length, cand.progress_s + 5.0)
                    if end_runway > cand.progress_s:
                        runway_clear = True
                        s_vals = np.linspace(cand.progress_s, end_runway, 6)
                        for s_chk in s_vals:
                            p_chk = global_path.get_point_at_s(s_chk)
                            req_clr = 1.5 if (global_path.total_length - s_chk) < 0.5 else 2.2
                            d_chk = min((o.distance_to_point(p_chk[0], p_chk[1]) for o in env.static_obstacles), default=float("inf"))
                            if d_chk < req_clr:
                                runway_clear = False
                                break
                        if not runway_clear:
                            cand.is_feasible = False
                            cand.rejection_reason = "OBSTRUCTED_RUNWAY_AHEAD (< 5.0m clear path ahead of p*)"
                            continue

            # 4. Kinematic Turning Limit Check
            if cand.heading_diff > self.max_turn_angle:
                cand.is_feasible = False
                cand.rejection_reason = f"EXCESSIVE_TURN ({np.degrees(cand.heading_diff):.1f}° > {np.degrees(self.max_turn_angle):.1f}°)"
                continue

            # 5. Static Obstacle Clearance Along Direct Arc to Candidate
            static_clear = env.check_line_clearance(
                rover_pos,
                cand.position,
                radius=self.rover_radius + self.safety_margin,
                step_size=0.25
            )
            if not static_clear:
                cand.is_feasible = False
                cand.rejection_reason = "STATIC_OBSTACLE_INTERSECTION"
                continue

            # 6. Dynamic Collision & Separation Check (>= 3.5m threshold)
            dynamic_safe = True
            tau_arr = cand.est_arrival_time

            for obs in dynamic_obstacles:
                is_unpred = (
                    getattr(obs, 'pattern', '') in ('random', 'unpredictable') or
                    getattr(obs, 'is_unpredictable', False)
                )
                min_cand_sep = 4.5 if is_unpred else 3.5

                # Current distance to candidate must be >= 3.5m (or 4.5m if unpredictable)
                d_curr = float(np.hypot(cand.x - obs.x, cand.y - obs.y))
                if d_curr < min_cand_sep:
                    dynamic_safe = False
                    cand.is_feasible = False
                    cand.rejection_reason = f"DYNAMIC_COLLISION (Obstacle {obs.id} proximity dist={d_curr:.2f}m < {min_cand_sep:.2f}m)"
                    break

                track = tracker.get_track(obs.id)
                if track is not None:
                    # Use Kalman prediction
                    tau_pos = track.x[:2] + track.x[2:] * tau_arr
                    pred_ox, pred_oy = float(tau_pos[0]), float(tau_pos[1])
                    unc_metrics = self.uncertainty_estimator.get_position_uncertainty_metrics(track, tau_arr)
                    sigma_u = unc_metrics["sigma_max"]
                    rel = reliability_monitor.get_reliability(obs.id)
                else:
                    # Fallback to linear extrapolation
                    pred_ox = obs.x + obs.vx * tau_arr
                    pred_oy = obs.y + obs.vy * tau_arr
                    sigma_u = 0.2 * tau_arr
                    rel = 1.0

                # Adaptive uncertainty-scaled safety radius (at least 3.5m, or 4.5m if unpredictable)
                r_safe = max(
                    min_cand_sep,
                    self.rover_radius +
                    obs.radius +
                    self.safety_margin +
                    (self.gamma_risk * sigma_u / max(0.1, rel))
                )

                dist_to_pred_obs = float(np.hypot(cand.x - pred_ox, cand.y - pred_oy))
                if dist_to_pred_obs < r_safe:
                    dynamic_safe = False
                    cand.is_feasible = False
                    cand.rejection_reason = f"DYNAMIC_COLLISION (Obstacle {obs.id} at tau={tau_arr:.1f}s, dist={dist_to_pred_obs:.2f}m < {r_safe:.2f}m)"
                    break

                # Check 4.0m Cyan segment following candidate
                if global_path is not None:
                    s_seg_end = min(global_path.total_length, cand.progress_s + 4.0)
                    seg_blocked = False
                    for s_fwd in np.linspace(cand.progress_s, s_seg_end, 5):
                        p_fwd = global_path.get_point_at_s(s_fwd)
                        if np.hypot(p_fwd[0] - pred_ox, p_fwd[1] - pred_oy) < 2.5:
                            seg_blocked = True
                            break
                    if seg_blocked:
                        dynamic_safe = False
                        cand.is_feasible = False
                        cand.rejection_reason = f"DYNAMIC_BLOCKS_CYAN_SEGMENT (Obstacle {obs.id} near post-p* route)"
                        break

            if dynamic_safe:
                cand.is_feasible = True
                cand.rejection_reason = "FEASIBLE"
                feasible_list.append(cand)

        return feasible_list
