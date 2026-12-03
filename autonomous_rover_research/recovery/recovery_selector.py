"""
Multi-objective optimization and scoring for feasible recovery candidates.
"""

from typing import List, Tuple, Dict, Any, Optional
import numpy as np
from .candidate_generator import RecoveryCandidate
from ..simulation.obstacles import DynamicObstacle
from ..prediction.obstacle_tracker import ObstacleTracker
from ..prediction.uncertainty_estimator import PredictiveUncertaintyEstimator


class RecoverySelector:
    """
    Computes normalized multi-objective cost J(p) = w_d*D + w_r*R + w_u*U + w_p*P + w_s*S
    for each feasible recovery candidate.
    """

    def __init__(
        self,
        w_distance: float = 0.25,
        w_risk: float = 0.25,
        w_uncertainty: float = 0.15,
        w_progress: float = 0.25,
        w_switching: float = 0.10,
        max_search_dist: float = 12.0,
        sigma_risk: float = 1.5,
        max_uncertainty_bound: float = 3.0
    ):
        self.w_d = float(w_distance)
        self.w_r = float(w_risk)
        self.w_u = float(w_uncertainty)
        self.w_p = float(w_progress)
        self.w_s = float(w_switching)

        # Normalize weights if sum != 1.0
        w_sum = self.w_d + self.w_r + self.w_u + self.w_p + self.w_s
        if abs(w_sum - 1.0) > 1e-6 and w_sum > 0:
            self.w_d /= w_sum
            self.w_r /= w_sum
            self.w_u /= w_sum
            self.w_p /= w_sum
            self.w_s /= w_sum

        self.max_search_dist = float(max_search_dist)
        self.sigma_risk = float(sigma_risk)
        self.max_uncertainty_bound = float(max_uncertainty_bound)

        self.uncertainty_estimator = PredictiveUncertaintyEstimator()

    def score_candidates(
        self,
        feasible_candidates: List[RecoveryCandidate],
        departure_s: float,
        total_path_length: float,
        dynamic_obstacles: List[DynamicObstacle],
        tracker: ObstacleTracker,
        active_target_pos: Optional[Tuple[float, float]] = None
    ) -> List[RecoveryCandidate]:
        """
        Scores all feasible candidates, populates their normalized cost components,
        and sorts them in ascending order of total_cost.
        """
        if not feasible_candidates:
            return []

        remaining_length = max(0.1, total_path_length - departure_s)

        for cand in feasible_candidates:
            # 1. Normalized Distance Cost: D(p) in [0, 1]
            cand.cost_distance = float(np.clip(cand.dist_to_rover / self.max_search_dist, 0.0, 1.0))

            # 2. Predicted Collision Risk: R(p) in [0, 1]
            max_risk = 0.0
            max_unc = 0.0
            tau_arr = cand.est_arrival_time

            for obs in dynamic_obstacles:
                track = tracker.get_track(obs.id)
                if track is not None:
                    tau_pos = track.x[:2] + track.x[2:] * tau_arr
                    pred_ox, pred_oy = float(tau_pos[0]), float(tau_pos[1])
                    unc_metrics = self.uncertainty_estimator.get_position_uncertainty_metrics(track, tau_arr)
                    sigma_u = unc_metrics["sigma_max"]
                else:
                    pred_ox = obs.x + obs.vx * tau_arr
                    pred_oy = obs.y + obs.vy * tau_arr
                    sigma_u = 0.2 * tau_arr

                dist_to_obs = float(np.hypot(cand.x - pred_ox, cand.y - pred_oy))
                # Risk formula: exp(-dist^2 / (2 * sigma_risk^2))
                risk = float(np.exp(-(dist_to_obs ** 2) / (2.0 * (self.sigma_risk ** 2))))
                max_risk = max(max_risk, risk)
                max_unc = max(max_unc, sigma_u)

            cand.cost_risk = float(np.clip(max_risk, 0.0, 1.0))

            # 3. Normalized Predictive Uncertainty: U(p) in [0, 1]
            cand.cost_uncertainty = float(np.clip(max_unc / self.max_uncertainty_bound, 0.0, 1.0))

            # 4. Lost Progress Penalty: P(p) in [0, 1]
            # Higher penalty if candidate is close to departure_s (little forward progress)
            forward_progress = max(0.0, cand.progress_s - departure_s)
            cand.cost_progress = float(np.clip(1.0 - (forward_progress / remaining_length), 0.0, 1.0))

            # 5. Stability Switching Penalty: S(p) in {0, 1}
            if active_target_pos is not None:
                is_same_target = np.hypot(cand.x - active_target_pos[0], cand.y - active_target_pos[1]) < 0.2
                cand.cost_switching = 0.0 if is_same_target else 1.0
            else:
                cand.cost_switching = 0.0

            # Composite weighted objective
            cand.total_cost = (
                self.w_d * cand.cost_distance +
                self.w_r * cand.cost_risk +
                self.w_u * cand.cost_uncertainty +
                self.w_p * cand.cost_progress +
                self.w_s * cand.cost_switching
            )

        # Sort ascending by total_cost
        feasible_candidates.sort(key=lambda c: c.total_cost)
        return feasible_candidates
