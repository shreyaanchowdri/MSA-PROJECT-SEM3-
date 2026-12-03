"""
Stability management, hysteresis deadbands, and commitment dwell time.
"""

from typing import Optional, Tuple, List, Dict, Any
import numpy as np
from .candidate_generator import RecoveryCandidate


class StabilityManager:
    """
    Prevents high-frequency recovery target chattering via:
    1. Minimum target commitment dwell time (tau_commit)
    2. Hysteresis cost deadband (Delta J_hysteresis)
    3. Safety override triggers when active target becomes unsafe
    """

    def __init__(
        self,
        hysteresis_delta: float = 0.08,
        commit_duration: float = 1.2
    ):
        self.hysteresis_delta = float(hysteresis_delta)
        self.commit_duration = float(commit_duration)

        # Active state
        self.active_target: Optional[RecoveryCandidate] = None
        self.active_commit_time = 0.0

        # Performance metrics
        self.target_switch_count = 0
        self.unnecessary_switches_prevented = 0

    def select_stable_target(
        self,
        scored_feasible_candidates: List[RecoveryCandidate],
        sim_time: float
    ) -> Tuple[Optional[RecoveryCandidate], str]:
        """
        Determines whether to commit to the best candidate or maintain current target.
        Returns:
            committed_candidate: selected RecoveryCandidate or None
            decision_reason: explanatory tag for diagnostics and logging
        """
        if not scored_feasible_candidates:
            self.active_target = None
            return None, "NO_FEASIBLE_CANDIDATE"

        best_cand = scored_feasible_candidates[0]

        # First selection: no active target yet
        if self.active_target is None:
            self.active_target = best_cand
            self.active_commit_time = sim_time
            self.target_switch_count += 1
            return best_cand, "INITIAL_TARGET_SELECTED"

        # Check if active target is still in the feasible set
        active_in_feasible = next(
            (c for c in scored_feasible_candidates
             if np.hypot(c.x - self.active_target.x, c.y - self.active_target.y) < 0.2),
            None
        )

        # SAFETY OVERRIDE: Active target became unfeasible/unsafe
        if active_in_feasible is None:
            self.active_target = best_cand
            self.active_commit_time = sim_time
            self.target_switch_count += 1
            return best_cand, "SAFETY_OVERRIDE_ACTIVE_UNFEASIBLE"

        # If best candidate is the active target, retain it
        if active_in_feasible == best_cand:
            return self.active_target, "ACTIVE_TARGET_STILL_OPTIMAL"

        # COMMITMENT DWELL TIME CHECK
        dwell_time = sim_time - self.active_commit_time
        if dwell_time < self.commit_duration:
            self.unnecessary_switches_prevented += 1
            return self.active_target, f"COMMITMENT_DWELL_ACTIVE (elapsed={dwell_time:.2f}s < {self.commit_duration:.2f}s)"

        # HYSTERESIS DEADBAND CHECK
        cost_improvement = active_in_feasible.total_cost - best_cand.total_cost
        if cost_improvement < self.hysteresis_delta:
            self.unnecessary_switches_prevented += 1
            return self.active_target, f"HYSTERESIS_RETAINED (improvement={cost_improvement:.3f} < {self.hysteresis_delta:.3f})"

        # Meaningful improvement after dwell time: switch target
        self.active_target = best_cand
        self.active_commit_time = sim_time
        self.target_switch_count += 1
        return best_cand, f"DISCRETIONARY_SWITCH (improvement={cost_improvement:.3f} >= {self.hysteresis_delta:.3f})"

    def reset(self) -> None:
        self.active_target = None
        self.active_commit_time = 0.0
        self.target_switch_count = 0
        self.unnecessary_switches_prevented = 0
