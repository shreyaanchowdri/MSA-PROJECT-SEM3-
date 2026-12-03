"""
Evaluation metrics computation for autonomous navigation trials.
Implements the 15 performance metrics mandated by Part 11.
"""

from typing import Dict, Any, List, Optional
import numpy as np


class PerformanceMetrics:
    """Computes and stores the 15 standard navigation benchmark metrics for a trial."""

    METRIC_NAMES = {
        "goal_success": "Goal Success Rate (binary 0/1)",
        "collision": "Collision Rate (binary 0/1)",
        "min_clearance": "Minimum Obstacle Clearance (m)",
        "path_length": "Actual Traveled Path Length (m)",
        "travel_time": "Total Travel Time (s)",
        "max_deviation": "Maximum Path Deviation (m)",
        "recovery_success": "Recovery Success Rate (binary 0/1)",
        "recovery_time": "Total Recovery Duration (s)",
        "recovery_attempts": "Number of Recovery Attempts",
        "target_switches": "Target Switches Count",
        "unnecessary_switches_prevented": "Unnecessary Switches Prevented",
        "emergency_stops": "Emergency Braking Count",
        "replanning_frequency": "Replanning Count",
        "mean_comp_time_ms": "Mean Computation Time (ms/step)",
        "max_comp_time_ms": "Worst-case Computation Time (ms/step)"
    }

    def __init__(
        self,
        trial_id: str,
        algorithm_id: str,
        scenario_id: str,
        seed: int,
        goal_success: bool,
        collision: bool,
        min_clearance: float,
        path_length: float,
        travel_time: float,
        max_deviation: float,
        recovery_success: bool,
        recovery_time: float,
        recovery_attempts: int,
        target_switches: int,
        unnecessary_switches_prevented: int,
        emergency_stops: int,
        replanning_count: int,
        step_times_ms: List[float]
    ):
        self.trial_id = trial_id
        self.algorithm_id = algorithm_id
        self.scenario_id = scenario_id
        self.seed = int(seed)

        # 1. Goal success rate (0 or 1)
        self.goal_success = 1.0 if goal_success else 0.0
        # 2. Collision rate (0 or 1)
        self.collision = 1.0 if collision else 0.0
        # 3. Minimum obstacle clearance (meters)
        self.min_clearance = float(min_clearance)
        # 4. Actual path length (meters)
        self.path_length = float(path_length)
        # 5. Travel time (seconds)
        self.travel_time = float(travel_time)
        # 6. Maximum deviation (meters)
        self.max_deviation = float(max_deviation)
        # 7. Recovery success rate (0 or 1)
        self.recovery_success = 1.0 if recovery_success else 0.0
        # 8. Total recovery time (seconds)
        self.recovery_time = float(recovery_time)
        # 9. Number of recovery attempts
        self.recovery_attempts = int(recovery_attempts)
        # 10. Number of target switches
        self.target_switches = int(target_switches)
        # 11. Unnecessary switches prevented
        self.unnecessary_switches_prevented = int(unnecessary_switches_prevented)
        # 12. Emergency stops
        self.emergency_stops = int(emergency_stops)
        # 13. Replanning frequency
        self.replanning_frequency = int(replanning_count)

        # Computation time metrics
        if step_times_ms:
            # 14. Mean computation time (ms)
            self.mean_comp_time_ms = float(np.mean(step_times_ms))
            # 15. Worst-case computation time (ms)
            self.max_comp_time_ms = float(np.max(step_times_ms))
        else:
            self.mean_comp_time_ms = 0.0
            self.max_comp_time_ms = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "trial_id": self.trial_id,
            "algorithm_id": self.algorithm_id,
            "scenario_id": self.scenario_id,
            "seed": self.seed,
            "goal_success": self.goal_success,
            "collision": self.collision,
            "min_clearance": round(self.min_clearance, 3),
            "path_length": round(self.path_length, 2),
            "travel_time": round(self.travel_time, 2),
            "max_deviation": round(self.max_deviation, 3),
            "recovery_success": self.recovery_success,
            "recovery_time": round(self.recovery_time, 2),
            "recovery_attempts": self.recovery_attempts,
            "target_switches": self.target_switches,
            "unnecessary_switches_prevented": self.unnecessary_switches_prevented,
            "emergency_stops": self.emergency_stops,
            "replanning_frequency": self.replanning_frequency,
            "mean_comp_time_ms": round(self.mean_comp_time_ms, 2),
            "max_comp_time_ms": round(self.max_comp_time_ms, 2)
        }
