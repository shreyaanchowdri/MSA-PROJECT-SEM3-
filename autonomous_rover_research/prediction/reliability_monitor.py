"""
Online prediction error tracking, residual monitoring, and prediction reliability estimation.
"""

from typing import Dict, List, Tuple, Optional
import numpy as np
from .obstacle_tracker import KalmanFilterTrack


class PredictionReliabilityMonitor:
    """
    Monitors historical prediction errors and computes the Prediction Reliability
    Coefficient Lambda(t) in (0, 1] to scale safety boundaries under maneuvering targets.
    """

    def __init__(
        self,
        window_size: int = 10,
        nominal_sensor_noise: float = 0.15,
        maneuver_threshold: float = 0.5
    ):
        self.window_size = int(window_size)
        self.sigma_ref = float(nominal_sensor_noise)
        self.maneuver_threshold = float(maneuver_threshold)

        # Map obstacle_id -> list of historical residuals
        self.residuals: Dict[int, List[float]] = {}
        # Map obstacle_id -> latest reliability score
        self.reliability: Dict[int, float] = {}

    def update_residual(self, obs_id: int, residual: float) -> float:
        """
        Records new observation residual e_t = ||z_actual - z_pred|| and updates Lambda(t).
        """
        if obs_id not in self.residuals:
            self.residuals[obs_id] = []

        self.residuals[obs_id].append(float(residual))
        if len(self.residuals[obs_id]) > self.window_size:
            self.residuals[obs_id].pop(0)

        # Rolling window mean error
        mean_err = float(np.mean(self.residuals[obs_id]))

        # Reliability Lambda(t) = exp(-mean_err / sigma_ref)
        rel = float(np.exp(-mean_err / max(0.01, self.sigma_ref)))
        rel_clamped = float(np.clip(rel, 0.05, 1.0))
        self.reliability[obs_id] = rel_clamped
        return rel_clamped

    def get_reliability(self, obs_id: int) -> float:
        """Returns current reliability coefficient for obstacle (defaults to 1.0 if new)."""
        return self.reliability.get(obs_id, 1.0)

    def get_mean_error(self, obs_id: int) -> float:
        """Returns rolling-window mean prediction error in meters."""
        if obs_id in self.residuals and self.residuals[obs_id]:
            return float(np.mean(self.residuals[obs_id]))
        return 0.0

    def is_maneuvering(self, obs_id: int) -> bool:
        """Flags sudden obstacle maneuvers when residual exceeds threshold."""
        return self.get_mean_error(obs_id) > self.maneuver_threshold

    def reset(self) -> None:
        self.residuals.clear()
        self.reliability.clear()
