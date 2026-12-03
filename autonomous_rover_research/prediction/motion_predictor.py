"""
Obstacle trajectory motion predictor over future time horizons.
"""

from typing import List, Tuple, Dict, Optional
import numpy as np
from .obstacle_tracker import KalmanFilterTrack


class MotionPredictor:
    """Computes future dynamic obstacle state rollouts over a specified time horizon."""

    def __init__(self, horizon: float = 4.0, dt_pred: float = 0.2):
        self.horizon = float(horizon)
        self.dt_pred = float(dt_pred)
        self.num_steps = int(np.ceil(self.horizon / self.dt_pred))

    def predict_track_trajectory(
        self,
        track: KalmanFilterTrack
    ) -> List[Tuple[float, float, float]]:
        """
        Rolls out predicted (tau, pred_x, pred_y) for track over horizon.
        """
        predictions = []
        x_state = track.x.copy()

        # Step transition matrix for prediction dt
        F_step = np.array([
            [1.0, 0.0, self.dt_pred, 0.0],
            [0.0, 1.0, 0.0, self.dt_pred],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

        for step in range(1, self.num_steps + 1):
            x_state = F_step @ x_state
            tau = step * self.dt_pred
            predictions.append((tau, float(x_state[0]), float(x_state[1])))

        return predictions

    def predict_state_at_tau(
        self,
        track: KalmanFilterTrack,
        tau: float
    ) -> Tuple[float, float, float, float]:
        """
        Directly projects state forward by tau seconds.
        Returns: (pred_x, pred_y, pred_vx, pred_vy)
        """
        F_tau = np.array([
            [1.0, 0.0, tau, 0.0],
            [0.0, 1.0, 0.0, tau],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)
        x_future = F_tau @ track.x
        return float(x_future[0]), float(x_future[1]), float(x_future[2]), float(x_future[3])
