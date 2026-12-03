"""
Predictive uncertainty modeling and covariance matrix propagation over time horizons.
"""

from typing import Tuple, Dict, Any, List
import numpy as np
from .obstacle_tracker import KalmanFilterTrack


class PredictiveUncertaintyEstimator:
    """
    Estimates time-growing covariance ellipsoids and maximum position uncertainty bounds
    for dynamic obstacles over arbitrary lookahead horizons tau.
    """

    def __init__(self, process_noise_q: float = 0.1, confidence_scale: float = 2.0):
        self.q = float(process_noise_q)
        self.gamma = float(confidence_scale)  # 2.0 corresponds to ~95.4% confidence ellipse

    def compute_covariance_at_tau(
        self,
        track: KalmanFilterTrack,
        tau: float
    ) -> np.ndarray:
        """
        Computes 4x4 covariance matrix Sigma(tau) = F(tau) P F(tau)^T + Q(tau).
        """
        tau = max(0.0, float(tau))
        F_tau = np.array([
            [1.0, 0.0, tau, 0.0],
            [0.0, 1.0, 0.0, tau],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

        # Integrated continuous white noise process covariance over duration tau
        tau2 = (tau ** 2) / 2.0
        tau3 = (tau ** 3) / 3.0
        Q_tau = self.q * np.array([
            [tau3, 0.0, tau2, 0.0],
            [0.0, tau3, 0.0, tau2],
            [tau2, 0.0, tau, 0.0],
            [0.0, tau2, 0.0, tau]
        ], dtype=float)

        sigma_full = F_tau @ track.P @ F_tau.T + Q_tau
        return sigma_full

    def get_position_uncertainty_metrics(
        self,
        track: KalmanFilterTrack,
        tau: float
    ) -> Dict[str, float]:
        """
        Extracts 2D position uncertainty ellipse parameters:
        - sigma_max: maximum standard deviation along principal axis
        - semi_major: confidence scaled semi-major axis (gamma * sqrt(lambda_1))
        - semi_minor: confidence scaled semi-minor axis (gamma * sqrt(lambda_2))
        - orientation: angle of principal axis in radians
        - trace: sum of variances
        """
        sigma_full = self.compute_covariance_at_tau(track, tau)
        sigma_pos = sigma_full[:2, :2]

        eigenvals, eigenvecs = np.linalg.eigh(sigma_pos)
        # Sort descending
        idx = np.argsort(eigenvals)[::-1]
        eigenvals = eigenvals[idx]
        eigenvecs = eigenvecs[:, idx]

        lambda1 = max(1e-6, float(eigenvals[0]))
        lambda2 = max(1e-6, float(eigenvals[1]))

        sigma_max = float(np.sqrt(lambda1))
        semi_major = self.gamma * sigma_max
        semi_minor = self.gamma * float(np.sqrt(lambda2))

        # Angle of major eigenvector
        orientation = float(np.arctan2(eigenvecs[1, 0], eigenvecs[0, 0]))
        trace = float(np.trace(sigma_pos))

        return {
            "sigma_max": sigma_max,
            "semi_major": semi_major,
            "semi_minor": semi_minor,
            "orientation": orientation,
            "trace": trace
        }
