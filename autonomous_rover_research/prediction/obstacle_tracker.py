"""
Multi-target Kalman Filter for dynamic obstacle tracking and state estimation.
"""

from typing import Dict, List, Tuple, Optional
import numpy as np


class KalmanFilterTrack:
    """4-state Linear Kalman Filter tracking [x, y, vx, vy]^T."""

    def __init__(
        self,
        track_id: int,
        initial_pos: Tuple[float, float],
        dt: float = 0.1,
        process_noise_q: float = 0.1,
        measurement_noise_r: float = 0.15
    ):
        self.id = track_id
        self.dt = float(dt)

        # State vector: [x, y, vx, vy]^T
        self.x = np.array([initial_pos[0], initial_pos[1], 0.0, 0.0], dtype=float)

        # Covariance matrix P
        self.P = np.diag([0.5, 0.5, 1.0, 1.0]).astype(float)

        # State transition matrix F
        self.F = np.array([
            [1.0, 0.0, self.dt, 0.0],
            [0.0, 1.0, 0.0, self.dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)

        # Measurement matrix H
        self.H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0]
        ], dtype=float)

        # Process noise covariance Q
        dt2 = (self.dt ** 2) / 2.0
        dt3 = (self.dt ** 3) / 3.0
        self.Q = process_noise_q * np.array([
            [dt3, 0.0, dt2, 0.0],
            [0.0, dt3, 0.0, dt2],
            [dt2, 0.0, self.dt, 0.0],
            [0.0, dt2, 0.0, self.dt]
        ], dtype=float)

        # Measurement noise covariance R
        self.R = np.diag([measurement_noise_r ** 2, measurement_noise_r ** 2]).astype(float)

        # Residual history for error and reliability tracking
        self.last_residual = 0.0
        self.residual_history: List[float] = []

    def predict(self) -> np.ndarray:
        """Predicts state and covariance forward by dt."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        return self.x.copy()

    def update(self, measurement: Tuple[float, float]) -> np.ndarray:
        """Updates state with observed (zx, zy) measurement."""
        z = np.array([measurement[0], measurement[1]], dtype=float)
        # Innovation / residual
        y = z - (self.H @ self.x)
        self.last_residual = float(np.linalg.norm(y))
        self.residual_history.append(self.last_residual)
        if len(self.residual_history) > 30:
            self.residual_history.pop(0)

        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R
        # Kalman gain
        K = self.P @ self.H.T @ np.linalg.inv(S)

        # State update
        self.x = self.x + K @ y
        # Joseph form or standard covariance update
        I = np.eye(4)
        self.P = (I - K @ self.H) @ self.P
        return self.x.copy()

    @property
    def position(self) -> Tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self) -> Tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def speed(self) -> float:
        return float(np.hypot(self.x[2], self.x[3]))


class ObstacleTracker:
    """Manages active Kalman tracks for all sensed dynamic obstacles."""

    def __init__(
        self,
        dt: float = 0.1,
        process_noise: float = 0.1,
        measurement_noise: float = 0.15
    ):
        self.dt = float(dt)
        self.process_noise = float(process_noise)
        self.measurement_noise = float(measurement_noise)
        self.tracks: Dict[int, KalmanFilterTrack] = {}

    def update(self, observed_obstacles: List[Tuple[int, float, float]]) -> None:
        """
        Updates tracks with current frame sensor observations.
        observed_obstacles: List of (obstacle_id, obs_x, obs_y).
        """
        active_ids = set()
        for obs_id, ox, oy in observed_obstacles:
            active_ids.add(obs_id)
            if obs_id not in self.tracks:
                # Initialize new track
                self.tracks[obs_id] = KalmanFilterTrack(
                    track_id=obs_id,
                    initial_pos=(ox, oy),
                    dt=self.dt,
                    process_noise_q=self.process_noise,
                    measurement_noise_r=self.measurement_noise
                )
            else:
                self.tracks[obs_id].predict()
                self.tracks[obs_id].update((ox, oy))

        # Remove stale tracks
        for dead_id in list(self.tracks.keys()):
            if dead_id not in active_ids:
                del self.tracks[dead_id]

    def get_track(self, obs_id: int) -> Optional[KalmanFilterTrack]:
        return self.tracks.get(obs_id)

    def reset(self) -> None:
        self.tracks.clear()
