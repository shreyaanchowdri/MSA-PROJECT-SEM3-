"""
Unit tests for Obstacle Tracking, Kalman Filter, Motion Prediction, and Uncertainty.
"""

import pytest
import numpy as np
from autonomous_rover_research.prediction.obstacle_tracker import ObstacleTracker, KalmanFilterTrack
from autonomous_rover_research.prediction.motion_predictor import MotionPredictor
from autonomous_rover_research.prediction.uncertainty_estimator import PredictiveUncertaintyEstimator
from autonomous_rover_research.prediction.reliability_monitor import PredictionReliabilityMonitor


def test_kalman_filter_tracking():
    tracker = ObstacleTracker(dt=0.1)
    # Simulate an obstacle moving linearly along x at 1.0 m/s: x(t) = 10 + 1.0*t
    obs_id = 1
    true_x = 10.0
    true_y = 15.0
    vx = 1.0

    for step in range(20):
        t = step * 0.1
        noisy_x = true_x + vx * t + np.random.normal(0.0, 0.05)
        tracker.update([(obs_id, noisy_x, true_y)])

    track = tracker.get_track(obs_id)
    assert track is not None
    assert pytest.approx(track.position[0], abs=0.2) == true_x + vx * 1.9
    assert pytest.approx(track.position[1], abs=0.2) == true_y
    assert pytest.approx(track.velocity[0], abs=0.3) == 1.0
    assert pytest.approx(track.velocity[1], abs=0.3) == 0.0


def test_motion_prediction_rollout():
    track = KalmanFilterTrack(track_id=1, initial_pos=(10.0, 10.0), dt=0.1)
    track.x[2] = 1.0  # vx = 1.0 m/s
    track.x[3] = 0.0

    predictor = MotionPredictor(horizon=3.0, dt_pred=0.5)
    traj = predictor.predict_track_trajectory(track)

    assert len(traj) == 6
    # Final step at tau=3.0s: x should be 10 + 3.0*1 = 13.0
    last_tau, last_x, last_y = traj[-1]
    assert pytest.approx(last_tau, rel=1e-3) == 3.0
    assert pytest.approx(last_x, rel=1e-2) == 13.0
    assert pytest.approx(last_y, rel=1e-2) == 10.0


def test_covariance_growth_over_horizon():
    track = KalmanFilterTrack(track_id=1, initial_pos=(5.0, 5.0), dt=0.1)
    estimator = PredictiveUncertaintyEstimator(process_noise_q=0.1)

    # Uncertainty at tau=0.5s vs tau=4.0s
    m_short = estimator.get_position_uncertainty_metrics(track, tau=0.5)
    m_long = estimator.get_position_uncertainty_metrics(track, tau=4.0)

    # Uncertainty must grow monotonically over lookahead horizon
    assert m_long["sigma_max"] > m_short["sigma_max"]
    assert m_long["trace"] > m_short["trace"]
    assert m_long["semi_major"] > m_short["semi_major"]


def test_prediction_reliability_monitor():
    monitor = PredictionReliabilityMonitor(window_size=5, nominal_sensor_noise=0.15)
    obs_id = 1

    # Low residuals -> High reliability ~ 1.0
    for _ in range(5):
        rel = monitor.update_residual(obs_id, 0.05)
    assert rel > 0.7
    assert not monitor.is_maneuvering(obs_id)

    # High residuals -> Low reliability
    for _ in range(5):
        rel = monitor.update_residual(obs_id, 1.2)
    assert rel < 0.2
    assert monitor.is_maneuvering(obs_id)
