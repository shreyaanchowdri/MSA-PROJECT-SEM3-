"""
Unit tests for Collision Checking and Time-to-Closest-Approach (TCA/DCA).
"""

import pytest
import numpy as np
from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.planning.collision_checker import CollisionChecker


def test_tca_dca_crossing():
    checker = CollisionChecker()
    # Rover moving east from (0, 0) at 1 m/s: r_x(t) = t, r_y(t) = 0
    # Obstacle moving south from (5, 5) at 1 m/s: o_x(t) = 5, o_y(t) = 5 - t
    # They should reach (5, 0) at t = 5s simultaneously!
    tca, dca = checker.compute_time_to_closest_approach(
        rx=0.0, ry=0.0, rvx=1.0, rvy=0.0,
        ox=5.0, oy=5.0, ovx=0.0, ovy=-1.0
    )
    assert pytest.approx(tca, abs=1e-2) == 5.0
    assert pytest.approx(dca, abs=1e-2) == 0.0


def test_tca_diverging():
    checker = CollisionChecker()
    # Rover moving north, obstacle moving south away from each other
    tca, dca = checker.compute_time_to_closest_approach(
        rx=0.0, ry=5.0, rvx=0.0, rvy=1.0,
        ox=0.0, oy=0.0, ovx=0.0, ovy=-1.0
    )
    # Closest approach is at t=0
    assert pytest.approx(tca, abs=1e-2) == 0.0
    assert pytest.approx(dca, abs=1e-2) == 5.0


def test_trajectory_safe_evaluation():
    checker = CollisionChecker(rover_radius=0.45, safety_margin=0.2)
    env = Environment(width=50.0, height=50.0)
    obs = DynamicObstacle(1, 10.0, 10.0, radius=0.5, speed=0.0)

    # Rover trajectory passing through (10, 10)
    colliding_traj = [(8.0, 10.0, 0.0), (10.0, 10.0, 0.0), (12.0, 10.0, 0.0)]
    is_safe, clear, obs_id = checker.is_trajectory_safe(colliding_traj, env, [obs], dt=0.2)
    assert not is_safe
    assert obs_id == 1

    # Safe trajectory at y=20.0
    safe_traj = [(8.0, 20.0, 0.0), (10.0, 20.0, 0.0), (12.0, 20.0, 0.0)]
    is_safe2, clear2, _ = checker.is_trajectory_safe(safe_traj, env, [obs], dt=0.2)
    assert is_safe2
    assert clear2 > 7.0
