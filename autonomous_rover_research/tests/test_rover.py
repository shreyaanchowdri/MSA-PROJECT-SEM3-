"""
Unit tests for Rover unicycle kinematics, limits, and integration.
"""

import pytest
import numpy as np
from autonomous_rover_research.simulation.rover import Rover, RoverState


def test_rover_initialization():
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.2, x0=5.0, y0=5.0, theta0=0.0)
    assert rover.state.x == 5.0
    assert rover.state.y == 5.0
    assert rover.state.theta == 0.0
    assert rover.state.v == 0.0
    assert rover.state.w == 0.0
    assert rover.radius == 0.45


def test_rover_velocity_limits():
    rover = Rover(v_max=1.5, v_min=0.0, w_max=1.2, a_max=0.8, alpha_max=1.5)
    rover.set_control_command(v_cmd=3.0, w_cmd=2.5)
    assert rover.target_v == 1.5
    assert rover.target_w == 1.2

    rover.set_control_command(v_cmd=-1.0, w_cmd=-3.0)
    assert rover.target_v == 0.0
    assert rover.target_w == -1.2


def test_rover_acceleration_limiting():
    # dt = 0.1, a_max = 0.8 -> max dv in one step is 0.08
    rover = Rover(v_max=1.5, a_max=0.8)
    rover.set_control_command(v_cmd=1.0, w_cmd=0.0)
    rover.step(dt=0.1)
    assert pytest.approx(rover.state.v, rel=1e-3) == 0.08

    # Step again
    rover.step(dt=0.1)
    assert pytest.approx(rover.state.v, rel=1e-3) == 0.16


def test_rover_theta_wrap_around():
    state = RoverState(x=0.0, y=0.0, theta=np.pi + 0.5)
    assert -np.pi <= state.theta < np.pi

    state2 = RoverState(x=0.0, y=0.0, theta=-np.pi - 0.5)
    assert -np.pi <= state2.theta < np.pi


def test_rover_reset():
    rover = Rover(x0=5.0, y0=5.0, theta0=0.0)
    rover.set_control_command(1.0, 0.5)
    rover.step(0.5)
    assert rover.state.x > 5.0
    rover.reset(10.0, 10.0, np.pi / 2.0)
    assert rover.state.x == 10.0
    assert rover.state.y == 10.0
    assert rover.state.theta == np.pi / 2.0
    assert rover.state.v == 0.0
    assert len(rover.history) == 1
