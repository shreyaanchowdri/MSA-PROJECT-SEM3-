"""
Unit tests for Environment boundaries, static obstacles, and collision queries.
"""

import pytest
import numpy as np
from autonomous_rover_research.simulation.environment import Environment


def test_environment_boundaries():
    env = Environment(width=50.0, height=50.0)
    assert env.is_inside(25.0, 25.0)
    assert env.is_inside(0.0, 0.0)
    assert env.is_inside(50.0, 50.0)
    assert not env.is_inside(-1.0, 25.0)
    assert not env.is_inside(25.0, 51.0)

    # With margin
    assert not env.is_inside(0.2, 25.0, margin=0.5)


def test_static_circular_obstacle():
    env = Environment(width=50.0, height=50.0)
    env.add_static_circle(x=20.0, y=20.0, radius=2.0)

    # Inside obstacle
    assert not env.is_collision_free(20.0, 20.0, radius=0.45)
    # Outside obstacle
    assert env.is_collision_free(15.0, 15.0, radius=0.45)
    # Boundary touch
    # Center distance to 20,20: distance from (20, 22.4) is 2.4. (2.0 + 0.45 = 2.45) -> colliding!
    assert not env.is_collision_free(20.0, 22.4, radius=0.45)
    # Clearance >= 2.5
    assert env.is_collision_free(20.0, 22.6, radius=0.45)


def test_static_rectangle_obstacle():
    env = Environment(width=50.0, height=50.0)
    env.add_static_rectangle(x=10.0, y=10.0, width=5.0, height=5.0)

    # Inside rectangle [10, 15] x [10, 15]
    assert not env.is_collision_free(12.0, 12.0, radius=0.45)
    # Far away
    assert env.is_collision_free(5.0, 5.0, radius=0.45)


def test_line_clearance():
    env = Environment(width=50.0, height=50.0)
    env.add_static_circle(25.0, 25.0, 3.0)

    # Line passing straight through center
    assert not env.check_line_clearance((5.0, 25.0), (45.0, 25.0), radius=0.45)
    # Line passing safely around (at y=10.0)
    assert env.check_line_clearance((5.0, 10.0), (45.0, 10.0), radius=0.45)


def test_point_validation():
    env = Environment(width=50.0, height=50.0)
    env.add_static_circle(20.0, 20.0, 2.0)

    valid, _ = env.validate_point(5.0, 5.0, 0.45)
    assert valid

    invalid_bound, msg1 = env.validate_point(-2.0, 5.0, 0.45)
    assert not invalid_bound

    invalid_obs, msg2 = env.validate_point(20.0, 20.0, 0.45)
    assert not invalid_obs
