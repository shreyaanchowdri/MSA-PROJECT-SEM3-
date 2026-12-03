"""
End-to-end integration tests for the autonomous rover navigation system.
"""

import pytest
import numpy as np
from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.rover import Rover
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.simulation.simulator import Simulator
from autonomous_rover_research.planning.global_planner import (
    GlobalPath, AStarPlanner, ManualWaypointPlanner, DrawnPathPlanner
)
from autonomous_rover_research.simulation.state_machine import NavigationState


def test_integration_path_planners():
    env = Environment(width=50.0, height=50.0)
    env.add_static_circle(25.0, 25.0, 3.0)

    # 1. A* Planner
    a_star = AStarPlanner(env, rover_radius=0.45)
    path_a = a_star.plan((5.0, 5.0), (45.0, 45.0))
    assert path_a is not None
    assert path_a.total_length > 50.0

    # 2. Manual Waypoint Planner
    manual = ManualWaypointPlanner(env, rover_radius=0.45)
    path_m, msg_m = manual.build_path([(5.0, 5.0), (5.0, 40.0), (45.0, 45.0)])
    assert path_m is not None
    assert "Valid" in msg_m

    # 3. Drawn Path Planner
    drawn = DrawnPathPlanner(env, rover_radius=0.45)
    raw_stroke = [(5.0, 5.0), (10.0, 8.0), (20.0, 10.0), (35.0, 20.0), (45.0, 45.0)]
    path_d, msg_d = drawn.convert_drawn_stroke(raw_stroke)
    assert path_d is not None


def test_integration_simulation_empty_run():
    env = Environment(width=30.0, height=30.0)
    rover = Rover(x0=5.0, y0=5.0, theta0=np.pi / 4.0)
    path = GlobalPath([(5.0, 5.0), (25.0, 25.0)])

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.1)
    sim.set_global_path(path)

    # Run for 100 steps
    for _ in range(100):
        sim.step()
        if sim.is_finished:
            break

    assert sim.rover.state.x > 5.0
    assert sim.rover.state.y > 5.0
    assert not sim.collision_occurred


def test_integration_crossing_obstacle_avoidance_m4():
    env = Environment(width=40.0, height=40.0)
    rover = Rover(x0=5.0, y0=5.0, theta0=np.pi / 4.0)
    path = GlobalPath([(5.0, 5.0), (35.0, 35.0)])

    obs = DynamicObstacle(
        obstacle_id=1,
        x=15.0,
        y=25.0,
        radius=0.6,
        pattern="straight_line",
        speed=0.6,
        direction_rad=-np.pi / 4.0
    )

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.1)
    sim.set_global_path(path)
    sim.add_dynamic_obstacle(obs)

    # Run simulation until goal reached or timeout
    for step in range(500):
        sim.step()
        if sim.is_finished:
            break

    # Must complete safely without collision
    assert not sim.collision_occurred
    assert sim.goal_reached
    assert sim.min_clearance_observed > 0.0
    assert sim.fsm.current_state == NavigationState.GOAL_REACHED
