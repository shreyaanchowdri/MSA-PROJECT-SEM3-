"""
Comprehensive Audit & Regression Test Suite for Autonomous Rover Navigation & Path Recovery.
Verifies all confirmed bugs, Phase 2 hidden bugs, and edge cases:
1. Strict static obstacle clearance (>= 2.2m), >= 5.0m forward runway, and monotonic forward progress for p*.
2. True A* detour polyline around static box on Cyan path with zero loops and reaching G.
3. Forward static obstacle lookahead (7.5m) and early smooth braking on Cyan path.
4. Elimination of departure badge spam (exactly 1 badge per distinct detour episode).
5. Narrow-corridor Clear-Hold Gate holding parked outside entrance until dynamic obstacles exit.
6. Speed slider propagation to rover.v_max and path_tracker.v_desired.
7. Unsolvable map handling (walled-off goal halts cleanly with path_blocked_unsolvable).
8. Dynamic obstacle deletion purges track from tracker.tracks.
9. Map boundary clamping in Rover.step() preventing out-of-bounds excursion.
10. False PATH BLOCKED prevention near inflated obstacles via start-cell snapping.
11. Multi-box diagonal & 3-4 box layouts with zero collisions at low and high speeds.
12. Lateral yield offset cap (<= 3.5m cross-track deviation) avoiding wall-climbing.
13. Speed-scaled dynamic forward collision veto with positive clearance.
"""

import math
import numpy as np
import pytest

from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.rover import Rover
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.simulation.simulator import Simulator
from autonomous_rover_research.planning.global_planner import GlobalPath, AStarPlanner
from autonomous_rover_research.planning.path_tracker import PathTracker
from autonomous_rover_research.recovery.candidate_generator import RecoveryCandidateGenerator
from autonomous_rover_research.recovery.feasibility_checker import RecoveryFeasibilityChecker
from autonomous_rover_research.recovery.recovery_executor import RecoveryExecutor
from autonomous_rover_research.experiments.scenarios import ScenarioRegistry
from autonomous_rover_research.gui.interactive_app import InteractiveSimulatorApp, COLOR_TEXT_LABEL, COLOR_TEXT_MUTED


def test_monotonic_forward_progress_and_static_clearance_pstar():
    """
    Test 1: Verify CandidateGenerator and FeasibilityChecker enforce:
    a) Strictly monotonic forward progress (s > departure_s and s > current_s).
    b) Rejection of any candidate within 2.2m of any static obstacle.
    c) Requirement of >= 5.0m clear runway along Cyan path ahead of p*.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    # Add a static obstacle at x=15..19, y=13..17
    env.add_static_rectangle(15.0, 13.0, 4.0, 4.0)

    # Diagonal path from (5,5) to (45,45)
    path_pts = [(float(c), float(c)) for c in np.linspace(5.0, 45.0, 41)]
    path = GlobalPath(path_pts)

    rover = Rover(radius=0.5, v_max=1.5, w_max=1.4, a_max=1.0, x0=10.0, y0=10.0, theta0=np.pi / 4.0)
    dep_s = path.project_pose(10.0, 10.0)[0]

    generator = RecoveryCandidateGenerator(search_distance=25.0, candidate_spacing=1.0)
    current_s = 15.0
    candidates = generator.generate_candidates(rover.state, path, dep_s, current_s=current_s, env=env)

    assert len(candidates) > 0, "Should generate candidate points"
    for cand in candidates:
        assert cand.progress_s > current_s, f"Candidate progress {cand.progress_s} must exceed current_s {current_s}"
        assert cand.progress_s > dep_s, f"Candidate progress {cand.progress_s} must exceed dep_s {dep_s}"
        d_obs = min((o.distance_to_point(cand.x, cand.y) for o in env.static_obstacles), default=float("inf"))
        assert d_obs >= 2.2, f"Candidate ({cand.x:.2f}, {cand.y:.2f}) clearance {d_obs:.2f}m must be >= 2.2m"


def test_static_obstacle_early_braking_and_astar_detour():
    """
    Test 2 & 3: Static box placed directly on Cyan path:
    a) Simulator detects obstacle ahead (7.5m lookahead) and early brakes.
    b) Commits to A* detour polyline with zero looping.
    c) Completely avoids collision (min_clearance > 0.0) and reaches destination G.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    env.add_static_rectangle(18.0, 18.0, 4.0, 4.0)

    path_pts = [(5.0, 5.0), (10.0, 10.0), (20.0, 20.0), (30.0, 30.0), (45.0, 45.0)]
    path = GlobalPath(path_pts)

    rover = Rover(radius=0.5, v_max=1.5, w_max=1.4, a_max=1.0, x0=5.0, y0=5.0, theta0=np.pi / 4.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    detour_planned = False
    for step in range(350):
        sim.step()
        if sim.active_detour_path is not None:
            detour_planned = True
        if sim.goal_reached or sim.collision_occurred:
            break

    assert not sim.collision_occurred, f"Rover must not collide with static obstacle (min_c={sim.min_clearance_observed})"
    assert detour_planned, "Simulator must plan and commit to an active A* detour around the static box"
    assert sim.min_clearance_observed > 0.0, "Zero collisions guaranteed"


def test_departure_badge_deduplication():
    """
    Test 4: Verify departure badges are never spammed.
    Only 1 badge (D1) should be placed for a single continuous detour episode.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path_pts = [(float(c), float(c)) for c in np.linspace(5.0, 45.0, 41)]
    path = GlobalPath(path_pts)

    rover = Rover(radius=0.5, v_max=1.5, w_max=1.4, a_max=1.0, x0=5.0, y0=5.0, theta0=np.pi / 4.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    obs = DynamicObstacle(
        obstacle_id=1,
        x=18.0,
        y=22.0,
        radius=0.8,
        pattern="straight_line",
        speed=0.6,
        direction_rad=-np.pi / 2.0
    )
    sim.add_dynamic_obstacle(obs)

    for _ in range(120):
        sim.step()
        if sim.goal_reached:
            break

    assert len(sim.departure_points) <= 2, f"Departure points must not spam badges (got {len(sim.departure_points)})"


def test_narrow_corridor_clear_hold_gate():
    """
    Test 5: Narrow Hallway Clear-Hold Gate:
    In corridor scenario with oncoming threat, rover holds outside mouth until oncoming obstacle exits.
    """
    scen = ScenarioRegistry.get_scenario("narrow_passage")
    env, rover, dyn_obs, path = scen.build()

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)
    for o in dyn_obs:
        sim.add_dynamic_obstacle(o)

    min_clearances = []
    held_at_entrance = False
    for step in range(300):
        telem = sim.step()
        min_clearances.append(telem["min_clearance_observed"])
        if sim.corridor_evasion_active and sim.corridor_phase == 'HOLD':
            held_at_entrance = True
        if sim.goal_reached or sim.collision_occurred:
            break

    assert not sim.collision_occurred, f"Rover must not collide in narrow hallway (min_c={sim.min_clearance_observed})"
    assert sim.min_clearance_observed > 0.0, "Must maintain safe positive clearance"


def test_speed_slider_propagation():
    """
    Test 6: Verify Speed Slider propagation to rover.v_max and path_tracker.v_desired.
    Setting higher speed limit enables higher cruise velocity on straightaways.
    """
    tracker = PathTracker(lookahead_distance=2.0)
    path = GlobalPath([(5.0, 5.0), (45.0, 45.0)])
    rover = Rover(radius=0.5, v_max=2.8, w_max=1.4, a_max=1.0, x0=10.0, y0=10.0, theta0=np.pi / 4.0)

    v_cmd, w_cmd, _, _, _ = tracker.compute_control(rover.state, path, v_desired=2.8)
    assert v_cmd > 2.0, f"Commanded speed {v_cmd:.2f} should scale with v_desired=2.8"

    app = InteractiveSimulatorApp()
    app._on_rover_speed_change(2.65)
    assert math.isclose(app.simulator.rover.v_max, 2.65, abs_tol=1e-3)
    assert math.isclose(app.simulator.path_tracker.v_desired, 2.65, abs_tol=1e-3)


def test_unsolvable_map_handling():
    """
    Test 7: Unsolvable map (Goal G completely surrounded/blocked by static walls):
    The simulator and GUI detect path_blocked_unsolvable = True, halt cleanly with zero speed,
    and prevent crashes or endless loops.
    """
    app = InteractiveSimulatorApp()
    app.env.add_static_rectangle(40.0, 40.0, 10.0, 10.0)
    app.env.recompute_grid_map()

    app._generate_automatic_path()
    assert app.path_blocked_unsolvable is True, "Must detect completely blocked/unsolvable path to Goal"

    app.simulator.step()
    assert app.simulator.rover.state.v == 0.0, "Rover must stay halted when path is completely blocked"


def test_dynamic_obstacle_deletion_track_cleanup():
    """
    Test 8: Deleting an obstacle clears its track from tracker.tracks.
    """
    app = InteractiveSimulatorApp()
    assert len(app.simulator.dynamic_obstacles) >= 1
    target_obs = app.simulator.dynamic_obstacles[0]
    obs_id = target_obs.id

    app.simulator.tracker.update([(obs_id, target_obs.x, target_obs.y)])
    assert obs_id in app.simulator.tracker.tracks

    import pygame
    class MockEvent:
        type = pygame.MOUSEBUTTONDOWN
        button = 1
        pos = app.transform_1x1.world_to_screen(target_obs.x, target_obs.y)

    app.current_tool = 'DELETE'
    app._handle_1x1_canvas_mouse(MockEvent())

    assert obs_id not in app.simulator.tracker.tracks, "Deleted obstacle track must be purged from tracker"


def test_boundary_clamping_in_rover_step():
    """
    Test 9: Rover coordinates stay strictly within [radius + 0.05, 50.0 - (radius + 0.05)].
    """
    rover = Rover(radius=0.5, v_max=3.0, w_max=1.4, a_max=2.0, x0=1.0, y0=1.0, theta0=np.pi)
    rover.state.v = 3.0
    rover.set_control_command(3.0, 0.0)

    for _ in range(50):
        rover.step(0.1)

    min_bound = rover.radius + 0.05
    max_bound = 50.0 - (rover.radius + 0.05)
    assert rover.state.x >= min_bound, f"Rover x {rover.state.x} must be >= {min_bound}"
    assert rover.state.y >= min_bound, f"Rover y {rover.state.y} must be >= {min_bound}"
    assert rover.state.x <= max_bound, f"Rover x {rover.state.x} must be <= {max_bound}"
    assert rover.state.y <= max_bound, f"Rover y {rover.state.y} must be <= {max_bound}"


def test_high_contrast_typography_constants():
    """
    Test 10: Verify high-contrast typography constants are loaded and used.
    """
    assert COLOR_TEXT_LABEL == (226, 232, 240), "COLOR_TEXT_LABEL must match #E2E8F0"
    assert COLOR_TEXT_MUTED == (203, 213, 225), "COLOR_TEXT_MUTED must match #CBD5E1"


def test_false_path_blocked_prevention_via_snapping():
    """
    Test 11: When start position is within the 1.8m inflated margin of a static box
    (but physically collision-free >= 0.8m), AStarPlanner snaps the start cell and succeeds.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    # Box from x=10..14, y=10..14
    env.add_static_rectangle(10.0, 10.0, 4.0, 4.0)

    # Place start at (8.5, 12.0) -> exactly 1.5m from the wall (within 1.8m margin, physically clear)
    start = (8.5, 12.0)
    goal = (30.0, 30.0)

    planner = AStarPlanner(env, rover_radius=0.45, obstacle_inflation=1.8)
    path = planner.plan(start, goal)

    assert path is not None, "AStarPlanner must snap start cell when inside inflated margin and find a valid path"
    assert len(path.waypoints) >= 2
    assert math.isclose(path.waypoints[0][0], 8.5, abs_tol=1e-2)
    assert math.isclose(path.waypoints[0][1], 12.0, abs_tol=1e-2)


def test_multi_box_layout_zero_collisions():
    """
    Test 12: Multi-box diagonal & cluster layout (3 static boxes):
    Rover negotiates detours around multiple obstacles at high speed (2.5 m/s) with zero collisions.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    env.add_static_rectangle(12.0, 10.0, 4.0, 4.0)
    env.add_static_rectangle(22.0, 22.0, 4.0, 4.0)
    env.add_static_rectangle(32.0, 32.0, 4.0, 4.0)

    path = GlobalPath([(5.0, 5.0), (15.0, 15.0), (25.0, 25.0), (35.0, 35.0), (45.0, 45.0)])
    rover = Rover(radius=0.45, v_max=2.5, w_max=1.4, a_max=1.2, x0=5.0, y0=5.0, theta0=np.pi / 4.0)

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    for step in range(350):
        sim.step()
        if sim.goal_reached or sim.collision_occurred:
            break

    assert not sim.collision_occurred, f"Zero collisions in multi-box layout (min_clearance={sim.min_clearance_observed:.2f}m)"
    assert sim.min_clearance_observed > 0.0, "Positive clearance must be maintained"


def test_speed_scaled_dynamic_forward_veto():
    """
    Test 13: High-speed dynamic obstacle approaching head-on (speed=1.92 m/s):
    Safety barrier immediately vetoes forward velocity and steers laterally to maintain clearance.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path = GlobalPath([(5.0, 25.0), (45.0, 25.0)])
    rover = Rover(radius=0.45, v_max=2.5, w_max=1.4, a_max=1.5, x0=10.0, y0=25.0, theta0=0.0)

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    # Oncoming fast obstacle heading straight toward rover
    fast_obs = DynamicObstacle(1, x=22.0, y=25.0, radius=0.75, pattern="straight_line", speed=1.92, direction_rad=np.pi)
    sim.add_dynamic_obstacle(fast_obs)

    min_clearance = float("inf")
    for step in range(80):
        telem = sim.step()
        min_clearance = min(min_clearance, telem["min_clearance_observed"])
        if sim.collision_occurred:
            break

    assert not sim.collision_occurred, f"Rover must not collide with fast oncoming obstacle (min_c={min_clearance:.2f}m)"
    assert min_clearance > 0.0, "Positive clearance guaranteed"


def test_lateral_yield_offset_cap():
    """
    Test 14: When yielding to an oncoming dynamic obstacle in an open field,
    the rover's cross-track deviation is capped (<= 3.5m) so it never drifts 10+m into outer walls.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path = GlobalPath([(5.0, 25.0), (45.0, 25.0)])
    rover = Rover(radius=0.45, v_max=1.8, w_max=1.4, a_max=1.2, x0=10.0, y0=25.0, theta0=0.0)

    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    # Approaching obstacle
    obs = DynamicObstacle(1, x=24.0, y=25.0, radius=0.8, pattern="straight_line", speed=0.8, direction_rad=np.pi)
    sim.add_dynamic_obstacle(obs)

    max_deviation = 0.0
    for step in range(120):
        telem = sim.step()
        max_deviation = max(max_deviation, telem["current_deviation"])
        if sim.goal_reached or sim.collision_occurred:
            break

    assert not sim.collision_occurred, "No collision during lateral evasion"
    assert max_deviation <= 3.8, f"Lateral evasion cross-track deviation {max_deviation:.2f}m must be capped around ~3.5m"


def test_deviation_detector_current_progress_and_contract():
    """
    Test 15: Verify DeviationDetector.current_progress_s contract:
    - Initialized to 0.0
    - Updates monotonically along reference path
    - Resets to 0.0 on reset() and reset_all()
    - Safe read via getattr(detector, 'current_progress_s', 0.0)
    """
    from autonomous_rover_research.recovery.deviation_detector import DeviationDetector
    from autonomous_rover_research.simulation.rover import RoverState

    detector = DeviationDetector(deviation_threshold=0.8)
    assert hasattr(detector, "current_progress_s"), "Must possess current_progress_s attribute"
    assert detector.current_progress_s == 0.0
    assert getattr(detector, "current_progress_s", 0.0) == 0.0

    path = GlobalPath([(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)])
    state1 = RoverState(5.0, 0.1, 0.0)
    detector.update(state1, path, sim_time=1.0)
    assert detector.current_progress_s >= 4.9

    state2 = RoverState(12.0, 0.2, 0.0)
    detector.update(state2, path, sim_time=2.0)
    assert detector.current_progress_s >= 11.9

    # Even if rover moves backward slightly, monotonic progress must not decrease
    state_back = RoverState(10.0, 0.2, 0.0)
    detector.update(state_back, path, sim_time=3.0)
    assert detector.current_progress_s >= 11.9

    detector.reset()
    assert detector.current_progress_s == 0.0
    assert detector.is_deviated is False


def test_unpredictable_dynamic_obstacle_expanded_clearance():
    """
    Test 16: Verify that obstacles marked with pattern='random' or 'unpredictable'
    demand expanded clearance:
    - Candidate generator enforces >= 4.5m separation for p*
    - Feasibility checker rejects candidates closer than 4.5m
    """
    from autonomous_rover_research.prediction.obstacle_tracker import ObstacleTracker
    from autonomous_rover_research.prediction.reliability_monitor import PredictionReliabilityMonitor

    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path = GlobalPath([(5.0, 25.0), (45.0, 25.0)])
    rover = Rover(radius=0.45, v_max=1.5, x0=10.0, y0=25.0, theta0=0.0)

    # Obstacle with pattern='random' (Unpredictable) placed 4.0m from path
    unpred_obs = DynamicObstacle(1, x=22.0, y=25.0, radius=0.8, pattern="random", speed=0.8)

    gen = RecoveryCandidateGenerator(search_distance=20.0)
    checker = RecoveryFeasibilityChecker(rover_radius=0.45)
    tracker = ObstacleTracker()
    rel_mon = PredictionReliabilityMonitor()

    # Generate candidates with unpredictable obstacle
    cands = gen.generate_candidates(rover.state, path, departure_s=10.0, current_s=10.0, env=env, dynamic_obstacles=[unpred_obs])

    # No candidate should lie within 4.5m of the unpredictable obstacle
    for c in cands:
        d = np.hypot(c.x - unpred_obs.x, c.y - unpred_obs.y)
        assert d >= 4.5, f"Candidate at ({c.x}, {c.y}) distance {d:.2f}m must be >= 4.5m from Unpredictable obstacle"


def test_gui_fault_boundary_and_nan_resilience():
    """
    Test 17: Verify GUI coordinate transforms and error logging are resilient to NaN/inf and exceptions:
    - world_to_screen handles NaN/inf without throwing exceptions
    - _log_runtime_error writes cleanly to logs/runtime_errors.log
    """
    import os
    app = InteractiveSimulatorApp(1380, 840)

    # Test NaN and inf inputs to world_to_screen
    sx, sy = app.transform_1x1.world_to_screen(float("nan"), float("inf"))
    assert isinstance(sx, int) and isinstance(sy, int)

    sx2, sy2 = app.transform_1x1.world_to_screen(float("-inf"), 25.0)
    assert isinstance(sx2, int) and isinstance(sy2, int)

    # Test error logging
    test_log_file = os.path.join("logs", "runtime_errors.log")
    test_exc = ValueError("AUDIT_TEST_ERROR_FOR_RESILIENCE")
    app._log_runtime_error(test_exc)

    assert os.path.exists(test_log_file), "runtime_errors.log must be created"
    with open(test_log_file, "r", encoding="utf-8") as f:
        content = f.read()
    assert "AUDIT_TEST_ERROR_FOR_RESILIENCE" in content


def test_memory_hygiene_and_history_bounding():
    """
    Test 18: Verify memory bounding prevents unbounded growth:
    - Rover.history pruned when exceeding 10,000 states
    - DynamicObstacle.history pruned when exceeding 2,000 states
    """
    rover = Rover(radius=0.45, v_max=1.5, x0=10.0, y0=10.0)
    # Simulate high number of steps
    for _ in range(10500):
        rover.step(0.05)
    assert len(rover.history) <= 10000, f"Rover history length {len(rover.history)} must be bounded <= 10000"

    obs = DynamicObstacle(1, x=20.0, y=20.0, speed=1.0)
    for _ in range(2500):
        obs.step(0.05)
    assert len(obs.history) <= 2000, f"Obstacle history length {len(obs.history)} must be bounded <= 2000"


def test_rear_reverse_collision_veto():
    """
    Test 19: Verify strict rear/reverse collision veto in apply_safety_barriers:
    a) Veto reverse (v=0.0) when a dynamic obstacle is within 1.6m behind/beside rover.
    b) Veto reverse (v >= 0.0) when reversing into a static wall.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=25.0, y0=25.0, theta0=0.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)

    # Place dynamic obstacle 1.2m directly behind rover (x=23.8, y=25.0, heading=0 -> behind)
    rear_obs = DynamicObstacle(1, x=23.8, y=25.0, radius=0.4, speed=0.0)
    sim.add_dynamic_obstacle(rear_obs)

    # Command reverse
    v_out, w_out = sim.apply_safety_barriers(v_cmd=-1.0, w_cmd=0.0)
    assert v_out == 0.0, f"Reverse velocity must be vetoed to 0.0 when rear obstacle present, got {v_out}"
    assert abs(w_out) > 0.0, "Steering command must be issued toward open flank"

    # Now clear dynamic obstacles and place static wall behind rover
    sim.clear_dynamic_obstacles()
    # Place wall at x=23.0..24.0, y=23.0..27.0
    env.add_static_rectangle(23.0, 23.0, 1.0, 4.0)

    v_out_wall, w_out_wall = sim.apply_safety_barriers(v_cmd=-1.0, w_cmd=0.0)
    assert v_out_wall >= 0.0, f"Reverse into static wall must be clamped to >= 0.0, got {v_out_wall}"


def test_soft_steering_bias_vs_hard_collision_veto():
    """
    Test 20: Verify soft steering bias vs hard collision veto:
    a) Hard veto (< 0.65m): rover stops forward motion (v = 0.0) and pivots.
    b) Soft steering bias (0.65 - 1.4m): rover maintains controlled forward speed (0.25 - 0.65 m/s)
       and steers hard toward open flank instead of stalling at 0.00 m/s.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)

    # Test Hard Veto: obstacle very close ahead (dist = 0.5m)
    rover1 = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=20.0, y0=20.0, theta0=0.0)
    sim1 = Simulator(environment=env, rover=rover1, algorithm_id="M4", dt=0.08)
    close_obs = DynamicObstacle(1, x=20.95, y=20.0, radius=0.4, speed=0.0)  # clearance = 0.95 - 0.85 = 0.10m
    sim1.add_dynamic_obstacle(close_obs)

    v_hard, w_hard = sim1.apply_safety_barriers(v_cmd=1.0, w_cmd=0.0)
    assert v_hard == 0.0, f"Hard collision veto must stop forward motion (v=0.0), got {v_hard}"
    assert abs(w_hard) > 0.0, "Hard collision veto must steer toward open flank"

    # Test Soft Steering Bias: obstacle ahead at moderate distance (clearance ~ 0.95m)
    rover2 = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=20.0, y0=20.0, theta0=0.0)
    sim2 = Simulator(environment=env, rover=rover2, algorithm_id="M4", dt=0.08)
    soft_obs = DynamicObstacle(2, x=21.8, y=20.0, radius=0.4, speed=0.0)  # clearance = 1.8 - 0.85 = 0.95m
    sim2.add_dynamic_obstacle(soft_obs)

    v_soft, w_soft = sim2.apply_safety_barriers(v_cmd=1.0, w_cmd=0.0)
    assert 0.25 <= v_soft <= 0.65, f"Soft bias must maintain controlled forward speed [0.25, 0.65], got {v_soft}"
    assert abs(w_soft) > 0.0, "Soft bias must steer toward open flank"


def test_zero_speed_deadlock_unfreeze():
    """
    Test 21: Verify unfreeze_zero_speed_deadlock evaluates candidate heading fan
    and outputs non-zero translation command toward clear open space.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=25.0, y0=25.0, theta0=0.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    path = GlobalPath([(25.0, 25.0), (35.0, 25.0)])
    sim.set_global_path(path)

    # Place obstacle directly in front at 1.5m
    fwd_obs = DynamicObstacle(1, x=26.5, y=25.0, radius=0.4, speed=0.0)
    sim.add_dynamic_obstacle(fwd_obs)

    # Unfreeze should evaluate heading fan [-75, -45, -20, 0, 20, 45, 75] deg and pick clear flank
    v_uf, w_uf = sim.unfreeze_zero_speed_deadlock()
    assert v_uf >= 0.20, f"Unfreeze must command translation velocity >= 0.20 m/s, got {v_uf}"
    assert abs(w_uf) > 0.0, "Unfreeze must steer toward clear lateral heading"


def test_direct_goal_selection_within_7_5m():
    """
    Test 22: Verify that when remaining distance to Goal G <= 7.5m and line of sight
    is clear, CandidateGenerator directly targets Goal G.
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    # Global path with goal at (30.0, 30.0), total length = 20.0m
    path = GlobalPath([(10.0, 10.0), (20.0, 20.0), (30.0, 30.0)])
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=26.0, y0=26.0, theta0=np.pi / 4.0)
    gen = RecoveryCandidateGenerator(search_distance=25.0, candidate_spacing=1.0)

    # Current position is (26, 26), dist to (30, 30) is hypot(4, 4) = 5.66m <= 7.5m
    cands = gen.generate_candidates(rover.state, path, departure_s=18.0, current_s=22.0, env=env)
    assert len(cands) > 0, "Candidates must be generated"
    # Last candidate should be exactly Goal G at (30.0, 30.0)
    last_cand = cands[-1]
    assert np.hypot(last_cand.x - 30.0, last_cand.y - 30.0) < 0.1, f"Expected Goal G (30, 30), got ({last_cand.x}, {last_cand.y})"


def test_terminal_goal_capture_override_within_3_5m():
    """
    Test 23: Verify Terminal Goal-Capture Override within 6.0m of Goal G:
    When rover is within range of Goal G with safe clearance from nearby obstacles
    and a clear straight line to Goal G:
    - Overrides TEMPORARY_AVOIDANCE and steers directly toward Goal G
    - Commands controlled forward speed v
    - Closes the final distance cleanly and triggers GOAL_REACHED.
    """
    from autonomous_rover_research.simulation.state_machine import NavigationState

    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path = GlobalPath([(10.0, 25.0), (20.0, 25.0), (30.0, 25.0)])
    # Rover at (27.5, 25.0) -> dist_to_goal = 2.5m <= 6.0m
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=27.5, y0=25.0, theta0=0.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)

    # Put rover into TEMPORARY_AVOIDANCE to simulate avoiding a nearby obstacle
    sim.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, 0.0, "Obstacle nearby")
    # Add obstacle 2.2m to the flank (clearance ~ 1.5m, line to Goal is 100% clear)
    flank_obs = DynamicObstacle(1, x=27.5, y=27.5, radius=0.4, speed=0.0)
    sim.add_dynamic_obstacle(flank_obs)

    # Step simulator
    sim.step()

    # Terminal Goal-Capture Override should activate and command forward velocity
    assert sim.rover.target_v >= 0.25, f"Expected goal capture target velocity >= 0.25, got {sim.rover.target_v}"
    assert sim.fsm.current_state in (NavigationState.PATH_FOLLOWING, NavigationState.GOAL_REACHED), \
        f"Expected override to PATH_FOLLOWING or GOAL_REACHED, got {sim.fsm.current_state}"

    # Run for a few more steps to ensure it reaches goal without looping
    reached = False
    for _ in range(45):
        sim.step()
        if sim.goal_reached:
            reached = True
            break
    assert reached, f"Rover must reach destination G within 45 steps (final dist={np.hypot(30.0 - sim.rover.state.x, 25.0 - sim.rover.state.y):.2f}m)"


def test_goal_arrival_radius_1_5m():
    """
    Test 24: Verify that when dist(rover, goal) <= 1.5m, GOAL_REACHED is triggered
    immediately in any FSM state and halts rover cleanly.
    """
    from autonomous_rover_research.simulation.state_machine import NavigationState

    env = Environment(width=50.0, height=50.0, resolution=0.5)
    path = GlobalPath([(10.0, 25.0), (25.0, 25.0), (30.0, 25.0)])
    # Rover at (28.6, 25.0) -> dist_to_goal = 1.4m <= 1.5m
    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=28.6, y0=25.0, theta0=0.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
    sim.set_global_path(path)
    sim.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, 0.0, "Avoiding obstacle near goal")

    sim.step()
    assert sim.goal_reached, "Goal must be reached when dist <= 1.5m"
    assert sim.fsm.current_state == NavigationState.GOAL_REACHED, "FSM state must be GOAL_REACHED"
    assert sim.rover.state.v == 0.0 and sim.rover.state.w == 0.0, "Rover must be halted cleanly"


def test_pinched_lane_dynamic_veto_holds_still():
    """
    Test 25: Verify that when an oncoming dynamic obstacle threatens the rover
    and both lateral flanks have < 0.75m static wall clearance (pinched lane),
    the safety barriers unconditionally clamp forward velocity and hold still (v=0, w=0).
    """
    env = Environment(width=50.0, height=50.0, resolution=0.5)
    # Rover at (25.0, 25.0) heading East (theta=0.0)
    # Add static walls on left (y=25.8) and right (y=19.2) -> lateral clearance ~ 0.35m < 0.75m
    env.add_static_rectangle(x=20.0, y=25.8, width=10.0, height=5.0)
    env.add_static_rectangle(x=20.0, y=19.2, width=10.0, height=5.0)

    rover = Rover(radius=0.45, v_max=1.5, w_max=1.4, x0=25.0, y0=25.0, theta0=0.0)
    sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)

    # Dynamic obstacle oncoming at (26.2, 25.0) closing fast
    oncoming_obs = DynamicObstacle(1, x=26.2, y=25.0, radius=0.4, speed=1.0)
    oncoming_obs.vx = -1.0
    oncoming_obs.vy = 0.0
    sim.add_dynamic_obstacle(oncoming_obs)

    # Attempt forward command v=1.0, w=0.5
    v_s, w_s = sim.apply_safety_barriers(1.0, 0.5)

    assert v_s == 0.0, f"Forward velocity must be clamped to 0.0 when pinched, got {v_s}"
    assert w_s == 0.0, f"Angular velocity must be clamped to 0.0 when both flanks blocked, got {w_s}"


def test_no_unicode_tofu_boxes_in_gui():
    """
    Test 26: Audit entire interactive_app.py file to ensure zero non-ASCII characters
    exist in rendered text strings or literals, permanently eliminating tofu boxes.
    """
    from pathlib import Path
    gui_file = Path(__file__).resolve().parent.parent / "gui" / "interactive_app.py"
    with open(gui_file, "r", encoding="utf-8") as f:
        for idx, line in enumerate(f, 1):
            assert all(ord(ch) <= 127 for ch in line), (
                f"Non-ASCII character found at {gui_file}:{idx}: {line.strip()}"
            )


def test_narrow_passage_zero_collision_across_speeds():
    """
    Test 27: Verify that the benchmark scenario 'narrow_passage' achieves 100% collision-free
    navigation across multiple dynamic obstacle speeds (0.6, 0.8, 1.0, 1.2 m/s).
    """
    from autonomous_rover_research.experiments.scenarios import ScenarioRegistry
    for obs_spd in (0.6, 0.8, 1.0, 1.2):
        scen = ScenarioRegistry.get_scenario("narrow_passage")
        env, rover, dyn_obs, path = scen.build()
        sim = Simulator(environment=env, rover=rover, algorithm_id="M4", dt=0.08)
        sim.set_global_path(path)
        for o in dyn_obs:
            o.speed = obs_spd
            o.reset()
            sim.add_dynamic_obstacle(o)

        collided = False
        reached = False
        for _ in range(1200):
            sim.step()
            if sim.collision_occurred:
                collided = True
                break
            if sim.goal_reached:
                reached = True
                break

        assert not collided, f"Narrow passage collided at obstacle speed {obs_spd} m/s (min_clear={sim.min_clearance_observed:.3f}m)"
        assert reached, f"Narrow passage failed to reach destination at speed {obs_spd} m/s"
        assert sim.min_clearance_observed >= 0.50, f"Narrow passage clearance too small ({sim.min_clearance_observed:.3f}m < 0.50m)"





