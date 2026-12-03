"""
Unit tests for Deviation Detection, Candidate Generation, Feasibility,
Scoring, Stability Hysteresis, and Verification.
"""

import pytest
import numpy as np
from autonomous_rover_research.planning.global_planner import GlobalPath
from autonomous_rover_research.simulation.rover import RoverState
from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.prediction.obstacle_tracker import ObstacleTracker
from autonomous_rover_research.prediction.reliability_monitor import PredictionReliabilityMonitor

from autonomous_rover_research.recovery.deviation_detector import DeviationDetector
from autonomous_rover_research.recovery.candidate_generator import RecoveryCandidateGenerator
from autonomous_rover_research.recovery.feasibility_checker import RecoveryFeasibilityChecker
from autonomous_rover_research.recovery.recovery_selector import RecoverySelector
from autonomous_rover_research.recovery.stability_manager import StabilityManager
from autonomous_rover_research.recovery.recovery_executor import RecoveryExecutor


def test_deviation_detector():
    path = GlobalPath([(0.0, 0.0), (50.0, 0.0)])
    detector = DeviationDetector(deviation_threshold=0.5)

    # Rover on path
    s1 = RoverState(10.0, 0.2, 0.0)
    is_dev, err, prog = detector.update(s1, path, 1.0)
    assert not is_dev
    assert pytest.approx(err, abs=1e-2) == 0.2
    assert pytest.approx(prog, abs=1e-2) == 10.0

    # Rover deviates off path
    s2 = RoverState(12.0, 1.5, 0.0)
    is_dev, err, prog = detector.update(s2, path, 2.0)
    assert is_dev
    assert pytest.approx(detector.departure_progress_s, abs=1e-2) == 12.0
    assert detector.departure_point == (12.0, 0.0)


def test_candidate_generator():
    path = GlobalPath([(0.0, 0.0), (50.0, 0.0)])
    gen = RecoveryCandidateGenerator(search_distance=10.0, min_progress_delta=1.0, candidate_spacing=2.0)
    state = RoverState(10.0, 2.0, 0.0)

    candidates = gen.generate_candidates(state, path, departure_s=10.0)
    assert len(candidates) > 0
    # Every candidate must have progress > departure_s
    for c in candidates:
        assert c.progress_s >= 11.0
        assert c.progress_s <= 20.0


def test_feasibility_filtering():
    env = Environment(width=50.0, height=50.0)
    path = GlobalPath([(0.0, 10.0), (50.0, 10.0)])
    gen = RecoveryCandidateGenerator(search_distance=10.0, candidate_spacing=2.0)
    checker = RecoveryFeasibilityChecker(rover_radius=0.45)

    tracker = ObstacleTracker()
    rel_mon = PredictionReliabilityMonitor()

    state = RoverState(10.0, 8.0, 0.0)
    cands = gen.generate_candidates(state, path, departure_s=10.0)

    # Place dynamic obstacle directly at one candidate point
    cand_pt = cands[1].position
    obs = DynamicObstacle(1, cand_pt[0], cand_pt[1], radius=1.0, speed=0.0)

    feasible = checker.filter_candidates(
        cands, (state.x, state.y), departure_s=10.0,
        env=env, dynamic_obstacles=[obs], tracker=tracker, reliability_monitor=rel_mon
    )

    # The blocked candidate must be flagged infeasible
    assert len(feasible) < len(cands)
    blocked_cand = next(c for c in cands if np.hypot(c.x - cand_pt[0], c.y - cand_pt[1]) < 0.1)
    assert not blocked_cand.is_feasible
    assert "DYNAMIC_COLLISION" in blocked_cand.rejection_reason


def test_stability_manager_hysteresis():
    manager = StabilityManager(hysteresis_delta=0.1, commit_duration=2.0)

    path = GlobalPath([(0.0, 0.0), (50.0, 0.0)])
    gen = RecoveryCandidateGenerator(search_distance=10.0, candidate_spacing=2.0)
    selector = RecoverySelector()

    state = RoverState(10.0, 2.0, 0.0)
    cands = gen.generate_candidates(state, path, departure_s=10.0)
    for c in cands:
        c.is_feasible = True

    scored = selector.score_candidates(cands, departure_s=10.0, total_path_length=50.0,
                                       dynamic_obstacles=[], tracker=ObstacleTracker())

    # Step 1: Initial selection
    target1, reason1 = manager.select_stable_target(scored, sim_time=0.0)
    assert target1 is not None
    assert "INITIAL_TARGET_SELECTED" in reason1

    # Step 2: Dwell time test (at t=0.5s < commit_duration=2.0s)
    # Reverse order so another candidate has lowest cost
    perturbed = list(reversed(scored))
    target2, reason2 = manager.select_stable_target(perturbed, sim_time=0.5)
    assert target2 == target1
    assert "COMMITMENT_DWELL_ACTIVE" in reason2


def test_recovery_executor_verification():
    path = GlobalPath([(0.0, 0.0), (50.0, 0.0)])
    executor = RecoveryExecutor(rejoin_dist_tol=0.4, rejoin_heading_tol=0.35)

    gen = RecoveryCandidateGenerator()
    rover_state = RoverState(15.0, 2.0, 0.0)
    cand = gen.generate_candidates(rover_state, path, departure_s=10.0)[2]

    # Rover far away -> not verified
    v_far, msg_far = executor.check_rejoin_verified(rover_state, cand, path)
    assert not v_far

    # Rover at candidate with matching heading -> verified!
    arrived_state = RoverState(cand.x, cand.y, 0.0)
    v_arr, msg_arr = executor.check_rejoin_verified(arrived_state, cand, path)
    assert v_arr
    assert "REJOIN_VERIFIED" in msg_arr
