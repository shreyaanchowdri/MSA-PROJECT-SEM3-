"""
Unit tests for Metrics Computation and Statistical Aggregation.
"""

import pytest
import numpy as np
import pandas as pd
from autonomous_rover_research.experiments.metrics import PerformanceMetrics
from autonomous_rover_research.experiments.statistical_analysis import StatisticalAnalyzer


def test_metrics_initialization():
    m = PerformanceMetrics(
        trial_id="test_trial",
        algorithm_id="M4",
        scenario_id="empty",
        seed=42,
        goal_success=True,
        collision=False,
        min_clearance=1.85,
        path_length=45.2,
        travel_time=32.4,
        max_deviation=0.42,
        recovery_success=True,
        recovery_time=3.2,
        recovery_attempts=1,
        target_switches=1,
        unnecessary_switches_prevented=2,
        emergency_stops=0,
        replanning_count=0,
        step_times_ms=[0.5, 0.6, 0.7, 0.4]
    )

    d = m.to_dict()
    assert d["goal_success"] == 1.0
    assert d["collision"] == 0.0
    assert d["min_clearance"] == 1.85
    assert d["target_switches"] == 1
    assert d["unnecessary_switches_prevented"] == 2
    assert d["mean_comp_time_ms"] == 0.55
    assert d["max_comp_time_ms"] == 0.7


def test_statistical_analyzer():
    records = [
        {"algorithm_id": "M4", "goal_success": 1.0, "collision": 0.0, "travel_time": 30.0, "target_switches": 1},
        {"algorithm_id": "M4", "goal_success": 1.0, "collision": 0.0, "travel_time": 32.0, "target_switches": 1},
        {"algorithm_id": "M4", "goal_success": 1.0, "collision": 0.0, "travel_time": 28.0, "target_switches": 1},
        {"algorithm_id": "M1", "goal_success": 0.0, "collision": 1.0, "travel_time": 15.0, "target_switches": 0}
    ]

    analyzer = StatisticalAnalyzer(records)
    summary = analyzer.compute_summary_table("algorithm_id")

    assert len(summary) == 2
    row_m4 = summary[summary["algorithm_id"] == "M4"].iloc[0]
    assert row_m4["trials_count"] == 3
    assert row_m4["goal_success_mean"] == 1.0
    assert pytest.approx(row_m4["travel_time_mean"], abs=1e-2) == 30.0
    assert pytest.approx(row_m4["travel_time_std"], abs=1e-2) == 2.0
