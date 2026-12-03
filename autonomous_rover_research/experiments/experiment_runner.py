"""
Automated experiment runner executing reproducible navigation benchmarks.
"""

from typing import List, Dict, Any, Optional
import os
import json
import time
import numpy as np

from .scenarios import ScenarioRegistry, ScenarioDefinition
from .metrics import PerformanceMetrics
from ..simulation.simulator import Simulator


class ExperimentRunner:
    """Executes headless benchmark trials with recorded random seeds across algorithms M1-M4."""

    def __init__(
        self,
        raw_output_dir: str = "results/raw",
        processed_output_dir: str = "results/processed"
    ):
        self.raw_dir = raw_output_dir
        self.processed_dir = processed_output_dir
        os.makedirs(self.raw_dir, exist_ok=True)
        os.makedirs(self.processed_dir, exist_ok=True)

    def run_single_trial(
        self,
        scenario_id: str,
        algorithm_id: str,
        seed: int = 42,
        timeout_seconds: float = 90.0,
        dt: float = 0.1
    ) -> PerformanceMetrics:
        """Runs an individual simulation trial and records metrics."""
        np.random.seed(seed)
        scenario = ScenarioRegistry.get_scenario(scenario_id)
        if scenario is None:
            raise ValueError(f"Unknown scenario ID: {scenario_id}")

        env, rover, obstacles, path = scenario.build()

        simulator = Simulator(
            environment=env,
            rover=rover,
            algorithm_id=algorithm_id,
            dt=dt
        )
        simulator.set_global_path(path)
        for obs in obstacles:
            simulator.add_dynamic_obstacle(obs)

        # Track execution time and metrics
        step_times_ms: List[float] = []
        recovery_time_total = 0.0
        max_steps = int(np.ceil(timeout_seconds / dt))

        for step in range(max_steps):
            t0 = time.perf_counter()
            telemetry = simulator.step()
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            step_times_ms.append(elapsed_ms)

            if simulator.fsm.is_avoiding_or_recovering():
                recovery_time_total += dt

            if simulator.is_finished:
                break

        # Compute metrics
        trial_id = f"{scenario_id}_{algorithm_id}_seed{seed}"
        metrics = PerformanceMetrics(
            trial_id=trial_id,
            algorithm_id=algorithm_id,
            scenario_id=scenario_id,
            seed=seed,
            goal_success=simulator.goal_reached,
            collision=simulator.collision_occurred,
            min_clearance=simulator.min_clearance_observed,
            path_length=simulator.rover.total_distance,
            travel_time=simulator.sim_time,
            max_deviation=simulator.deviation_detector.max_deviation,
            recovery_success=simulator.goal_reached and simulator.deviation_detector.deviation_count > 0,
            recovery_time=recovery_time_total,
            recovery_attempts=simulator.deviation_detector.deviation_count,
            target_switches=simulator.stability_manager.target_switch_count,
            unnecessary_switches_prevented=simulator.stability_manager.unnecessary_switches_prevented,
            emergency_stops=simulator.emergency_stop_count,
            replanning_count=int(getattr(simulator.deviation_detector, "deviation_count", 0) + getattr(simulator.stability_manager, "target_switch_count", 0)),
            step_times_ms=step_times_ms
        )

        # Save raw JSON result
        raw_file = os.path.join(self.raw_dir, f"{trial_id}.json")
        with open(raw_file, "w") as f:
            json.dump({
                "metrics": metrics.to_dict(),
                "trajectory": [s.to_dict() for s in simulator.rover.history[::5]],  # subsample trajectory
                "fsm_events": [e.to_dict() for e in simulator.fsm.history]
            }, f, indent=2)

        return metrics

    def run_batch_experiments(
        self,
        scenario_ids: Optional[List[str]] = None,
        algorithm_ids: Optional[List[str]] = None,
        num_trials: int = 5,
        base_seed: int = 42
    ) -> List[PerformanceMetrics]:
        """Runs a complete batch suite across requested scenarios and algorithms."""
        scenarios = scenario_ids or ScenarioRegistry.list_all()
        algorithms = algorithm_ids or ["M1", "M2", "M3", "M4"]
        results: List[PerformanceMetrics] = []

        total_runs = len(scenarios) * len(algorithms) * num_trials
        run_idx = 0

        for scen in scenarios:
            for algo in algorithms:
                for trial_idx in range(num_trials):
                    seed = base_seed + trial_idx * 17
                    run_idx += 1
                    try:
                        m = self.run_single_trial(scen, algo, seed=seed)
                        results.append(m)
                    except Exception as e:
                        print(f"Error in trial {scen}-{algo}-seed{seed}: {e}")

        # Save aggregated JSON results
        agg_file = os.path.join(self.processed_dir, "batch_experiment_summary.json")
        with open(agg_file, "w") as f:
            json.dump([m.to_dict() for m in results], f, indent=2)

        return results
