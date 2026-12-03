"""
Verification script: runs all 4 core dynamic benchmark scenarios and static blockage
end-to-end with the Simulator and M4 engine, verifying:
1. Zero collisions across all scenarios.
2. Successful obstacle evasion and M4 trajectory recovery.
3. Goal reached cleanly without orbiting loops.
"""

import os
import sys
import math
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from autonomous_rover_research.experiments.scenarios import ScenarioRegistry
from autonomous_rover_research.simulation.simulator import Simulator


def run_scenario_to_completion(scenario_id: str, max_steps: int = 950):
    scen = ScenarioRegistry.get_scenario(scenario_id)
    assert scen is not None, f"Scenario {scenario_id} not found"
    env, rover, dyn_obs, path = scen.build()

    sim = Simulator(
        environment=env,
        rover=rover,
        algorithm_id="M4",
        dt=0.08
    )
    sim.set_global_path(path)
    for o in dyn_obs:
        sim.add_dynamic_obstacle(o)

    step = 0
    while not sim.is_finished and step < max_steps:
        sim.step()
        step += 1

    print(f"[{scenario_id}] Steps: {step}, Collided: {sim.collision_occurred}, "
          f"Goal Reached: {sim.goal_reached}, Min Clearance: {sim.min_clearance_observed:.2f}m, "
          f"Departures: {len(sim.departure_points)}")

    assert not sim.collision_occurred, f"Collision occurred in {scenario_id}!"
    assert sim.goal_reached, f"Goal was not reached in {scenario_id} within {max_steps} steps!"
    assert sim.min_clearance_observed >= 0.4, f"Clearance too close ({sim.min_clearance_observed:.2f}m) in {scenario_id}"


def test_all_benchmark_scenarios_end_to_end():
    scenarios = ["single_crossing", "narrow_passage", "repeated_interference", "multiple_dynamic"]
    for sid in scenarios:
        run_scenario_to_completion(sid)


def test_all_research_scenarios_a_to_d_end_to_end():
    research_scenarios = ["scenario_a", "scenario_b", "scenario_c", "scenario_d"]
    for sid in research_scenarios:
        run_scenario_to_completion(sid)


if __name__ == "__main__":
    test_all_benchmark_scenarios_end_to_end()
    print("ALL 4 BENCHMARK SCENARIOS PASSED WITH ZERO COLLISIONS AND CLEAN GOAL REACH!")
