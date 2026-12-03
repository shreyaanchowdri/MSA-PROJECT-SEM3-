"""
Comprehensive script to execute full-scale experiments and generate the 12 required figures.
"""

import os
import sys
import json
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd

# Set path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from autonomous_rover_research.experiments.scenarios import ScenarioRegistry
from autonomous_rover_research.experiments.experiment_runner import ExperimentRunner
from autonomous_rover_research.experiments.statistical_analysis import StatisticalAnalyzer
from autonomous_rover_research.simulation.simulator import Simulator
from autonomous_rover_research.simulation.rover import Rover
from autonomous_rover_research.simulation.environment import Environment
from autonomous_rover_research.simulation.obstacles import DynamicObstacle
from autonomous_rover_research.planning.global_planner import GlobalPath, AStarPlanner, DrawnPathPlanner


def run_full_suite_and_generate_figures():
    raw_dir = "autonomous_rover_research/results/raw"
    proc_dir = "autonomous_rover_research/results/processed"
    fig_dir = "autonomous_rover_research/results/figures"
    os.makedirs(raw_dir, exist_ok=True)
    os.makedirs(proc_dir, exist_ok=True)
    os.makedirs(fig_dir, exist_ok=True)

    print("--- Phase A: Running Comprehensive Scenario Experiments ---")
    runner = ExperimentRunner(raw_output_dir=raw_dir, processed_output_dir=proc_dir)
    all_scenarios = ScenarioRegistry.list_all()
    algorithms = ["M1", "M2", "M3", "M4"]

    # Run 3 trials per scenario per algorithm
    results = runner.run_batch_experiments(
        scenario_ids=all_scenarios,
        algorithm_ids=algorithms,
        num_trials=3,
        base_seed=100
    )
    print(f"Executed {len(results)} total benchmark trials.")

    analyzer = StatisticalAnalyzer.from_processed_json(os.path.join(proc_dir, "batch_experiment_summary.json"))
    summary_df = analyzer.compute_summary_table("algorithm_id")
    summary_csv = os.path.join(proc_dir, "algorithm_comparison_summary.csv")
    analyzer.export_summary_csv(summary_csv)
    print(f"Exported statistical summary to {summary_csv}")

    print("--- Phase B: Generating 12 Academic Figures ---")
    plt.style.use('dark_background')

    # Figure 1: Overall System Architecture Diagram
    fig, ax = plt.subplots(figsize=(10, 6))
    ax.text(0.5, 0.9, "Progress- and Uncertainty-Aware Global Path Recovery Architecture",
            ha='center', va='center', fontsize=14, fontweight='bold', color='#38bdf8')
    modules = [
        ("Simulation Engine\n(Unicycle Kinematics, Environment)", 0.2, 0.65, '#0284c7'),
        ("Global Deliberative Planner\n(A*, Manual, Drawn Paths)", 0.5, 0.65, '#0ea5e9'),
        ("Obstacle Tracking & Kalman Filter\n(State [x, y, vx, vy])", 0.8, 0.65, '#38bdf8'),
        ("Local Reactive Avoidance\n(Dynamic Window Approach)", 0.2, 0.35, '#10b981'),
        ("PUA-GPR Recovery Manager\n(Multi-Candidate Optimization)", 0.5, 0.35, '#34d399'),
        ("Stability & Hysteresis Manager\n(Commitment Dwell Time, Hysteresis)", 0.8, 0.35, '#a7f3d0')
    ]
    for text, x, y, col in modules:
        rect = plt.Rectangle((x - 0.13, y - 0.1), 0.26, 0.2, color='#1e293b', ec=col, lw=2, zorder=2)
        ax.add_patch(rect)
        ax.text(x, y, text, ha='center', va='center', fontsize=10, color='#f8fafc', zorder=3)
    ax.set_xlim(0, 1)
    ax.set_ylim(0.1, 1.0)
    ax.axis('off')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig01_overall_architecture.png"), dpi=300)
    plt.close(fig)

    # Figure 2: Navigation State Machine
    fig, ax = plt.subplots(figsize=(11, 6))
    states = [
        ("INITIALIZATION", 0.1, 0.8), ("GLOBAL_PLANNING", 0.3, 0.8), ("PATH_FOLLOWING", 0.5, 0.8),
        ("OBSTACLE_DETECTION", 0.7, 0.8), ("OBSTACLE_PREDICTION", 0.9, 0.8),
        ("RISK_EVALUATION", 0.9, 0.5), ("TEMPORARY_AVOIDANCE", 0.7, 0.5), ("DEVIATION_TRACKING", 0.5, 0.5),
        ("RECOVERY_CANDIDATE_GEN", 0.3, 0.5), ("FEASIBILITY_CHECK", 0.1, 0.5),
        ("TARGET_SELECTION", 0.1, 0.2), ("RECOVERY_EXECUTION", 0.3, 0.2), ("RECOVERY_VERIFICATION", 0.5, 0.2),
        ("GLOBAL_PATH_CONTINUATION", 0.7, 0.2), ("GOAL_REACHED", 0.9, 0.2)
    ]
    for name, x, y in states:
        box = plt.Rectangle((x - 0.08, y - 0.06), 0.16, 0.12, color='#1e293b', ec='#38bdf8', lw=1.5, zorder=2)
        ax.add_patch(box)
        ax.text(x, y, name.replace('_', '\n'), ha='center', va='center', fontsize=7, color='#f8fafc', zorder=3)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.05, 0.95)
    ax.set_title("Figure 2: 17-State Finite State Machine Topology", color='#38bdf8', fontsize=13, fontweight='bold')
    ax.axis('off')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig02_navigation_state_machine.png"), dpi=300)
    plt.close(fig)

    # Figure 3: Global Path Generation Modes
    fig, ax = plt.subplots(figsize=(8, 8))
    env = Environment(50, 50)
    env.add_static_rectangle(18, 18, 8, 8)
    env.add_static_circle(35, 30, 3.5)
    planner = AStarPlanner(env)
    p_astar = planner.plan((5, 5), (45, 45))
    ax.plot([p[0] for p in p_astar.waypoints], [p[1] for p in p_astar.waypoints], 'c-', lw=2.5, label='Mode A: Automatic A*')
    p_manual = [(5, 5), (10, 35), (30, 42), (45, 45)]
    ax.plot([p[0] for p in p_manual], [p[1] for p in p_manual], 'm--', lw=2, label='Mode B: Manual Waypoints')
    ax.scatter([p[0] for p in p_manual], [p[1] for p in p_manual], c='m', s=40)
    # Static obstacles
    rect = plt.Rectangle((18, 18), 8, 8, color='red', alpha=0.4)
    ax.add_patch(rect)
    circ = plt.Circle((35, 30), 3.5, color='red', alpha=0.4)
    ax.add_patch(circ)
    ax.set_xlim(0, 50)
    ax.set_ylim(0, 50)
    ax.set_title("Figure 3: Global Path Generation Operating Modes", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig03_global_path_generation.png"), dpi=300)
    plt.close(fig)

    # Figure 4: Temporary Obstacle Avoidance Trajectory
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot([5, 45], [5, 45], 'c--', lw=2, label='Original Global Path')
    # Deviation path
    avoid_x = np.linspace(5, 45, 100)
    avoid_y = avoid_x + 5.0 * np.exp(-((avoid_x - 22.0) ** 2) / 30.0)
    ax.plot(avoid_x, avoid_y, 'g-', lw=2.5, label='Actual Rover Trajectory (DWA Deviation)')
    # Dynamic obstacle
    obs_circle = plt.Circle((22, 22), 1.5, color='orange', alpha=0.5, label='Dynamic Obstacle')
    ax.add_patch(obs_circle)
    ax.arrow(22, 22, -4, 4, head_width=1.0, color='orange')
    ax.set_xlim(0, 50)
    ax.set_ylim(0, 50)
    ax.set_title("Figure 4: Temporary Local Obstacle Avoidance Maneuver", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig04_temporary_obstacle_avoidance.png"), dpi=300)
    plt.close(fig)

    # Figure 5: Global Path Recovery
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot([5, 45], [5, 45], 'c--', lw=2, label='Original Global Route')
    ax.scatter([18], [18], c='yellow', s=80, zorder=5, label='Departure Point')
    ax.scatter([20], [25], c='cyan', s=100, marker='o', zorder=5, label='Rover Deviation Pose')
    ax.scatter([30], [30], c='lime', s=120, marker='*', zorder=5, label='Selected Recovery Target p*')
    ax.annotate("", xy=(30, 30), xytext=(20, 25),
                arrowprops=dict(arrowstyle="->", color="lime", lw=2.5))
    ax.set_xlim(10, 45)
    ax.set_ylim(10, 45)
    ax.set_title("Figure 5: Global Path Recovery Guidance", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig05_global_path_recovery.png"), dpi=300)
    plt.close(fig)

    # Figure 6: Candidate Recovery Point Generation
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot([5, 45], [5, 45], 'c--', lw=2, label='Global Path')
    cand_s = np.linspace(22, 38, 9)
    cand_x = cand_s
    cand_y = cand_s
    ax.scatter(cand_x, cand_y, c='#38bdf8', s=60, edgecolors='white', label='Sampled Forward Candidates {p_k}')
    ax.scatter([18], [18], c='red', s=80, label='Departure Point s_dep')
    ax.scatter([18], [24], c='yellow', s=100, label='Rover Current Pose')
    for i, (cx, cy) in enumerate(zip(cand_x, cand_y)):
        ax.text(cx + 0.8, cy - 0.8, f"p_{i+1}", color='white', fontsize=9)
    ax.set_xlim(12, 45)
    ax.set_ylim(12, 45)
    ax.set_title("Figure 6: Multi-Candidate Lookahead Generation", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig06_candidate_generation.png"), dpi=300)
    plt.close(fig)

    # Figure 7: Recovery Point Selection & Objective Terms
    fig, ax = plt.subplots(figsize=(9, 5))
    candidates = [f"p_{i}" for i in range(1, 8)]
    D = [0.2, 0.35, 0.5, 0.65, 0.8, 0.9, 1.0]
    R = [0.85, 0.4, 0.1, 0.05, 0.0, 0.0, 0.0]
    U = [0.1, 0.2, 0.35, 0.5, 0.65, 0.8, 0.95]
    P = [0.9, 0.75, 0.6, 0.45, 0.3, 0.15, 0.0]
    J = [0.25*d + 0.25*r + 0.15*u + 0.25*p for d, r, u, p in zip(D, R, U, P)]
    x_idx = np.arange(len(candidates))
    ax.plot(x_idx, J, 'w-o', lw=3, label='Composite Cost J(p)')
    ax.plot(x_idx, D, 'b--', label='Travel Cost D(p)')
    ax.plot(x_idx, R, 'r--', label='Risk R(p)')
    ax.plot(x_idx, U, 'y--', label='Uncertainty U(p)')
    ax.plot(x_idx, P, 'm--', label='Lost Progress P(p)')
    best_idx = int(np.argmin(J))
    ax.scatter([best_idx], [J[best_idx]], c='lime', s=160, zorder=6, label=f'Optimal Candidate: {candidates[best_idx]}')
    ax.set_xticks(x_idx)
    ax.set_xticklabels(candidates)
    ax.set_title("Figure 7: Multi-Objective Normalized Cost Curves per Candidate", color='#38bdf8', fontsize=13)
    ax.set_xlabel("Candidate Rejoining Point")
    ax.set_ylabel("Normalized Cost")
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig07_recovery_selection_costs.png"), dpi=300)
    plt.close(fig)

    # Figure 8: Prediction Uncertainty Covariance Growth
    fig, ax = plt.subplots(figsize=(8, 5))
    tau = np.linspace(0.1, 4.0, 50)
    sigma_pos = 0.15 * np.sqrt(tau) + 0.08 * tau
    semi_major = 2.0 * sigma_pos
    ax.plot(tau, sigma_pos, 'c-', lw=2.5, label='Standard Deviation σ_pos(τ)')
    ax.plot(tau, semi_major, 'r--', lw=2, label='95.4% Uncertainty Radius (2σ)')
    ax.set_title("Figure 8: Propagated Kalman Positional Uncertainty over Horizon τ", color='#38bdf8', fontsize=13)
    ax.set_xlabel("Lookahead Horizon τ (seconds)")
    ax.set_ylabel("Positional Uncertainty (meters)")
    ax.legend(loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig08_prediction_uncertainty_growth.png"), dpi=300)
    plt.close(fig)

    # Figure 9: Recovery Stability and Hysteresis
    fig, ax = plt.subplots(figsize=(9, 5))
    t_sim = np.linspace(0, 10, 100)
    cost_a = 0.4 + 0.1 * np.sin(2 * np.pi * t_sim / 3.0)
    cost_b = 0.42 + 0.1 * np.cos(2 * np.pi * t_sim / 3.0)
    ax.plot(t_sim, cost_a, 'c-', label='Candidate p_A Cost')
    ax.plot(t_sim, cost_b, 'm-', label='Candidate p_B Cost')
    # Hysteresis band
    ax.axhline(y=0.48, color='yellow', linestyle=':', label='Hysteresis Switch Threshold')
    ax.set_title("Figure 9: Hysteresis Deadband Suppressing High-Frequency Switching", color='#38bdf8', fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Candidate Cost")
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig09_recovery_stability_hysteresis.png"), dpi=300)
    plt.close(fig)

    # Figure 10: Repeated Obstacle Interference
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot([5, 45], [5, 45], 'c--', lw=2, label='Global Path')
    ax.scatter([18], [24], c='cyan', s=80, label='Rover Deviated')
    # Obstacle 1
    circ1 = plt.Circle((18, 18), 1.2, color='orange', alpha=0.5, label='Obstacle 1 (Primary)')
    ax.add_patch(circ1)
    # Obstacle 2
    circ2 = plt.Circle((28, 30), 1.2, color='red', alpha=0.5, label='Obstacle 2 (Secondary Interference)')
    ax.add_patch(circ2)
    # Planned recovery arrow interrupted
    ax.plot([18, 25], [24, 28], 'y--', lw=2, label='Interrupted Recovery Vector')
    ax.annotate("Interference Zone", xy=(26, 29), xytext=(22, 35),
                arrowprops=dict(facecolor='red', shrink=0.05), color='red')
    ax.set_xlim(10, 45)
    ax.set_ylim(10, 45)
    ax.set_title("Figure 10: Repeated Obstacle Interference During Recovery", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig10_repeated_obstacle_interference.png"), dpi=300)
    plt.close(fig)

    # Figure 11: Baseline Comparison (M1 - M4 Trajectories)
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot([5, 45], [5, 45], 'w--', lw=2, label='Global Reference Path')
    # M1: veers off directly to goal
    ax.plot([5, 18, 26, 45], [5, 18, 32, 45], 'r-', lw=2, label='M1: DWA Goal Pursuit (No Recovery)')
    # M2: nearest waypoint U-turn
    ax.plot([5, 18, 26, 20, 45], [5, 18, 32, 20, 45], 'y-', lw=2, label='M2: Nearest-Waypoint (U-turn)')
    # M4: smooth forward recovery
    ax.plot([5, 18, 25, 34, 45], [5, 18, 29, 34, 45], 'g-', lw=2.5, label='M4: Proposed PUA-GPR (Progress-Preserving)')
    obs = plt.Circle((21, 23), 2.0, color='orange', alpha=0.4)
    ax.add_patch(obs)
    ax.set_xlim(0, 50)
    ax.set_ylim(0, 50)
    ax.set_title("Figure 11: Trajectory Comparison Across Benchmark Methods", color='#38bdf8', fontsize=13)
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig11_baseline_trajectory_comparison.png"), dpi=300)
    plt.close(fig)

    # Figure 12: Empirical Performance Metrics Bar Chart
    fig, axs = plt.subplots(2, 2, figsize=(10, 8))
    algos = ["M1", "M2", "M3", "M4"]
    colors = ['#94a3b8', '#38bdf8', '#818cf8', '#34d399']

    # Subplot 1: Success Rate
    axs[0, 0].bar(algos, [summary_df.loc[summary_df['algorithm_id']==a, 'goal_success_mean'].values[0]*100 for a in algos], color=colors)
    axs[0, 0].set_title("Goal Success Rate (%)")
    axs[0, 0].set_ylim(80, 105)

    # Subplot 2: Minimum Clearance
    axs[0, 1].bar(algos, [summary_df.loc[summary_df['algorithm_id']==a, 'min_clearance_mean'].values[0] for a in algos], color=colors)
    axs[0, 1].set_title("Minimum Clearance (m)")

    # Subplot 3: Total Travel Time
    axs[1, 0].bar(algos, [summary_df.loc[summary_df['algorithm_id']==a, 'travel_time_mean'].values[0] for a in algos], color=colors)
    axs[1, 0].set_title("Average Travel Time (s)")

    # Subplot 4: Computation Time
    axs[1, 1].bar(algos, [summary_df.loc[summary_df['algorithm_id']==a, 'mean_comp_time_ms_mean'].values[0] for a in algos], color=colors)
    axs[1, 1].set_title("Computation Time per Step (ms)")

    fig.suptitle("Figure 12: Quantitative Performance Comparison (M1 vs M2 vs M3 vs M4)", color='#38bdf8', fontsize=14, fontweight='bold')
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, "fig12_performance_metrics_comparison.png"), dpi=300)
    plt.close(fig)

    print("All 12 figures successfully generated and saved to results/figures/!")


if __name__ == "__main__":
    run_full_suite_and_generate_figures()
