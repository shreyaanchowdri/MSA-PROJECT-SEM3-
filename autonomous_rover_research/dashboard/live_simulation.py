"""
Dashboard Page 4: Interactive Live Simulation.
Displays real-time trajectory trails, dynamic obstacle predictions,
candidate rejoining points, and 17-state navigation FSM.
"""

from typing import Dict, Any, List, Optional
import streamlit as st
import numpy as np
import plotly.graph_objects as go
import time

from ..simulation.environment import Environment
from ..simulation.rover import Rover
from ..simulation.obstacles import DynamicObstacle
from ..simulation.simulator import Simulator
from ..planning.global_planner import GlobalPath, AStarPlanner
from .ui_helpers import create_base_environment_figure, draw_environment_elements


def render_live_simulation():
    st.title("Live Navigation & Dynamic Recovery Simulation")

    # Ensure simulator instance exists in session state
    if "active_simulator" not in st.session_state or st.session_state.active_simulator is None:
        _initialize_active_simulator("scenario_a")

    sim: Simulator = st.session_state.active_simulator

    # Scenario & Algorithm Selection Bar
    col_scen, col_algo = st.columns([1.5, 1.5])
    with col_scen:
        scen_options = {
            "scenario_a": "Scenario A -- Predictable Motion",
            "scenario_b": "Scenario B -- Gradual Change",
            "scenario_c": "Scenario C -- Sudden Change",
            "scenario_d": "Scenario D -- Multiple Obstacles",
            "single_crossing": "Single Crossing (Classic)",
            "narrow_passage": "Narrow Corridor Passage",
            "repeated_interference": "Repeated Interference",
            "multiple_dynamic": "Multiple Dynamic Obstacles"
        }
        current_scen_id = st.session_state.get("active_scenario_id", "scenario_a")
        chosen_scen = st.selectbox(
            "Evaluation Scenario (Slide 1):",
            list(scen_options.keys()),
            format_func=lambda k: scen_options.get(k, k),
            index=list(scen_options.keys()).index(current_scen_id) if current_scen_id in scen_options else 0
        )
        if chosen_scen != current_scen_id:
            st.session_state.active_scenario_id = chosen_scen
            _initialize_active_simulator(chosen_scen)
            st.rerun()

    with col_algo:
        selected_algo = st.selectbox(
            "Active Algorithm Framework:",
            ["M4: Proposed PUA-GPR", "M1: Conventional DWA", "M2: Nearest-Waypoint", "M3: Fixed-Lookahead"],
            index=["M4", "M1", "M2", "M3"].index(sim.algorithm_id)
        )
        new_algo_id = selected_algo.split(":")[0].strip()
        if new_algo_id != sim.algorithm_id:
            sim.algorithm_id = new_algo_id
            sim.reset()
            st.rerun()

    # Playback Control Bar
    col_btn1, col_btn2, col_btn3, col_btn4 = st.columns(4)

    with col_btn1:
        if st.button("Step Forward (10x)"):
            for _ in range(10):
                sim.step()
                if sim.is_finished:
                    break
            st.rerun()

    with col_btn2:
        if st.button("Step Forward (1x)"):
            sim.step()
            st.rerun()

    with col_btn3:
        if st.button("Run to Finish"):
            with st.spinner("Simulating..."):
                for _ in range(500):
                    sim.step()
                    if sim.is_finished:
                        break
            st.rerun()

    with col_btn4:
        if st.button("Reset Sim"):
            sim.reset()
            st.rerun()

    # Telemetry metrics row
    tel = sim.get_telemetry()

    m1, m2, m3, m4, m5, m6 = st.columns(6)
    m1.metric("Sim Time", f"{tel['sim_time']:.2f} s")
    m2.metric("Nav State", tel["state"])
    m3.metric("Rover Speed", f"{tel['rover']['v']:.2f} m/s")
    m4.metric("Min Clearance", f"{tel['min_clearance_observed']:.2f} m")
    m5.metric("Path Deviation", f"{tel['current_deviation']:.2f} m")
    m6.metric("Target Switches", tel["target_switches"])

    # Build Visualization Figure
    fig = create_base_environment_figure(width=sim.env.width, height=sim.env.height, title=f"Simulation View [{sim.algorithm_id}]")
    draw_environment_elements(fig, sim.env)

    # 1. Global Route
    if sim.global_path is not None:
        gpx = [p[0] for p in sim.global_path.waypoints]
        gpy = [p[1] for p in sim.global_path.waypoints]
        fig.add_trace(go.Scatter(
            x=gpx, y=gpy,
            mode="lines",
            name="Original Global Path",
            line=dict(color="#38bdf8", width=3, dash="dot")
        ))
        # Start and Destination
        fig.add_trace(go.Scatter(
            x=[gpx[0]], y=[gpy[0]],
            mode="markers+text", name="Source S",
            marker=dict(symbol="circle", size=12, color="#10b981"),
            text=["S"], textposition="top center"
        ))
        fig.add_trace(go.Scatter(
            x=[gpx[-1]], y=[gpy[-1]],
            mode="markers+text", name="Goal G",
            marker=dict(symbol="star", size=14, color="#f59e0b"),
            text=["G"], textposition="top center"
        ))

    # 2. Historical Rover Trajectory Trail
    if len(sim.rover.history) > 1:
        hist_x = [s.x for s in sim.rover.history]
        hist_y = [s.y for s in sim.rover.history]
        fig.add_trace(go.Scatter(
            x=hist_x, y=hist_y,
            mode="lines",
            name="Actual Trajectory",
            line=dict(color="#00f2fe", width=2.5)
        ))

    # 3. Rover Footprint Circle and Heading Arrow
    rx = sim.rover.state.x
    ry = sim.rover.state.y
    r_radius = sim.rover.radius
    r_theta = sim.rover.state.theta

    fig.add_shape(
        type="circle",
        x0=rx - r_radius, y0=ry - r_radius,
        x1=rx + r_radius, y1=ry + r_radius,
        line=dict(color="#38bdf8", width=2),
        fillcolor="rgba(56, 189, 248, 0.4)"
    )
    # Heading line
    head_len = 1.2
    fig.add_trace(go.Scatter(
        x=[rx, rx + head_len * np.cos(r_theta)],
        y=[ry, ry + head_len * np.sin(r_theta)],
        mode="lines",
        name="Heading",
        line=dict(color="#ffffff", width=3)
    ))

    # 4. Dynamic Obstacles & Predictions
    for obs in sim.dynamic_obstacles:
        fig.add_shape(
            type="circle",
            x0=obs.x - obs.radius, y0=obs.y - obs.radius,
            x1=obs.x + obs.radius, y1=obs.y + obs.radius,
            line=dict(color="#f97316", width=2),
            fillcolor="rgba(249, 115, 22, 0.6)"
        )
        # Predicted trajectory rollout
        track = sim.tracker.get_track(obs.id)
        if track is not None:
            pred_traj = sim.motion_predictor.predict_track_trajectory(track)
            px = [p[1] for p in pred_traj]
            py = [p[2] for p in pred_traj]
            fig.add_trace(go.Scatter(
                x=px, y=py,
                mode="lines+markers",
                name=f"Obs {obs.id} Prediction",
                line=dict(color="#fb923c", width=1.5, dash="dash"),
                marker=dict(size=4)
            ))

    # 5. Recovery Candidates (if deviated/recovering)
    if sim.all_candidates:
        c_feas_x = [c.x for c in sim.all_candidates if c.is_feasible]
        c_feas_y = [c.y for c in sim.all_candidates if c.is_feasible]
        c_infeas_x = [c.x for c in sim.all_candidates if not c.is_feasible]
        c_infeas_y = [c.y for c in sim.all_candidates if not c.is_feasible]

        if c_feas_x:
            fig.add_trace(go.Scatter(
                x=c_feas_x, y=c_feas_y,
                mode="markers",
                name="Feasible Candidates",
                marker=dict(symbol="circle-open", size=10, color="#4ade80", line=dict(width=2))
            ))
        if c_infeas_x:
            fig.add_trace(go.Scatter(
                x=c_infeas_x, y=c_infeas_y,
                mode="markers",
                name="Infeasible Candidates",
                marker=dict(symbol="x", size=8, color="#94a3b8")
            ))

    # 6. Selected Active Recovery Target
    if sim.active_recovery_candidate is not None:
        ac = sim.active_recovery_candidate
        fig.add_trace(go.Scatter(
            x=[ac.x], y=[ac.y],
            mode="markers+text",
            name="Selected Target p*",
            marker=dict(symbol="diamond", size=14, color="#eab308", line=dict(color="#ffffff", width=2)),
            text=["Target p*"],
            textposition="top center"
        ))

    st.plotly_chart(fig, use_container_width=True)

    # Status info
    if sim.goal_reached:
        st.success(f"Goal reached successfully at t={sim.sim_time:.2f} s! No collisions detected.")
    elif sim.collision_occurred:
        st.error(f"Collision detected at t={sim.sim_time:.2f} s!")


def _initialize_active_simulator(scenario_id: str = "scenario_a"):
    """Initializes or restores simulator from session state configuration."""
    from ..experiments.scenarios import ScenarioRegistry
    scenario = ScenarioRegistry.get_scenario(scenario_id)
    if scenario is None:
        scenario = ScenarioRegistry.get_scenario("scenario_a")
    env, rover, obstacles, path = scenario.build()

    active_algo = "M4"
    if "active_simulator" in st.session_state and st.session_state.active_simulator is not None:
        active_algo = st.session_state.active_simulator.algorithm_id

    sim = Simulator(
        environment=env,
        rover=rover,
        algorithm_id=active_algo,
        dt=0.08
    )
    sim.set_global_path(path)
    for o in obstacles:
        sim.add_dynamic_obstacle(o)

    st.session_state.active_simulator = sim
    st.session_state.active_scenario_id = scenario_id
