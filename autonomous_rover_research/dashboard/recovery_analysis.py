"""
Dashboard Page 5: In-Depth Recovery Candidate & Cost Analysis.
"""

import streamlit as st
import pandas as pd
import numpy as np
import plotly.express as px
import plotly.graph_objects as go

from ..simulation.simulator import Simulator


def render_recovery_analysis():
    st.title("Progress-Aware Recovery Analysis")
    st.caption("Inspect candidate rejoining point selection, feasibility filters, and multi-objective cost terms.")

    if "active_simulator" not in st.session_state or st.session_state.active_simulator is None:
        from .live_simulation import _initialize_active_simulator
        _initialize_active_simulator()

    sim: Simulator = st.session_state.active_simulator

    c1, c2, c3, c4 = st.columns(4)
    c1.metric("Deviation State", "Active" if sim.deviation_detector.is_deviated else "Nominal")
    c2.metric("Departure Progress", f"{sim.deviation_detector.departure_progress_s:.2f} m")
    c3.metric("Current Deviation", f"{sim.deviation_detector.current_deviation:.2f} m")
    c4.metric("Active Decision", sim.last_decision_reason)

    st.markdown("---")

    col_table, col_chart = st.columns([1.2, 1.0])

    with col_table:
        st.subheader("Candidate Waypoint Evaluation Table")
        if sim.all_candidates:
            records = [c.to_dict() for c in sim.all_candidates]
            df_cands = pd.DataFrame(records)

            st.dataframe(
                df_cands[[
                    "index", "x", "y", "progress_s", "is_feasible", "rejection_reason",
                    "cost_distance", "cost_risk", "cost_uncertainty", "cost_progress", "cost_switching", "total_cost"
                ]],
                use_container_width=True
            )
        else:
            st.info("No active recovery candidates currently sampled (Rover is following nominal path). Advance simulation in Page 4 until an obstacle deviation occurs to observe live recovery candidate evaluation.")

    with col_chart:
        st.subheader("Multi-Objective Cost Breakdown")
        if sim.all_candidates and any(c.is_feasible for c in sim.all_candidates):
            feasible_cands = [c for c in sim.all_candidates if c.is_feasible]
            indices = [f"P_{c.index}" for c in feasible_cands]

            fig_bar = go.Figure()
            fig_bar.add_trace(go.Bar(name="Travel Cost D(p)", x=indices, y=[c.cost_distance for c in feasible_cands], marker_color="#38bdf8"))
            fig_bar.add_trace(go.Bar(name="Collision Risk R(p)", x=indices, y=[c.cost_risk for c in feasible_cands], marker_color="#f87171"))
            fig_bar.add_trace(go.Bar(name="Uncertainty U(p)", x=indices, y=[c.cost_uncertainty for c in feasible_cands], marker_color="#fb923c"))
            fig_bar.add_trace(go.Bar(name="Progress Penalty P(p)", x=indices, y=[c.cost_progress for c in feasible_cands], marker_color="#a78bfa"))
            fig_bar.add_trace(go.Bar(name="Switching Penalty S(p)", x=indices, y=[c.cost_switching for c in feasible_cands], marker_color="#facc15"))

            fig_bar.update_layout(
                barmode="stack",
                title="Normalized Objective Cost Components per Candidate",
                paper_bgcolor="#0b0f19",
                plot_bgcolor="#0f172a",
                font=dict(color="#cbd5e1"),
                xaxis=dict(title="Candidate Index"),
                yaxis=dict(title="Weighted Cost Component"),
                legend=dict(orientation="h", y=-0.2)
            )
            st.plotly_chart(fig_bar, use_container_width=True)
        else:
            st.write("Candidate cost visualization will appear when candidates are generated.")

    st.markdown("---")
    st.subheader("Decision Interpretation & Rejection Rationale")
    if sim.active_recovery_candidate:
        ac = sim.active_recovery_candidate
        st.success(f"""
        **Winning Rejoining Candidate: Waypoint Index {ac.index} at ({ac.x:.2f}, {ac.y:.2f})**
        * Cumulative route progress: **{ac.progress_s:.2f} m** (Forward progress past departure: **{ac.progress_s - sim.deviation_detector.departure_progress_s:.2f} m**).
        * Total composite cost $J(p^*)$: **{ac.total_cost:.3f}**.
        * Selection mechanism: **{sim.last_decision_reason}**.
        """)
    else:
        st.info("When an obstacle avoidance maneuver occurs, this panel explains the mathematical selection of the winning rejoining point.")
