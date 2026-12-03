"""
Dashboard Page 6: Obstacle Motion Prediction, Covariance Growth, and Reliability.
"""

import streamlit as st
import numpy as np
import pandas as pd
import plotly.graph_objects as go

from ..simulation.simulator import Simulator


def render_prediction_analysis():
    st.title("Dynamic Obstacle Prediction & Uncertainty Analysis")
    st.caption("Inspect Kalman state estimation, time-growing covariance matrices, and prediction reliability.")

    if "active_simulator" not in st.session_state or st.session_state.active_simulator is None:
        from .live_simulation import _initialize_active_simulator
        _initialize_active_simulator()

    sim: Simulator = st.session_state.active_simulator

    st.markdown(r"""
    > **Theoretical Distinction:**
    > * **Observed Prediction Error ($e_t = \|z_{actual} - \hat{z}_{pred}\|$):** Empirical error measured retrospectively from sensor observations.
    > * **Estimated Predictive Uncertainty ($\Sigma(\tau)$):** Propagated covariance matrix growing over lookahead time $\tau$.
    > * **Prediction Reliability ($\Lambda(t) = \exp(-\bar{e}/\sigma_{ref})$):** Trust coefficient scaling safety boundaries under target maneuvers.
    """)

    if not sim.dynamic_obstacles:
        st.info("No dynamic obstacles present in the active simulation.")
        return

    selected_obs = st.selectbox(
        "Select Dynamic Obstacle to Inspect:",
        [f"Obstacle {o.id} ({o.pattern})" for o in sim.dynamic_obstacles]
    )
    obs_id = int(selected_obs.split()[1])
    obs = next(o for o in sim.dynamic_obstacles if o.id == obs_id)
    track = sim.tracker.get_track(obs_id)

    c1, c2, c3, c4 = st.columns(4)
    c1.metric("Pattern", obs.pattern)
    c1.caption(f"Speed: {obs.speed:.2f} m/s")

    if track is not None:
        c2.metric("Kalman Pos", f"({track.position[0]:.2f}, {track.position[1]:.2f})")
        c3.metric("Kalman Vel", f"({track.velocity[0]:.2f}, {track.velocity[1]:.2f}) m/s")
        rel = sim.reliability_monitor.get_reliability(obs_id)
        c4.metric("Reliability Λ(t)", f"{rel:.2f}", "Stable" if rel > 0.5 else "Maneuvering")
    else:
        c2.metric("Kalman Pos", "Initializing")
        c3.metric("Kalman Vel", "Initializing")
        c4.metric("Reliability Λ(t)", "1.00")

    st.markdown("---")

    col_cov, col_res = st.columns(2)

    with col_cov:
        st.subheader("Covariance Growth Over Horizon τ")
        if track is not None:
            tau_vals = np.linspace(0.1, 4.0, 20)
            sigmas = []
            for tau in tau_vals:
                unc = sim.uncertainty_estimator.get_position_uncertainty_metrics(track, tau)
                sigmas.append(unc["sigma_max"])

            fig_cov = go.Figure()
            fig_cov.add_trace(go.Scatter(
                x=tau_vals, y=sigmas,
                mode="lines+markers",
                name="σ_max(τ)",
                line=dict(color="#fb923c", width=2.5)
            ))
            fig_cov.update_layout(
                title="Positional Uncertainty Growth σ_max(τ)",
                xaxis=dict(title="Lookahead Horizon τ (seconds)"),
                yaxis=dict(title="Max Standard Deviation σ (meters)"),
                paper_bgcolor="#0b0f19",
                plot_bgcolor="#0f172a",
                font=dict(color="#cbd5e1")
            )
            st.plotly_chart(fig_cov, use_container_width=True)
        else:
            st.write("Tracking filter initializing...")

    with col_res:
        st.subheader("Rolling Prediction Error Residual History")
        if track is not None and track.residual_history:
            fig_res = go.Figure()
            fig_res.add_trace(go.Scatter(
                y=track.residual_history,
                mode="lines+markers",
                name="Residual e_t",
                line=dict(color="#38bdf8", width=2)
            ))
            fig_res.add_hline(
                y=sim.reliability_monitor.maneuver_threshold,
                line_dash="dash", line_color="#ef4444",
                annotation_text="Maneuver Threshold",
                annotation_position="top left"
            )
            fig_res.update_layout(
                title="Observation Residuals (Recent Frames)",
                xaxis=dict(title="Recent Observation Cycles"),
                yaxis=dict(title="Residual Error (meters)"),
                paper_bgcolor="#0b0f19",
                plot_bgcolor="#0f172a",
                font=dict(color="#cbd5e1")
            )
            st.plotly_chart(fig_res, use_container_width=True)
        else:
            st.write("No residual data yet.")
