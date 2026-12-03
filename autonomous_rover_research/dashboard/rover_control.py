"""
Dashboard Page 3: Rover Kinematic and Physical Actuation Controls.
"""

import streamlit as st
import numpy as np


def render_rover_control():
    st.title("Rover Kinematics & Actuation Constraints")
    st.caption("Configure rover physical limits, unicycle motion bounds, and simulation playback parameters.")

    if "rover_params" not in st.session_state:
        st.session_state.rover_params = {
            "v_max": 1.5,
            "v_min": 0.0,
            "w_max": 1.2,
            "a_max": 0.8,
            "alpha_max": 1.5,
            "radius": 0.45,
            "initial_theta": 0.0,
            "playback_speed": 1.0
        }

    rp = st.session_state.rover_params

    col_phys, col_readout = st.columns([1.1, 1.0])

    with col_phys:
        st.subheader("Physical Kinematic Limits")

        c1, c2 = st.columns(2)
        with c1:
            rp["v_max"] = st.slider(
                "Max Forward Velocity (v_max in m/s)",
                min_value=0.2, max_value=4.0, value=float(rp["v_max"]), step=0.1
            )
            rp["v_min"] = st.slider(
                "Min Linear Velocity (v_min in m/s)",
                min_value=0.0, max_value=float(rp["v_max"]) - 0.1, value=float(rp["v_min"]), step=0.1
            )
            rp["w_max"] = st.slider(
                "Max Angular Velocity (w_max in rad/s)",
                min_value=0.2, max_value=3.0, value=float(rp["w_max"]), step=0.1
            )
            rp["radius"] = st.slider(
                "Rover Footprint Radius (meters)",
                min_value=0.2, max_value=1.5, value=float(rp["radius"]), step=0.05
            )

        with c2:
            rp["a_max"] = st.slider(
                "Max Linear Acceleration (a_max in m/s²)",
                min_value=0.2, max_value=3.0, value=float(rp["a_max"]), step=0.1
            )
            rp["alpha_max"] = st.slider(
                "Max Angular Acceleration (alpha_max in rad/s²)",
                min_value=0.2, max_value=4.0, value=float(rp["alpha_max"]), step=0.1
            )
            init_deg = st.slider(
                "Initial Heading (theta_0 in degrees)",
                min_value=-180.0, max_value=180.0, value=float(np.degrees(rp["initial_theta"])), step=5.0
            )
            rp["initial_theta"] = float(np.radians(init_deg))

        st.markdown("---")
        st.subheader("Simulation Playback Configuration")
        st.caption("Note: Playback speed adjusts dashboard animation rate without altering physical equations of motion.")
        rp["playback_speed"] = st.select_slider(
            "Playback Speed Multiplier",
            options=[0.25, 0.5, 1.0, 1.5, 2.0, 5.0],
            value=float(rp["playback_speed"])
        )

    with col_readout:
        st.subheader("Active Model Specifications")
        st.markdown(rf"""
        | Parameter | Value | Standard Unit | Physical Meaning |
        | :--- | :--- | :--- | :--- |
        | **$v_{{max}}$** | `{rp['v_max']:.2f}` | $\mathrm{{m/s}}$ | Peak forward cruising speed |
        | **$v_{{min}}$** | `{rp['v_min']:.2f}` | $\mathrm{{m/s}}$ | Minimum allowed speed |
        | **$\omega_{{max}}$** | `{rp['w_max']:.2f}` | $\mathrm{{rad/s}}$ | Peak turning rate ($\approx {np.degrees(rp['w_max']):.1f}^\circ/\mathrm{{s}}$) |
        | **$a_{{max}}$** | `{rp['a_max']:.2f}` | $\mathrm{{m/s^2}}$ | Maximum longitudinal traction |
        | **$\alpha_{{max}}$** | `{rp['alpha_max']:.2f}` | $\mathrm{{rad/s^2}}$ | Maximum rotational acceleration |
        | **$R_{{rover}}$** | `{rp['radius']:.2f}` | $\mathrm{{m}}$ | Geometric safety collision circle |
        | **$\Delta t$** | `0.10` | $\mathrm{{s}}$ | Numerical integration step |
        """)

        st.info("Configuration is synchronized with the live simulation and automated experiment engines.")
