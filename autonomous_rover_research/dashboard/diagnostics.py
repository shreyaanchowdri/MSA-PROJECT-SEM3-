"""
Dashboard Page 10: Event Diagnostics and System Logs.
"""

import streamlit as st
import pandas as pd
from ..simulation.simulator import Simulator


def render_diagnostics():
    st.title("System Diagnostics & Event Logs")
    st.caption("Inspect timestamped finite state machine transitions, safety warnings, and decision logs.")

    if "active_simulator" not in st.session_state or st.session_state.active_simulator is None:
        from .live_simulation import _initialize_active_simulator
        _initialize_active_simulator()

    sim: Simulator = st.session_state.active_simulator

    c1, c2, c3 = st.columns(3)
    c1.metric("Logged State Events", len(sim.fsm.history))
    c2.metric("Emergency Stops", sim.emergency_stop_count)
    c3.metric("Switches Prevented", sim.stability_manager.unnecessary_switches_prevented)

    st.markdown("---")
    st.subheader("FSM Transition Trace")

    if sim.fsm.history:
        records = [e.to_dict() for e in sim.fsm.history]
        df_events = pd.DataFrame(records)

        # Filter by state
        search_query = st.text_input("Filter events by keyword:", "")
        if search_query:
            df_events = df_events[
                df_events["from_state"].str.contains(search_query, case=False) |
                df_events["to_state"].str.contains(search_query, case=False) |
                df_events["reason"].str.contains(search_query, case=False)
            ]

        st.dataframe(
            df_events.rename(columns={
                "sim_time": "Time (s)",
                "from_state": "Previous State",
                "to_state": "New State",
                "reason": "Transition Trigger Reason"
            }),
            use_container_width=True
        )
    else:
        st.info("No transition events logged yet.")
