"""
Main Streamlit Application Entrypoint for Autonomous Rover Navigation Research Dashboard.
"""

import sys
import os

# Ensure package root is in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import streamlit as st

# Configure wide layout and page metadata
st.set_page_config(
    page_title="Autonomous Rover Navigation Research",
    page_icon="🤖",
    layout="wide",
    initial_sidebar_state="expanded"
)

from autonomous_rover_research.dashboard.ui_helpers import apply_custom_theme
from autonomous_rover_research.dashboard.overview import render_overview
from autonomous_rover_research.dashboard.environment_designer import render_environment_designer
from autonomous_rover_research.dashboard.rover_control import render_rover_control
from autonomous_rover_research.dashboard.live_simulation import render_live_simulation
from autonomous_rover_research.dashboard.recovery_analysis import render_recovery_analysis
from autonomous_rover_research.dashboard.prediction_analysis import render_prediction_analysis
from autonomous_rover_research.dashboard.experiment_lab import render_experiment_lab
from autonomous_rover_research.dashboard.performance import render_performance
from autonomous_rover_research.dashboard.research_report import render_research_report
from autonomous_rover_research.dashboard.diagnostics import render_diagnostics


def main():
    apply_custom_theme()

    st.sidebar.title("🤖 Navigation Lab")
    st.sidebar.caption("PUA-GPR Research Platform")

    pages = {
        "1. Executive Overview": render_overview,
        "2. Environment Designer": render_environment_designer,
        "3. Rover Control": render_rover_control,
        "4. Live Simulation": render_live_simulation,
        "5. Recovery Analysis": render_recovery_analysis,
        "6. Prediction & Uncertainty": render_prediction_analysis,
        "7. Experiment Laboratory": render_experiment_lab,
        "8. Performance Analytics": render_performance,
        "9. Research Report": render_research_report,
        "10. Logs & Diagnostics": render_diagnostics
    }

    selection = st.sidebar.radio("Navigate to Page:", list(pages.keys()))

    st.sidebar.markdown("---")
    st.sidebar.markdown("""
    **Research Title:**
    *Progress- and Uncertainty-Aware Global Path Recovery for Autonomous Mobile Robots in Dynamic Environments*
    """)

    # Render chosen page
    page_func = pages[selection]
    page_func()


if __name__ == "__main__":
    main()
