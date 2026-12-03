"""
Dashboard Page 7: Experiment Laboratory.
Interactive batch test runner for scenario benchmarks and algorithm evaluations.
"""

import os
import streamlit as st
import pandas as pd

from ..experiments.scenarios import ScenarioRegistry
from ..experiments.experiment_runner import ExperimentRunner
from ..experiments.statistical_analysis import StatisticalAnalyzer


def render_experiment_lab():
    st.title("Experiment Laboratory & Benchmark Suite")
    st.caption("Configure and execute automated multi-trial simulation batches across algorithms M1-M4.")

    col_setup, col_exec = st.columns([1, 1.2])

    with col_setup:
        st.subheader("Benchmark Setup")
        all_scenarios = ScenarioRegistry.list_all()

        selected_scenarios = st.multiselect(
            "Select Scenarios to Test (Slide 1):",
            options=all_scenarios,
            default=["scenario_a", "scenario_b", "scenario_c", "scenario_d"]
        )

        selected_algorithms = st.multiselect(
            "Select Algorithms:",
            options=["M1", "M2", "M3", "M4"],
            default=["M1", "M2", "M3", "M4"]
        )

        num_trials = st.slider("Trials per Configuration (Seeds)", min_value=1, max_value=10, value=3)
        base_seed = st.number_input("Base Random Seed", value=42)

        st.info(f"Total planned runs: {len(selected_scenarios) * len(selected_algorithms) * num_trials}")

        if st.button("Launch Experiment Suite", type="primary"):
            if not selected_scenarios or not selected_algorithms:
                st.warning("Please select at least one scenario and one algorithm.")
            else:
                runner = ExperimentRunner(
                    raw_output_dir="autonomous_rover_research/results/raw",
                    processed_output_dir="autonomous_rover_research/results/processed"
                )
                progress_bar = st.progress(0.0)
                status_text = st.empty()

                total = len(selected_scenarios) * len(selected_algorithms) * num_trials
                current = 0
                results = []

                for scen in selected_scenarios:
                    for algo in selected_algorithms:
                        for t in range(num_trials):
                            current += 1
                            seed = int(base_seed + t * 17)
                            status_text.text(f"Executing trial {current}/{total}: {scen} [{algo}] (seed={seed})")
                            try:
                                m = runner.run_single_trial(scen, algo, seed=seed)
                                results.append(m)
                            except Exception as e:
                                st.error(f"Error in {scen}-{algo}: {e}")
                            progress_bar.progress(current / total)

                status_text.text(f"Completed {len(results)} experimental trials successfully!")
                progress_bar.progress(1.0)

                # Recompute statistical summary
                analyzer = StatisticalAnalyzer([m.to_dict() for m in results])
                analyzer.export_summary_csv("autonomous_rover_research/results/processed/algorithm_comparison_summary.csv")
                st.success("Results saved to results/processed/algorithm_comparison_summary.csv")
                st.rerun()

    with col_exec:
        st.subheader("Saved Experiment Records")
        summary_csv = "autonomous_rover_research/results/processed/algorithm_comparison_summary.csv"
        if os.path.exists(summary_csv):
            df = pd.read_csv(summary_csv)
            st.dataframe(df, use_container_width=True)

            with open(summary_csv, "rb") as f:
                st.download_button(
                    label="Download Summary CSV",
                    data=f,
                    file_name="algorithm_comparison_summary.csv",
                    mime="text/csv"
                )
        else:
            st.info("No experiment records found on disk. Click 'Launch Experiment Suite' to run benchmarks.")
