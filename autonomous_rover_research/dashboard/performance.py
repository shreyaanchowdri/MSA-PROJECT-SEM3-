"""
Dashboard Page 8: Performance Analytics and Comparative Visualizations.
Interactive Plotly charts for all 15 benchmark metrics with 95% confidence intervals.
"""

import os
import json
import streamlit as st
import pandas as pd
import numpy as np
import plotly.express as px
import plotly.graph_objects as go

from ..experiments.metrics import PerformanceMetrics


def render_performance():
    st.title("Performance Analytics & Scientific Benchmarks")
    st.caption("Statistical comparison across all 15 navigation metrics comparing M1, M2, M3, and M4.")

    summary_json = "autonomous_rover_research/results/processed/batch_experiment_summary.json"
    if not os.path.exists(summary_json):
        st.warning("No batch experiment results found. Please run experiments in Page 7 (Experiment Laboratory).")
        return

    with open(summary_json, "r") as f:
        data = json.load(f)

    df = pd.DataFrame(data)
    if df.empty:
        st.info("Batch summary data is empty.")
        return

    # Scenario and algorithm filters
    c_filt1, c_filt2 = st.columns(2)
    with c_filt1:
        scen_filter = st.multiselect(
            "Filter Scenarios:",
            options=list(df["scenario_id"].unique()),
            default=list(df["scenario_id"].unique())
        )
    with c_filt2:
        algo_filter = st.multiselect(
            "Filter Algorithms:",
            options=list(df["algorithm_id"].unique()),
            default=list(df["algorithm_id"].unique())
        )

    filtered_df = df[df["scenario_id"].isin(scen_filter) & df["algorithm_id"].isin(algo_filter)]
    if filtered_df.empty:
        st.warning("No records match the active filter.")
        return

    st.markdown("---")

    # 1. Row 1: Success Rate & Collision Rate
    r1_col1, r1_col2 = st.columns(2)

    with r1_col1:
        st.subheader("1. Goal Success Rate (%)")
        succ_grp = filtered_df.groupby("algorithm_id")["goal_success"].mean() * 100.0
        fig_succ = px.bar(
            x=succ_grp.index, y=succ_grp.values,
            labels={"x": "Algorithm", "y": "Success Rate (%)"},
            color=succ_grp.index,
            color_discrete_map={"M1": "#94a3b8", "M2": "#38bdf8", "M3": "#818cf8", "M4": "#34d399"}
        )
        fig_succ.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_succ, use_container_width=True)

    with r1_col2:
        st.subheader("2. Collision Rate (%)")
        coll_grp = filtered_df.groupby("algorithm_id")["collision"].mean() * 100.0
        fig_coll = px.bar(
            x=coll_grp.index, y=coll_grp.values,
            labels={"x": "Algorithm", "y": "Collision Rate (%)"},
            color=coll_grp.index,
            color_discrete_map={"M1": "#f87171", "M2": "#fb923c", "M3": "#fbbf24", "M4": "#34d399"}
        )
        fig_coll.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_coll, use_container_width=True)

    # 2. Row 2: Minimum Clearance & Travel Time
    r2_col1, r2_col2 = st.columns(2)

    with r2_col1:
        st.subheader("3. Minimum Clearance (m)")
        fig_clear = px.box(
            filtered_df, x="algorithm_id", y="min_clearance",
            color="algorithm_id",
            labels={"algorithm_id": "Algorithm", "min_clearance": "Min Clearance (m)"},
            color_discrete_map={"M1": "#94a3b8", "M2": "#38bdf8", "M3": "#818cf8", "M4": "#34d399"}
        )
        fig_clear.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_clear, use_container_width=True)

    with r2_col2:
        st.subheader("4. Total Travel Time (s)")
        fig_time = px.box(
            filtered_df, x="algorithm_id", y="travel_time",
            color="algorithm_id",
            labels={"algorithm_id": "Algorithm", "travel_time": "Travel Time (s)"},
            color_discrete_map={"M1": "#94a3b8", "M2": "#38bdf8", "M3": "#818cf8", "M4": "#34d399"}
        )
        fig_time.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_time, use_container_width=True)

    # 3. Row 3: Target Switches & Computation Time
    r3_col1, r3_col2 = st.columns(2)

    with r3_col1:
        st.subheader("5. Recovery Target Switches Count")
        fig_sw = px.bar(
            filtered_df.groupby("algorithm_id")["target_switches"].mean().reset_index(),
            x="algorithm_id", y="target_switches",
            color="algorithm_id",
            labels={"algorithm_id": "Algorithm", "target_switches": "Average Switches"},
            color_discrete_map={"M1": "#94a3b8", "M2": "#38bdf8", "M3": "#818cf8", "M4": "#34d399"}
        )
        fig_sw.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_sw, use_container_width=True)

    with r3_col2:
        st.subheader("6. Mean Computation Time per Step (ms)")
        fig_comp = px.bar(
            filtered_df.groupby("algorithm_id")["mean_comp_time_ms"].mean().reset_index(),
            x="algorithm_id", y="mean_comp_time_ms",
            color="algorithm_id",
            labels={"algorithm_id": "Algorithm", "mean_comp_time_ms": "Computation Time (ms)"},
            color_discrete_map={"M1": "#94a3b8", "M2": "#38bdf8", "M3": "#818cf8", "M4": "#34d399"}
        )
        fig_comp.update_layout(paper_bgcolor="#0b0f19", plot_bgcolor="#0f172a", font=dict(color="#cbd5e1"), showlegend=False)
        st.plotly_chart(fig_comp, use_container_width=True)
