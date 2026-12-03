"""
UI helpers, custom dark laboratory CSS themes, and Plotly map renderers.
"""

from typing import Dict, Any, List, Optional, Tuple
import numpy as np
import plotly.graph_objects as go
import streamlit as st


def apply_custom_theme():
    """Injects high-contrast dark robotics research laboratory styling."""
    st.markdown("""
    <style>
        /* Main background and font */
        .stApp {
            background-color: #0b0f19;
            color: #e2e8f0;
            font-family: 'Inter', -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
        }

        /* Sidebar */
        [data-testid="stSidebar"] {
            background-color: #111827;
            border-right: 1px solid #1f2937;
        }

        /* Metric cards */
        div[data-testid="stMetric"] {
            background-color: #1e293b;
            border: 1px solid #334155;
            padding: 12px 16px;
            border-radius: 8px;
            box-shadow: 0 4px 6px -1px rgba(0, 0, 0, 0.3);
        }
        div[data-testid="stMetricValue"] {
            color: #38bdf8 !important;
            font-weight: 700;
        }
        div[data-testid="stMetricLabel"] {
            color: #94a3b8 !important;
            font-size: 0.85rem;
            text-transform: uppercase;
            letter-spacing: 0.05em;
        }

        /* Tabs and headers */
        h1, h2, h3, h4 {
            color: #f8fafc;
            font-weight: 600;
            letter-spacing: -0.02em;
        }
        h1 {
            border-bottom: 2px solid #0284c7;
            padding-bottom: 8px;
        }

        /* Buttons */
        .stButton > button {
            background-color: #0284c7;
            color: white;
            border: none;
            border-radius: 6px;
            font-weight: 600;
            padding: 8px 16px;
            transition: all 0.2s ease;
        }
        .stButton > button:hover {
            background-color: #0369a1;
            box-shadow: 0 0 12px rgba(2, 132, 199, 0.5);
        }

        /* Status tags */
        .status-badge {
            display: inline-block;
            padding: 4px 10px;
            border-radius: 12px;
            font-size: 0.8rem;
            font-weight: 600;
        }
        .badge-active { background-color: #0369a1; color: #bae6fd; }
        .badge-safe { background-color: #065f46; color: #a7f3d0; }
        .badge-warning { background-color: #854d0e; color: #fef08a; }
        .badge-danger { background-color: #991b1b; color: #fecaca; }
    </style>
    """, unsafe_allow_html=True)


def create_base_environment_figure(
    width: float = 50.0,
    height: float = 50.0,
    title: str = "Autonomous Rover Navigation Environment"
) -> go.Figure:
    """Creates a standardized Plotly figure with 1:1 aspect ratio, dark theme, and grid."""
    fig = go.Figure()
    fig.update_layout(
        title=dict(text=title, font=dict(color="#f8fafc", size=16)),
        xaxis=dict(
            title="X (meters)",
            range=[-1.0, width + 1.0],
            zeroline=True,
            zerolinecolor="#334155",
            gridcolor="#1e293b",
            tickcolor="#64748b",
            tickfont=dict(color="#94a3b8"),
            constrain="domain"
        ),
        yaxis=dict(
            title="Y (meters)",
            range=[-1.0, height + 1.0],
            zeroline=True,
            zerolinecolor="#334155",
            gridcolor="#1e293b",
            tickcolor="#64748b",
            tickfont=dict(color="#94a3b8"),
            scaleanchor="x",
            scaleratio=1.0
        ),
        paper_bgcolor="#0b0f19",
        plot_bgcolor="#0f172a",
        margin=dict(l=40, r=40, t=50, b=40),
        legend=dict(
            bgcolor="rgba(15, 23, 42, 0.8)",
            bordercolor="#334155",
            font=dict(color="#cbd5e1", size=11),
            orientation="h",
            yanchor="bottom",
            y=1.02,
            xanchor="right",
            x=1.0
        ),
        height=620
    )
    return fig


def draw_environment_elements(fig: go.Figure, simulator_or_env) -> go.Figure:
    """Draws static obstacles, boundaries, and global route on a Plotly figure."""
    env = getattr(simulator_or_env, "env", simulator_or_env)

    # Boundaries
    fig.add_shape(
        type="rect",
        x0=0.0, y0=0.0, x1=env.width, y1=env.height,
        line=dict(color="#475569", width=2, dash="dash"),
        fillcolor="rgba(0,0,0,0)"
    )

    # Static Obstacles
    for obs in env.static_obstacles:
        if obs.type == "circle":
            cx = obs.params["x"]
            cy = obs.params["y"]
            r = obs.params["radius"]
            fig.add_shape(
                type="circle",
                x0=cx - r, y0=cy - r, x1=cx + r, y1=cy + r,
                line=dict(color="#ef4444", width=1.5),
                fillcolor="rgba(239, 68, 68, 0.25)"
            )
        elif obs.type == "rect":
            rx = obs.params["x"]
            ry = obs.params["y"]
            rw = obs.params["width"]
            rh = obs.params["height"]
            fig.add_shape(
                type="rect",
                x0=rx, y0=ry, x1=rx + rw, y1=ry + rh,
                line=dict(color="#ef4444", width=1.5),
                fillcolor="rgba(239, 68, 68, 0.25)"
            )

    return fig
