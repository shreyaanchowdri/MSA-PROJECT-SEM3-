"""
Dashboard Page 2: Interactive Environment Designer.
Allows complete user control of source, destination, route modes (Automatic, Manual, Drawn),
static obstacles, moving obstacles, and dimensions.
"""

from typing import List, Tuple, Dict, Any
import streamlit as st
import numpy as np
import plotly.graph_objects as go

from ..simulation.environment import Environment
from ..simulation.obstacles import DynamicObstacle
from ..planning.global_planner import GlobalPath, AStarPlanner, ManualWaypointPlanner, DrawnPathPlanner
from .ui_helpers import create_base_environment_figure, draw_environment_elements


def render_environment_designer():
    st.title("Environment & Mission Designer")
    st.caption("Interactively configure workspace dimensions, source, destination, initial path mode, and obstacles.")

    # Initialize session state objects if missing
    if "env_width" not in st.session_state:
        st.session_state.env_width = 50.0
    if "env_height" not in st.session_state:
        st.session_state.env_height = 50.0
    if "source_pos" not in st.session_state:
        st.session_state.source_pos = (5.0, 5.0)
    if "dest_pos" not in st.session_state:
        st.session_state.dest_pos = (45.0, 45.0)
    if "static_obstacles" not in st.session_state:
        st.session_state.static_obstacles = [
            {"type": "rect", "x": 20.0, "y": 18.0, "width": 8.0, "height": 8.0},
            {"type": "circle", "x": 35.0, "y": 30.0, "radius": 3.5}
        ]
    if "dynamic_obstacles" not in st.session_state:
        st.session_state.dynamic_obstacles = [
            {"id": 1, "x": 15.0, "y": 35.0, "radius": 0.7, "pattern": "straight_line", "speed": 0.8, "direction": -0.785}
        ]
    if "path_mode" not in st.session_state:
        st.session_state.path_mode = "Automatic (A*)"
    if "manual_waypoints" not in st.session_state:
        st.session_state.manual_waypoints = [(5.0, 5.0), (20.0, 10.0), (35.0, 30.0), (45.0, 45.0)]
    if "drawn_stroke" not in st.session_state:
        st.session_state.drawn_stroke = [(5.0, 5.0), (12.0, 8.0), (24.0, 14.0), (36.0, 28.0), (45.0, 45.0)]

    # Layout: Controls on left / tabs, Map canvas on right
    col_controls, col_map = st.columns([1, 1.2])

    with col_controls:
        tabs = st.tabs(["1. Workspace", "2. Source & Goal", "3. Initial Path", "4. Obstacles"])

        # ---------------------------------------------------------
        # Tab 1: Workspace Dimensions
        # ---------------------------------------------------------
        with tabs[0]:
            st.subheader("Environment Bounds")
            new_w = st.number_input("Map Width (meters)", min_value=20.0, max_value=150.0, value=float(st.session_state.env_width), step=5.0)
            new_h = st.number_input("Map Height (meters)", min_value=20.0, max_value=150.0, value=float(st.session_state.env_height), step=5.0)
            if new_w != st.session_state.env_width or new_h != st.session_state.env_height:
                st.session_state.env_width = new_w
                st.session_state.env_height = new_h
                st.rerun()

            st.info(f"Workspace Area: {st.session_state.env_width:.1f} m x {st.session_state.env_height:.1f} m")

        # ---------------------------------------------------------
        # Tab 2: Source & Destination Selection (Mandatory 6.2 & 6.3)
        # ---------------------------------------------------------
        with tabs[1]:
            st.subheader("Source & Destination Coordinates")

            c_src, c_dst = st.columns(2)
            with c_src:
                st.markdown("**Source Position (S)**")
                sx = st.number_input("Source X (m)", min_value=0.5, max_value=st.session_state.env_width - 0.5, value=float(st.session_state.source_pos[0]), step=1.0)
                sy = st.number_input("Source Y (m)", min_value=0.5, max_value=st.session_state.env_height - 0.5, value=float(st.session_state.source_pos[1]), step=1.0)
                if (sx, sy) != st.session_state.source_pos:
                    st.session_state.source_pos = (sx, sy)

            with c_dst:
                st.markdown("**Destination Position (G)**")
                gx = st.number_input("Destination X (m)", min_value=0.5, max_value=st.session_state.env_width - 0.5, value=float(st.session_state.dest_pos[0]), step=1.0)
                gy = st.number_input("Destination Y (m)", min_value=0.5, max_value=st.session_state.env_height - 0.5, value=float(st.session_state.dest_pos[1]), step=1.0)
                if (gx, gy) != st.session_state.dest_pos:
                    st.session_state.dest_pos = (gx, gy)

            if st.button("Reset Source & Goal to Defaults"):
                st.session_state.source_pos = (5.0, 5.0)
                st.session_state.dest_pos = (st.session_state.env_width - 5.0, st.session_state.env_height - 5.0)
                st.rerun()

        # ---------------------------------------------------------
        # Tab 3: Initial Path Mode (Mandatory 6.4: Mode A, B, C)
        # ---------------------------------------------------------
        with tabs[2]:
            st.subheader("Initial Path Generation Mode")
            mode = st.radio(
                "Select Operating Mode:",
                ["Automatic (A*)", "Manual Waypoints", "Drawn Custom Path"],
                index=["Automatic (A*)", "Manual Waypoints", "Drawn Custom Path"].index(st.session_state.path_mode)
            )
            st.session_state.path_mode = mode

            if mode == "Automatic (A*)":
                st.write("Generates global path using A* grid search with line-of-sight pruning.")
            elif mode == "Manual Waypoints":
                st.write("Edit sequence of intermediate waypoints:")
                wp_text = st.text_area(
                    "Waypoints (format: x,y per line)",
                    value="\n".join([f"{x},{y}" for x, y in st.session_state.manual_waypoints])
                )
                if st.button("Apply Waypoint Sequence"):
                    try:
                        lines = [l.strip() for l in wp_text.strip().split("\n") if l.strip()]
                        pts = []
                        for line in lines:
                            parts = line.split(",")
                            pts.append((float(parts[0]), float(parts[1])))
                        st.session_state.manual_waypoints = pts
                        st.success(f"Loaded {len(pts)} manual waypoints.")
                    except Exception as e:
                        st.error(f"Error parsing waypoints: {e}")

            elif mode == "Drawn Custom Path":
                st.write("Enter/Paste ordered stroke samples:")
                drawn_text = st.text_area(
                    "Stroke samples (x,y per line)",
                    value="\n".join([f"{x},{y}" for x, y in st.session_state.drawn_stroke])
                )
                if st.button("Apply Drawn Path"):
                    try:
                        lines = [l.strip() for l in drawn_text.strip().split("\n") if l.strip()]
                        pts = [(float(l.split(",")[0]), float(l.split(",")[1])) for l in lines]
                        st.session_state.drawn_stroke = pts
                        st.success(f"Processed {len(pts)} stroke points.")
                    except Exception as e:
                        st.error(f"Error: {e}")

        # ---------------------------------------------------------
        # Tab 4: Static & Dynamic Obstacle Controls
        # ---------------------------------------------------------
        with tabs[3]:
            st.subheader("Obstacle Management")
            obs_kind = st.selectbox("Add Obstacle Type:", ["Static Rectangle", "Static Circle", "Dynamic Obstacle"])

            if obs_kind == "Static Rectangle":
                rx = st.number_input("X (m)", value=25.0)
                ry = st.number_input("Y (m)", value=20.0)
                rw = st.number_input("Width (m)", value=6.0)
                rh = st.number_input("Height (m)", value=6.0)
                if st.button("Add Rectangle"):
                    st.session_state.static_obstacles.append({"type": "rect", "x": rx, "y": ry, "width": rw, "height": rh})
                    st.rerun()

            elif obs_kind == "Static Circle":
                cx = st.number_input("Center X (m)", value=30.0)
                cy = st.number_input("Center Y (m)", value=25.0)
                cr = st.number_input("Radius (m)", value=3.0)
                if st.button("Add Circle"):
                    st.session_state.static_obstacles.append({"type": "circle", "x": cx, "y": cy, "radius": cr})
                    st.rerun()

            elif obs_kind == "Dynamic Obstacle":
                ox = st.number_input("Start X (m)", value=15.0)
                oy = st.number_input("Start Y (m)", value=35.0)
                orad = st.number_input("Radius (m)", value=0.7)
                ospeed = st.number_input("Speed (m/s)", value=0.8)
                opattern = st.selectbox("Movement Pattern", ["straight_line", "horizontal", "vertical", "circular", "sinusoidal", "random"])
                if st.button("Add Dynamic Obstacle"):
                    new_id = len(st.session_state.dynamic_obstacles) + 1
                    st.session_state.dynamic_obstacles.append({
                        "id": new_id, "x": ox, "y": oy, "radius": orad, "pattern": opattern, "speed": ospeed, "direction": -np.pi / 4.0
                    })
                    st.rerun()

            if st.button("Clear All Obstacles"):
                st.session_state.static_obstacles = []
                st.session_state.dynamic_obstacles = []
                st.rerun()

    # ---------------------------------------------------------
    # Map Visualization and Validation
    # ---------------------------------------------------------
    with col_map:
        st.subheader("Interactive Environment Map")

        # Build environment
        env = Environment(width=st.session_state.env_width, height=st.session_state.env_height)
        for so in st.session_state.static_obstacles:
            if so["type"] == "circle":
                env.add_static_circle(so["x"], so["y"], so["radius"])
            elif so["type"] == "rect":
                env.add_static_rectangle(so["x"], so["y"], so["width"], so["height"])

        # Validate source and goal
        src_valid, src_msg = env.validate_point(st.session_state.source_pos[0], st.session_state.source_pos[1], radius=0.45, name="Source")
        dst_valid, dst_msg = env.validate_point(st.session_state.dest_pos[0], st.session_state.dest_pos[1], radius=0.45, name="Destination")

        if not src_valid:
            st.error(f"Source Error: {src_msg}")
        if not dst_valid:
            st.error(f"Destination Error: {dst_msg}")

        # Compute path based on selected mode
        active_path: Optional[GlobalPath] = None
        path_error: Optional[str] = None

        if src_valid and dst_valid:
            if st.session_state.path_mode == "Automatic (A*)":
                a_planner = AStarPlanner(env, rover_radius=0.45)
                active_path = a_planner.plan(st.session_state.source_pos, st.session_state.dest_pos)
                if active_path is None:
                    path_error = "A* Planner: Destination is completely blocked or unreachable."
            elif st.session_state.path_mode == "Manual Waypoints":
                m_planner = ManualWaypointPlanner(env, rover_radius=0.45)
                active_path, p_msg = m_planner.build_path(st.session_state.manual_waypoints)
                if active_path is None:
                    path_error = p_msg
            elif st.session_state.path_mode == "Drawn Custom Path":
                d_planner = DrawnPathPlanner(env, rover_radius=0.45)
                active_path, d_msg = d_planner.convert_drawn_stroke(st.session_state.drawn_stroke)
                if active_path is None:
                    path_error = d_msg

        if path_error:
            st.warning(f"Path Validation Warning: {path_error}")

        # Plotly rendering
        fig = create_base_environment_figure(width=env.width, height=env.height, title=f"Map ({st.session_state.path_mode})")
        draw_environment_elements(fig, env)

        # Plot Source and Goal
        fig.add_trace(go.Scatter(
            x=[st.session_state.source_pos[0]],
            y=[st.session_state.source_pos[1]],
            mode="markers+text",
            name="Source S",
            marker=dict(symbol="circle", size=14, color="#10b981", line=dict(color="#ffffff", width=2)),
            text=["S"],
            textposition="top center"
        ))

        fig.add_trace(go.Scatter(
            x=[st.session_state.dest_pos[0]],
            y=[st.session_state.dest_pos[1]],
            mode="markers+text",
            name="Destination G",
            marker=dict(symbol="star", size=16, color="#f59e0b", line=dict(color="#ffffff", width=2)),
            text=["G"],
            textposition="top center"
        ))

        # Plot Path
        if active_path is not None:
            px = [p[0] for p in active_path.waypoints]
            py = [p[1] for p in active_path.waypoints]
            fig.add_trace(go.Scatter(
                x=px, y=py,
                mode="lines+markers",
                name="Planned Route",
                line=dict(color="#38bdf8", width=3),
                marker=dict(size=6, color="#0284c7")
            ))
            st.session_state.active_global_path = active_path
            st.caption(f"Path Length: {active_path.total_length:.2f} m | Waypoints: {len(active_path.waypoints)}")

        # Plot Dynamic Obstacles initial positions
        for do in st.session_state.dynamic_obstacles:
            fig.add_shape(
                type="circle",
                x0=do["x"] - do["radius"], y0=do["y"] - do["radius"],
                x1=do["x"] + do["radius"], y1=do["y"] + do["radius"],
                line=dict(color="#f97316", width=2),
                fillcolor="rgba(249, 115, 22, 0.4)"
            )
            fig.add_trace(go.Scatter(
                x=[do["x"]], y=[do["y"]],
                mode="markers+text",
                name=f"Dynamic Obs {do['id']}",
                marker=dict(symbol="diamond", size=10, color="#f97316"),
                text=[f"Obs {do['id']}"],
                textposition="bottom right"
            ))

        st.plotly_chart(fig, use_container_width=True)
