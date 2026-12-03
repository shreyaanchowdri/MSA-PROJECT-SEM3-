"""
Comprehensive headless verification for the upgraded Interactive Studio UI:
1. Resizing and fullscreen event handling (min 1100x700).
2. Tab switching between 'build' and 'scenarios'.
3. Freezing Cyan path on static obstacle placement (direct drop on Cyan route).
4. Safe spawn protection (blocks overlap with rover, S, G; allows placement anywhere else on path).
5. Scenario card execution with zero collisions.
6. Telemetry sparkline and KPI card updates.
"""

import os
import sys
import math
import pytest
import pygame

# Set dummy video driver for headless environment
os.environ["SDL_VIDEODRIVER"] = "dummy"

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from autonomous_rover_research.gui.interactive_app import InteractiveSimulatorApp
from autonomous_rover_research.simulation.obstacles import DynamicObstacle


def test_window_resizing_and_layout():
    app = InteractiveSimulatorApp(1380, 840)
    assert app.win_width == 1380
    assert app.win_height == 840
    assert app.sidebar_w == 430

    # Resize to larger resolution
    app._on_resize(1600, 900)
    assert app.win_width == 1600
    assert app.win_height == 900
    assert app.sidebar_x == 1600 - 430 - 20
    assert app.viewport_rect.width == app.sidebar_x - 30
    assert app.canvas_1x1_rect.width > 0
    app._render()

    # Resize below minimum (should enforce min 1100x700)
    app._on_resize(800, 500)
    assert app.win_width == 1100
    assert app.win_height == 700
    app._render()
    pygame.quit()


def test_tab_switching_and_scenarios():
    app = InteractiveSimulatorApp(1380, 840)
    assert app.active_tab == 'build'
    assert app.tab_build_btn.active is True
    assert app.tab_scenarios_btn.active is False

    # Switch to scenarios tab
    app._set_active_tab('scenarios')
    assert app.active_tab == 'scenarios'
    assert app.tab_build_btn.active is False
    assert app.tab_scenarios_btn.active is True

    # Render scenarios tab
    app._render()

    # Load each scenario preset and verify
    for scen_id, title, sub in app.AVAILABLE_SCENARIOS:
        app._load_preset(scen_id)
        assert app.global_path is not None
        assert app.simulator.global_path is not None
        app._render()

    pygame.quit()


def test_freeze_initial_cyan_path_on_static_obstacle():
    app = InteractiveSimulatorApp(1380, 840)
    init_path_wps = list(app.global_path.waypoints)
    init_path_len = app.global_path.total_length

    # Pick a point right in the middle of the Cyan path (e.g. (25, 25))
    mid_x, mid_y = 25.0, 25.0
    app._set_tool('ADD_BOX')

    # Simulate mouse click at (mid_x, mid_y)
    sx, sy = app.transform_1x1.world_to_screen(mid_x, mid_y)
    event_click = pygame.event.Event(pygame.MOUSEBUTTONDOWN, {'button': 1, 'pos': (sx, sy)})
    app._handle_1x1_canvas_mouse(event_click)

    # Verify a static box was added
    assert len(app.env.static_obstacles) == 1
    box = app.env.static_obstacles[0]
    assert box.type == 'rect'

    # CRITICAL: Verify the Cyan path was NOT modified or shifted
    assert len(app.global_path.waypoints) == len(init_path_wps)
    assert app.global_path.total_length == pytest.approx(init_path_len, abs=1e-4)
    for wp_orig, wp_curr in zip(init_path_wps, app.global_path.waypoints):
        assert wp_orig[0] == pytest.approx(wp_curr[0], abs=1e-4)
        assert wp_orig[1] == pytest.approx(wp_curr[1], abs=1e-4)

    # Now add a circular pillar at (30, 30)
    app._set_tool('ADD_CIRCLE')
    sx2, sy2 = app.transform_1x1.world_to_screen(30.0, 30.0)
    event_click2 = pygame.event.Event(pygame.MOUSEBUTTONDOWN, {'button': 1, 'pos': (sx2, sy2)})
    app._handle_1x1_canvas_mouse(event_click2)

    assert len(app.env.static_obstacles) == 2
    # Path still frozen
    assert app.global_path.total_length == pytest.approx(init_path_len, abs=1e-4)

    app._render()
    pygame.quit()


def test_safe_spawn_protection():
    app = InteractiveSimulatorApp(1380, 840)

    # Direct overlap with rover body
    rx, ry = app.rover.state.x, app.rover.state.y
    assert app._is_safe_spawn_location(rx, ry, obs_radius=1.0) is False

    # Direct overlap with Source S
    sx, sy = app.source_pos[0], app.source_pos[1]
    assert app._is_safe_spawn_location(sx, sy, obs_radius=1.0) is False

    # Direct overlap with Destination G
    gx, gy = app.dest_pos[0], app.dest_pos[1]
    assert app._is_safe_spawn_location(gx, gy, obs_radius=1.0) is False

    # Midpoint of path away from rover, S, and G is SAFE and ALLOWED
    assert app._is_safe_spawn_location(25.0, 25.0, obs_radius=1.0) is True

    pygame.quit()


def test_sparkline_and_kpi_updates():
    app = InteractiveSimulatorApp(1380, 840)
    assert len(app.sparkline_clearance) == 0
    assert len(app.sparkline_speed) == 0

    # Step simulation 10 times
    for _ in range(10):
        app._step_once()

    assert len(app.sparkline_clearance) == 10
    assert len(app.sparkline_speed) == 10
    assert all(c >= 0.0 for c in app.sparkline_clearance)

    # Render frame with sparklines and KPI cards
    app._render()

    # Reset
    app._reset_simulation()
    assert len(app.sparkline_clearance) == 0
    assert len(app.sparkline_speed) == 0

    pygame.quit()


def test_narrow_hallway_scenario_evasion():
    """Verify that Narrow Hallway scenario executes reverse evasion without collision."""
    app = InteractiveSimulatorApp(1380, 840)
    app._load_preset("narrow_passage")
    assert len(app.env.static_obstacles) > 0

    # Step simulation for up to 60 steps
    collided = False
    for step_i in range(60):
        app._step_once()
        if app.simulator.collision_occurred:
            collided = True
            break
        app._render()

    assert not collided, "Rover collided during narrow passage execution"
    pygame.quit()
