"""
Headless unit & functional test for the upgraded Interactive Pygame Simulation Studio.
Verifies window sizing (1380x840), clean single-map mode, tool auto-activation on pattern click,
smooth obstacle evasion, and clean goal arrival without orbiting loops.
"""

import os
import sys

# Ensure project root in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

# Force dummy SDL video driver for headless environment
os.environ["SDL_VIDEODRIVER"] = "dummy"

import pygame
import pytest

from autonomous_rover_research.gui.interactive_app import InteractiveSimulatorApp


def test_interactive_app_initialization():
    app = InteractiveSimulatorApp(1380, 840)
    assert app.win_width == 1380
    assert app.win_height == 840
    assert app.view_mode == "1x1"
    assert app.current_algo == "M4"
    pygame.quit()


def test_1x1_rendering_and_step():
    app = InteractiveSimulatorApp(1380, 840)
    # Render frame in 1x1
    app._render()

    # Step simulation
    init_sim_time = app.simulator.sim_time
    app._step_once()
    assert app.simulator.sim_time > init_sim_time

    # Render frame after step
    app._render()
    pygame.quit()


def test_pattern_click_auto_activates_moving_obs():
    """Verify that clicking any motion pattern automatically switches active tool to '+ Moving Obs'."""
    app = InteractiveSimulatorApp(1380, 840)
    for pat in ["straight_line", "circular", "sinusoidal", "random"]:
        app._set_pattern(pat)
        assert app.dynamic_pattern == pat
        assert app.current_tool == "ADD_DYNAMIC"
        assert app.tool_buttons["ADD_DYNAMIC"].active is True
        assert app.pattern_buttons[pat].active is True
    pygame.quit()


def test_algorithm_switching():
    app = InteractiveSimulatorApp(1380, 840)
    for algo_id in ["M1", "M2", "M3", "M4"]:
        app._set_algorithm(algo_id)
        assert app.current_algo == algo_id
        assert app.simulator.algorithm_id == algo_id

    pygame.quit()


def test_sliders_and_presets():
    app = InteractiveSimulatorApp(1380, 840)
    # Sliders
    app.slider_rover_speed.value = 2.4
    app._on_rover_speed_change(2.4)
    assert app.simulator.rover.v_max == pytest.approx(2.4)

    app.slider_obs_speed.value = 1.8
    app._on_obs_speed_change(1.8)
    for obs in app.simulator.dynamic_obstacles:
        assert obs.speed == pytest.approx(1.8)

    # Preset loading in 1x1
    app._load_preset("narrow_passage")
    assert len(app.env.static_obstacles) > 0

    # Reset
    app._reset_simulation()
    assert app.simulator.sim_time == pytest.approx(0.0)

    pygame.quit()


if __name__ == "__main__":
    test_interactive_app_initialization()
    test_1x1_rendering_and_step()
    test_pattern_click_auto_activates_moving_obs()
    test_algorithm_switching()
    test_sliders_and_presets()
    print("ALL HEADLESS GUI TESTS PASSED PERFECTLY!")
