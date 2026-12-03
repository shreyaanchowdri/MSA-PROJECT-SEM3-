"""
Direct Launcher for Autonomous Rover Navigation Interactive Simulator.
Execute:
    python autonomous_rover_research/run_simulation.py
"""

import sys
import os

# Enable Windows Per-Monitor High-DPI Awareness v2 BEFORE Pygame initialization
if sys.platform == "win32":
    try:
        import ctypes
        try:
            ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
        except Exception:
            try:
                ctypes.windll.shcore.SetProcessDpiAwareness(2)
            except Exception:
                ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from autonomous_rover_research.gui.interactive_app import start_interactive_app

if __name__ == "__main__":
    start_interactive_app()
