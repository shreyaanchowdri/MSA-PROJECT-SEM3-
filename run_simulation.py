"""
Direct Root Launcher for Autonomous Rover Navigation Interactive Simulator.
Execute:
    python run_simulation.py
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

sys.path.insert(0, os.path.abspath(os.path.dirname(__file__)))

from autonomous_rover_research.gui.interactive_app import start_interactive_app
import traceback

if __name__ == "__main__":
    try:
        start_interactive_app()
    except Exception as e:
        os.makedirs("logs", exist_ok=True)
        with open(os.path.join("logs", "runtime_errors.log"), "a", encoding="utf-8") as f:
            f.write(f"\n--- FATAL CRASH: {type(e).__name__}: {e} ---\n")
            traceback.print_exc(file=f)
        traceback.print_exc()
        print("\n[CRITICAL ERROR] The application encountered an unhandled exception.")
        print("Diagnostic logs written to: logs/runtime_errors.log")
