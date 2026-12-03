# Autonomous Rover Navigation — PUA-GPR Framework

**Predictive Uncertainty-Aware Guided Path Recovery (PUA-GPR)** for autonomous mobile robot navigation in cluttered static and dynamic environments.

This project implements a full simulation, prediction, recovery, benchmarking, and interactive **Pygame Navigation Studio** comparing **4 navigation methods (`M1`–`M4`)**, proving how **M4 (PUA-GPR)** solves the key failure modes of classical A\* + DWA navigation.

---

## Key Problems Solved by PUA-GPR (`M4`)

1. **Eliminates 180° Backward U-Turns:**
   Enforces strictly monotonic forward recovery (`s_k >= s_rover + 5.0 m`) so the rover never turns backward to touch an already-passed waypoint. After avoiding an obstacle, it always rejoins the initial Cyan path first (going directly to Goal `G` only when within `1.0 m`).
2. **Prevents "Sitting-Duck" Deadlocks & Rear/Flank Strikes:**
   Detects approaching flank/rear threats, unfreezes zero-speed stalls (`>= 0.8 s`), and uses wall-only reverse-pivot escape (`corner_escape_timer`) when pinned at static box corners.
3. **Handles Unpredictable Dynamic Obstacle Motion:**
   Propagates 4×4 Kalman covariance ellipses (`Σ(τ) = F(τ) P F(τ)ᵀ + Q(τ)`) with continuous white-noise acceleration and online prediction reliability scaling `Λ(t) = exp(-mean_err / σ_ref)`.
4. **Avoids Blind Bottlenecks & Narrow-Corridor Traps:**
   Rejects rejoin targets `p*` with `< 2.2 m` static edge clearance or `< 5.0 m` clear forward runway ahead, routes around static box clusters via throttled A\* detours, and handles narrow corridors with outer detours or bounded `REVERSE` / `SIDESTEP` / `HOLD` yielding.

---

## Navigation Methods Compared (`M1`–`M4`)

| ID | Method | Obstacle Avoidance | Path Recovery / Rejoining | Static Detours & Corridor Logic |
| :--- | :--- | :--- | :--- | :--- |
| **M1** | **Baseline (`A* + DWA`)** | Reactive DWA (`< 4.5 m`) | None (emergency-stops if blocked) | None |
| **M2** | **`A* + DWA + Nearest-Waypoint`** | Reactive DWA (`< 4.5 m`) | Steers to nearest waypoint (`< 0.4 m`) | None |
| **M3** | **`Prediction + Fixed-Lookahead`** | Reactive DWA (`< 4.5 m`) | Fixed `4.0 m` lookahead (`departure_s + 4.0`) | None |
| **M4** | **Proposed (`PUA-GPR`)** | Predictive Kalman uncertainty + Safety Barriers | Multi-candidate guided recovery (`p*`) + `RECOVERY_VERIFICATION` | A\* static detours + corridor yielding + deadlock unfreeze |

---

## Quick Start & How to Launch

### 1. Install Dependencies
```bash
pip install -r autonomous_rover_research/requirements.txt
pip install pygame
```

### 2. Launch the Interactive Pygame Studio (Recommended)
From the repository root:
```bash
python run_simulation.py
```
*(Or on Windows: double-click `run_simulation.bat` | on Linux/macOS: `./run_simulation.sh`)*

Inside **Pygame Studio**:
- **Build Map & Tools:** Place static boxes (`+ Wall`), circular pillars (`+ Pillar`), moving obstacles (`+ Moving Obs` with `Straight`, `Circle`, `Zig-Zag`, or `Unpredictable` motion), move `Start / Goal`, draw custom paths, or generate `Auto A* Shortest Path`.
- **Simulation Plan:** Switch between `Proposed (M4: PUA-GPR)` and `Baseline (M1: DWA)`, pick a preset scenario (`A`–`D`), or click **`Run Workflow: Baseline vs Proposed`** to run a live head-to-head comparison on your exact current canvas map.
- **Performance Analysis Dashboard:** Displays a live progress bar during evaluation, followed by a visual dashboard with a **Trajectory Comparison Mini-Map**, **Quantitative Metric Bars**, **Clearance Over Time (`m`)**, and **Speed Profile `v(t)` (`m/s`)**.
- **Shortcuts:** `Space` = Start/Pause, `S` = Step, `R` = Reset, `H` = Toggle 2D Risk Field, `F11` = Fullscreen, `Esc` = Close modal / cancel.

### 3. Launch the Streamlit Research Dashboard (Optional)
```bash
streamlit run autonomous_rover_research/app.py
```
*(Or use `autonomous_rover_research/run_dashboard.bat` / `run_dashboard.sh`)*

### 4. Run Automated Tests & Benchmarks
```bash
# Full unit, integration, and regression test suite (66 tests)
python -m pytest autonomous_rover_research/tests -q

# High-speed swarm stress benchmark (Vmax=3.0 m/s, Obs=1.5 m/s)
python scratch/test_swarm_highspeed.py

# Video scenario & 4-pillar verification
python scratch/verify_video_and_4pillars.py
```

---

## Project & File Structure

```text
MSA_Autonomous_Rover_Project/
├── README.md                          # Project overview & usage guide
├── run_simulation.py                  # Root launcher for Pygame Navigation Studio
├── run_simulation.bat / .sh           # OS convenience launchers
├── generate_report.py                 # Academic report generator
├── pua_gpr_architecture_diagram.png   # System architecture diagram
│
└── autonomous_rover_research/
    ├── app.py                         # Streamlit multi-page research dashboard
    ├── requirements.txt               # Python dependencies
    ├── config/
    │   ├── default_config.yaml        # Rover, planner, and safety parameters
    │   └── experiment_config.yaml     # Benchmark experiment settings
    │
    ├── gui/
    │   └── interactive_app.py         # Pygame Studio UI, map editor, live comparison dashboard
    │
    ├── simulation/
    │   ├── simulator.py               # Main navigation loop (M1–M4), safety barriers, detours, corridors
    │   ├── rover.py                   # Bidirectional unicycle kinematics (RK2 midpoint integration)
    │   ├── environment.py             # 2D occupancy grid, static rectangles/circles, clearance queries
    │   ├── obstacles.py               # Dynamic obstacles (linear, circular, zig-zag, random/unpredictable)
    │   └── state_machine.py           # 6-state closed-loop navigation FSM
    │
    ├── prediction/
    │   ├── obstacle_tracker.py        # Kalman filter obstacle state tracking
    │   ├── uncertainty_estimator.py   # Covariance propagation Sigma(tau) & 95.4% uncertainty ellipses
    │   ├── reliability_monitor.py     # Online residual tracking & reliability Lambda(t)
    │   └── motion_predictor.py        # Trajectory rollout prediction
    │
    ├── planning/
    │   ├── global_planner.py          # A* planner with multi-margin fallback & Chebyshev corner pruning
    │   ├── local_planner.py           # Forward-cone DWA local velocity planner
    │   ├── path_tracker.py            # Pure-pursuit / path-following controller
    │   └── collision_checker.py       # Closest-approach (TCA / DCA) & clearance checking
    │
    ├── recovery/
    │   ├── deviation_detector.py      # Cross-track deviation & departure episode tracking
    │   ├── candidate_generator.py     # Forward-only rejoin candidate sampling (s_k >= s_rover + 5.0m)
    │   ├── feasibility_checker.py     # >=2.2m static edge, >=5.0m runway, & uncertainty-aware filtering
    │   ├── recovery_selector.py       # Multi-objective candidate scoring
    │   ├── stability_manager.py       # Hysteresis target locking to prevent p* chattering
    │   └── recovery_executor.py       # Guided rejoin control & RECOVERY_VERIFICATION checks
    │
    ├── experiments/
    │   ├── scenarios.py               # Benchmark scenarios (single_crossing, narrow_passage, etc.)
    │   ├── experiment_runner.py       # Batch headless experiment runner
    │   ├── metrics.py                 # PerformanceMetrics dataclass & aggregation
    │   ├── statistical_analysis.py    # Statistical comparison utilities
    │   └── generate_experiments_and_figures.py
    │
    ├── dashboard/                     # Streamlit dashboard pages (overview, live sim, diagnostics, etc.)
    ├── documentation/                 # Detailed markdown docs (math model, architecture, literature review)
    └── tests/                         # 66 pytest unit, integration, & regression tests
```

---

## Navigation FSM Flow (`M4`)

```text
PATH_FOLLOWING ──▶ TEMPORARY_AVOIDANCE ──▶ RECOVERY_EXECUTION ──▶ RECOVERY_VERIFICATION ──▶ GLOBAL_PATH_CONTINUATION ──▶ GOAL_REACHED
```

- **`RECOVERY_VERIFICATION`** passes when `cross_track_err <= 1.0 m` (or `dist_to_cand <= 1.0 m`) **and** `heading_diff <= 0.8 rad` (checked in `recovery/recovery_executor.py`), resetting deviation state and resuming smooth Cyan path tracking to Goal `G`.
