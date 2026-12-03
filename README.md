# Progress- and Uncertainty-Aware Global Path Recovery for Autonomous Mobile Robots in Dynamic Environments

[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Tests: 32 Passed](https://img.shields.io/badge/Tests-32%20Passed-brightgreen.svg)]()
[![Platform: Cross-Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20macOS-lightgrey.svg)]()

---

## 1. Executive Summary and Central Research Problem

In hierarchical autonomous mobile robot (AMR) navigation architectures, motion planning is decoupled into deliberative global path planning (e.g., $A^*$, Dijkstra, $RRT^*$) and high-frequency local collision avoidance (e.g., Dynamic Window Approach, Timed Elastic Bands). When an unexpected dynamic obstacle (pedestrian, automated forklift, co-robot) blocks the planned route, the robot temporarily departs from its precomputed global path.

Once the dynamic obstacle has cleared, the robot faces the **global path recovery problem**:
> *"How can an autonomous mobile robot select a safe, feasible, progress-preserving, and stable global path rejoining point under dynamic obstacle prediction uncertainty?"*

Standard industrial navigation stacks default to:
1. **Nearest-waypoint pursuit:** Steering toward the Euclidean-closest waypoint on the original route, frequently causing retrograde driving (moving backward along the path) or sharp 180° turns.
2. **Full global replanning:** Recomputing $A^*$ from scratch, causing heavy CPU spikes and erratic path jumping ("path thrashing").

This project develops, implements, benchmarks, and documents the **Progress- and Uncertainty-Aware Global Path Recovery (PUA-GPR)** framework.

---

## 2. Key Contributions

* **Progress-Aware Multi-Candidate Lookahead Generator:** Discretizes remaining route into forward candidates $\{p_k\}$, enforcing hard positive progress $s(p_k) > s_{dep}$ and penalizing lost forward progress $P(p_k) = 1.0 - \frac{s_k - s_{dep}}{L - s_{dep}}$.
* **Time-Growing Covariance Propagation & Reliability Monitoring:** Propagates 4-state Kalman error covariance $\Sigma(\tau) = F(\tau) P F(\tau)^T + Q(\tau)$ over lookahead horizon $\tau$, and monitors empirical observation residuals to dynamically scale safety boundaries via the reliability coefficient $\Lambda(t) = \exp(-\bar{e} / \sigma_{ref}) \in (0, 1]$.
* **Normalized Multi-Objective Objective Function:**
  $$J(p_k) = w_d D(p_k) + w_r R(p_k) + w_u U(p_k) + w_p P(p_k) + w_s S(p_k)$$
  Balancing travel cost $D(p)$, predicted collision risk $R(p)$, predictive uncertainty $U(p)$, lost progress $P(p)$, and switching penalty $S(p)$.
* **Stability Hysteresis & Commitment Dwell Time:** Eliminates high-frequency recovery target chattering via hysteresis threshold $\Delta J_{hysteresis} = 0.08$ and commitment dwell time $\tau_{commit} = 1.2\ \mathrm{s}$.
* **17-State Finite State Machine:** Manages deviation tracking, candidate feasibility checks, target commitment, recovery verification, and safe handling of repeated dynamic interference.
* **Professional 10-Page Research Dashboard:** Built with Streamlit and Plotly, providing full interactive control over source, destination, initial path modes, vehicle kinematics, and live animated simulations.

---

## 3. Software Architecture and Directory Structure

```
autonomous_rover_research/
├── app.py                      # Main Streamlit Dashboard Entrypoint
├── requirements.txt            # Python dependencies
├── README.md                   # Complete system documentation & user manual
├── run_dashboard.bat           # One-click Windows dashboard launcher
├── run_dashboard.sh            # One-click Linux/macOS launcher
├── config/
│   ├── default_config.yaml     # Standard navigation and kinematics parameters
│   └── experiment_config.yaml  # Benchmark scenarios and algorithm definitions
├── simulation/
│   ├── environment.py          # 2D continuous space, boundaries, static obstacles
│   ├── rover.py                # Non-holonomic unicycle kinematics, RK2/RK4 integration
│   ├── obstacles.py            # Dynamic obstacles (LCV, sine, circle, waypoints, random)
│   ├── state_machine.py        # 17-state finite state machine with event logging
│   └── simulator.py            # High-level simulation engine orchestrator
├── planning/
│   ├── global_planner.py       # A* search, manual waypoints, drawn-path conversion
│   ├── path_tracker.py         # Arc-length parameterization and Pure Pursuit
│   ├── local_planner.py        # Dynamic Window Approach (DWA)
│   └── collision_checker.py    # Time-to-closest-approach (TCA/DCA) & clearance
├── prediction/
│   ├── obstacle_tracker.py     # Multi-target 4-state Linear Kalman Filter
│   ├── motion_predictor.py     # Trajectory rollout over lookahead horizon tau
│   ├── uncertainty_estimator.py# Covariance matrix growth and ellipse geometry
│   └── reliability_monitor.py  # Residual tracking and reliability coefficient Lambda(t)
├── recovery/
│   ├── deviation_detector.py   # Cross-track error monitoring and departure capture
│   ├── candidate_generator.py  # Forward arc-length waypoint sampler
│   ├── feasibility_checker.py  # Hard kinematic and dynamic safety filters
│   ├── recovery_selector.py    # Multi-objective normalized cost scoring
│   ├── stability_manager.py    # Hysteresis deadband and commitment dwell time
│   └── recovery_executor.py    # Guidance, rejoin verification, repeated interference
├── experiments/
│   ├── scenarios.py            # 18 standardized benchmark scenarios
│   ├── experiment_runner.py    # Headless multi-trial batch execution engine
│   ├── metrics.py              # 15 quantitative navigation performance metrics
│   └── statistical_analysis.py # Means, standard deviations, and 95% confidence intervals
├── dashboard/
│   ├── ui_helpers.py           # Dark laboratory CSS theme and Plotly renderers
│   ├── overview.py             # Page 1: Executive research overview & key stats
│   ├── environment_designer.py # Page 2: Interactive map, source/goal, path modes
│   ├── rover_control.py        # Page 3: Physical kinematic constraints & playback
│   ├── live_simulation.py      # Page 4: Animated simulation view & telemetry
│   ├── recovery_analysis.py    # Page 5: Candidate table and cost breakdown
│   ├── prediction_analysis.py  # Page 6: Covariance ellipsoids & reliability gauges
│   ├── experiment_lab.py       # Page 7: Automated batch test launcher
│   ├── performance.py          # Page 8: Comparative Plotly charts for 15 metrics
│   ├── research_report.py      # Page 9: Academic summary & report downloads
│   └── diagnostics.py          # Page 10: Event timeline & FSM transition logs
├── tests/
│   ├── test_rover.py           # Kinematics and acceleration bounds tests
│   ├── test_environment.py     # Boundaries and obstacle collision queries
│   ├── test_prediction.py      # Kalman filter tracking & covariance growth
│   ├── test_collision.py       # TCA/DCA and trajectory safety tests
│   ├── test_recovery.py        # Candidate generation, feasibility, hysteresis
│   ├── test_metrics.py         # Performance metric and statistics tests
│   └── test_integration.py     # End-to-end full simulation workflow tests
├── documentation/
│   ├── LITERATURE_REVIEW.md    # Systematic review with 13-column comparison table
│   ├── RESEARCH_GAP.md         # Formal gap formulation and technical contribution
│   ├── MATHEMATICAL_MODEL.md   # Mathematical derivations and formulas
│   ├── SYSTEM_ARCHITECTURE.md  # Architectural diagrams and data flows
│   ├── ALGORITHM_DESIGN.md     # 17-state FSM and algorithm pseudocode
│   ├── EXPERIMENTAL_METHODOLOGY.md # 18 scenario definitions and evaluation protocol
│   ├── RESULTS_AND_DISCUSSION.md   # Empirical findings from 216 benchmark trials
│   ├── LIMITATIONS.md          # Explicit disclosures and scope boundaries
│   └── REFERENCE_LIST.md       # Verified academic references with DOIs
└── results/
    ├── raw/                    # Individual JSON trial output files
    ├── processed/              # Aggregated JSON/CSV performance tables
    ├── figures/                # 12 high-resolution academic figures (300 DPI)
    └── reports/
        ├── RESEARCH_REPORT.docx # Full academic technical report in DOCX format
        └── RESEARCH_REPORT.pdf  # Full academic technical report in PDF format
```

---

## 4. Installation & Clean-Environment Verification

### Prerequisites
* Python 3.10 or higher (tested on Python 3.13)
* `pip` package manager

### Installation Steps
1. Navigate to the project directory:
   ```bash
   cd autonomous_rover_research
   ```
2. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```
3. Run the automated test suite to verify installation integrity:
   ```bash
   python -m pytest tests/ -v
   ```
   *Expected result: 27 passed in ~1.2 seconds.*

---

## 5. Native Robotics Simulation Studio (1380 x 840)

### One-Click Launch
* **Windows (Double-Click):** [run_simulation.bat](file:///c:/Users/nshre/OneDrive%20-%20Amrita%20vishwa%20vidyapeetham/MSA_Autonomous_Rover_Project/run_simulation.bat)
* **Terminal Command:**
  ```powershell
  python run_simulation.py
  ```
* **Linux / macOS:**
  ```bash
  chmod +x run_simulation.sh
  ./run_simulation.sh
  ```

A direct native 60 FPS studio window (`1380 x 840`) opens with dark-navy research styling, zero-overlap card architecture, and seamless switching between:
1. **1x1 Single Interactive Map:** Full editing studio with drag S/G, freehand custom route drawing, click-to-place/delete obstacles, obstacle pattern selection, uncertainty cones, and CAD-style metric ticks.
2. **2x2 Multi-Scenario Live Grid:** 4 benchmark scenarios running side-by-side in real-time lockstep, individual scenario cycling, tile selection telemetry inspect, and double-click to expand any tile into 1x1 mode.

---

## 6. Interactive Studio Controls & Architecture

### 6.1 View Mode Switcher
* **`[ 1x1 Single Interactive Map ]`:** Full-screen interactive map with CAD metric ticks, drag-and-drop S/G, stroke drawing, obstacle placement, and translucent uncertainty envelopes.
* **`[ 2x2 Multi-Scenario Live Grid ]`:** Runs 4 scenarios (`Crossing Traffic`, `Busy Crowd`, `Narrow Hallway`, `Double Trouble`) simultaneously in lockstep. Double-click any tile to expand it directly into 1x1 editing mode!

### 6.2 Card 1 — Playback & Speed Controls
* **Playback:** `START (Space)` / `PAUSE (Space)`, `STEP (S)`, `RESET (R)`, and `CLEAR MAP`.
* **Rover Speed (`v_max`) Slider:** Smooth adjustment from `0.5 m/s` to `3.0 m/s` (default `1.5 m/s`).
* **Obstacle Speed Slider:** Real-time speed scaling from `0.2 m/s` to `2.5 m/s` (default `1.0 m/s`).

### 6.3 Card 2 — Click-on-Map Tools & Presets
* **`Move Start / Goal`:** Drag `S` (Green) or `G` (Red) anywhere on the grid; path auto-recomputes.
* **`Draw Custom Path`:** Freehand-draw custom curves from `S` to `G`; the rover immediately tracks your drawn path.
* **`Auto A* Shortest Path`:** Recomputes optimal collision-free global route.
* **`+ Wall (Box)` / `+ Pillar (Circle)` / `+ Moving Obs`:** Click anywhere on the map to place obstacles.
* **`Delete Item (Click)`:** Click any static or moving obstacle to remove it.
* **Motion Pattern Pills:** `Straight Line` | `Circle Loop` | `Zig-Zag Wave` | `Unpredictable`.
* **Quick Scenario Presets (2x3):** `Open Field`, `Wall Block`, `Crossing Traffic`, `Busy Crowd`, `Narrow Hallway`, `Double Trouble`.

### 6.4 Card 3 — Navigation Algorithm (Plain-English Labels)
* **`Smart Recovery (Proposed M4)`:** Progress-, uncertainty-, and stability-aware target selection.
* **`Basic Avoidance (M1)`:** Reactive DWA obstacle avoidance without smart path recovery.
* **`Nearest Rejoin (M2)`:** Rejoins the closest point on the old path immediately.
* **`Fixed Lookahead (M3)`:** Rejoins a fixed lookahead distance ahead.

### 6.5 Card 4 — Live Status Banner, Metrics & Clear Color Key
* **High-Contrast Status Banner:**
  - `🟢 ON PLANNED PATH`
  - `⚠️ AVOIDING OBSTACLE (DEVIATED)`
  - `⚡ REJOINING PATH -> TARGET p*`
  - `🏁 DESTINATION REACHED SAFELY`
  - `🔴 SAFE STOP — COLLISION DETECTED`
* **Real-Time Telemetry:** Rover speed, mission time, cross-track deviation, clearance, target switch hysteresis count.
* **Non-Overlapping 2-Column Legend:**
  - *Left Column:* Planned Route (Cyan), Actual Trail (Yellow), Departure Point $p_{depart}$ (Orange).
  - *Right Column:* Moving Obs & Uncertainty Risk (Orange), Static Wall / Pillar (Red), Selected Target $p^*$ (Gold Star).
* **Moving Dynamic Obstacle:**
  1. Choose a movement pattern: **CROSSING**, **CIRCULAR**, **SINUSOIDAL**, or **RANDOM**.
  2. Click **"+ Moving Obstacle"**, then click on the canvas to spawn a moving obstacle at that exact position!
* **Delete Obstacle:** Click **"Delete Obstacle"**, then click any obstacle on the canvas to delete it.

### 6.5 Distinct Path Colors & Live Deviation Tracking
* **Initial Planned Path:** Rendered as a solid **Bright Cyan / Blue** line (`#00D2FF`) with waypoint nodes.
* **Actual Rover Driven Path:** Rendered as a continuous **Golden Yellow / Amber** trajectory trail (`#FFD700`).
* **When Rover Deviates:**
  * A prominent **Orange Alert Banner** lights up on the canvas: `DEVIATED FROM PATH (Cross-track: X.XX m)`.
  * The exact point where the rover departed is marked with an **Orange Pulsing Circle**.
  * Forward candidate rejoining waypoints are highlighted along the cyan initial path:
    - **Green Dots:** Kinematically feasible and collision-free recovery targets.
    - **Red X Marks:** Infeasible/unsafe points (blocked by dynamic obstacles or behind rover).
    - **Golden Star / Diamond:** The actively chosen optimal recovery target $p^*$!
  * When the rover rejoins the initial path, it shows a `REJOIN SUCCESSFUL` badge and seamlessly resumes following the cyan route!

---

## 7. Deliverable File Locations

* **Research Report (DOCX):** `autonomous_rover_research/results/reports/RESEARCH_REPORT.docx`
* **Research Report (PDF):** `autonomous_rover_research/results/reports/RESEARCH_REPORT.pdf`
* **Aggregated Metrics (CSV):** `autonomous_rover_research/results/processed/algorithm_comparison_summary.csv`
* **Raw Trial Outputs (JSON):** `autonomous_rover_research/results/raw/`
* **12 Academic Figures (PNG):** `autonomous_rover_research/results/figures/`
* **Literature Review & Comparison Table:** `autonomous_rover_research/documentation/LITERATURE_REVIEW.md`
* **Mathematical Derivations:** `autonomous_rover_research/documentation/MATHEMATICAL_MODEL.md`
* **Algorithm Design & State Machine:** `autonomous_rover_research/documentation/ALGORITHM_DESIGN.md`

---

## 8. Academic Citation

```bibtex
@techreport{autonomous_rover_pua_gpr_2026,
  title       = {Progress- and Uncertainty-Aware Global Path Recovery for Autonomous Mobile Robots in Dynamic Environments},
  author      = {Autonomous Robotics Research Group},
  institution = {MSA Autonomous Rover Project},
  year        = {2026},
  note        = {Comprehensive Technical Research Report and Software Suite}
}
```
#   M S A - P R O J E C T - S E M 3 -  
 