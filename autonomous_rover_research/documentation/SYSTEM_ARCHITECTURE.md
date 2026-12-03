# Comprehensive System Architecture

---

## 1. Architectural Philosophy and Decoupling

The autonomous rover research software architecture is engineered under strict decoupling principles:
1. **Simulation Engine Independence:** The physical simulation, kinematic integration, obstacle dynamics, and navigation state machine operate as pure, headless Python packages without dependencies on the graphical user interface.
2. **Deterministic Reproducibility:** Every simulation run and automated experiment accepts an explicit random seed, fixing obstacle trajectories, initial perturbations, and sensor noise for scientific repeatability.
3. **Pluggable Algorithmic Layers:** Global planners ($A^*$, Waypoints, Drawn Paths), local collision avoidance (DWA, APF), state estimators (Kalman Filter with Covariance Propagation), and recovery managers (M1, M2, M3, M4) adhere to standardized abstract base interfaces.
4. **Rich Interactive Presentation:** A 10-page Streamlit and Plotly laboratory dashboard reads simulation states, logs, and experimental records without mutating simulation core physics.

---

## 2. Global Architecture Diagram

```mermaid
flowchart TD
    subgraph UI_Layer["User Interface & Dashboard (Streamlit & Plotly)"]
        UI_Env["Page 2: Environment Designer"]
        UI_Ctrl["Page 3: Rover Controls"]
        UI_Sim["Page 4: Live Simulation"]
        UI_Rec["Page 5: Recovery Analysis"]
        UI_Pred["Page 6: Prediction & Uncertainty"]
        UI_Lab["Page 7: Experiment Lab"]
        UI_Perf["Page 8: Performance Analytics"]
        UI_Rep["Page 9: Research Report"]
        UI_Diag["Page 10: Logs & Diagnostics"]
    end

    subgraph Config_Layer["Configuration & Persistence"]
        YAML_Def["default_config.yaml"]
        YAML_Exp["experiment_config.yaml"]
    end

    subgraph Sim_Engine["Core Simulation & Kinematics Engine"]
        Env["Environment\n(Grid, Boundaries, Obstacles)"]
        Rover["Rover Kinematics\n(Unicycle Model, RK4 Integration)"]
        DynObs["Dynamic Obstacles\n(LCV, Sine, Circle, Waypoints)"]
        FSM["17-State Navigation FSM"]
        SimRunner["Simulator Orchestrator"]
    end

    subgraph Planning_Subsystem["Planning & Navigation Subsystem"]
        GP["Global Planner\n(A*, Manual, Drawn)"]
        PT["Path Tracker\n(Arc-length Projection, Frenet)"]
        LP["Local Planner\n(DWA, Window Sampling)"]
        CC["Collision Checker\n(Time-dependent Clearance)"]
    end

    subgraph Prediction_Subsystem["Prediction & Uncertainty Subsystem"]
        OT["Obstacle Tracker\n(Multi-target Kalman Filter)"]
        MP["Motion Predictor\n(F^m State Horizon Rollout)"]
        UE["Uncertainty Estimator\n(Covariance Growth Sigma(tau))"]
        RM["Reliability Monitor\n(Residual Tracking & Lambda(t))"]
    end

    subgraph Recovery_Subsystem["Progress-Aware Recovery Subsystem"]
        DD["Deviation Detector\n(Orthogonal Thresholding)"]
        CG["Candidate Generator\n(Arc-length Lookahead Sampler)"]
        FC["Feasibility Checker\n(Hard Reachability & Safety Filters)"]
        RS["Recovery Selector\n(Normalized Multi-Objective J(p))"]
        SM["Stability Manager\n(Hysteresis & Commit Dwell Time)"]
        RE["Recovery Executor\n(Trajectory Guidance & Interruption)"]
    end

    subgraph Experiment_Subsystem["Experiments & Statistical Analytics"]
        Scen["18 Presets & Scenarios"]
        ExpRunner["Multi-Trial Headless Runner"]
        Metrics["15 Performance Metrics"]
        Stat["Statistical Aggregator & Confidence Intervals"]
    end

    Config_Layer --> Sim_Engine
    Sim_Engine <--> Planning_Subsystem
    Planning_Subsystem <--> Prediction_Subsystem
    Planning_Subsystem <--> Recovery_Subsystem
    Prediction_Subsystem --> Recovery_Subsystem
    Sim_Engine --> Experiment_Subsystem
    Sim_Engine --> UI_Sim
    Experiment_Subsystem --> UI_Perf
    Experiment_Subsystem --> UI_Rep
    Recovery_Subsystem --> UI_Rec
    Prediction_Subsystem --> UI_Pred
```

---

## 3. Modular Package Breakdown

### 3.1 `simulation/`
* `environment.py`: Represents 2D continuous space with boundaries, static rectangular/circular obstacles, spatial index, and coordinate conversion.
* `rover.py`: Implements unicycle kinematics, velocity and acceleration limits, footprint circles, orientation wrap-around, and forward Euler / RK4 integration.
* `obstacles.py`: Manages collections of dynamic obstacles supporting straight-line, circular, sinusoidal, crossing, and piecewise waypoint trajectories.
* `state_machine.py`: Manages the 17-state finite state machine, handling state transitions, trigger conditions, and event logging.
* `simulator.py`: High-level orchestrator coordinating rover, environment, planner, prediction, and recovery modules step-by-step.

### 3.2 `planning/`
* `global_planner.py`: Grid-based $A^*$ path planner with diagonal movements, waypoint pruning, manual waypoint sequence validator, and drawn-path interpolation.
* `path_tracker.py`: Computes continuous cumulative arc-length distances, orthogonal projection, cross-track error, and lookahead pure pursuit / heading targets.
* `local_planner.py`: Dynamic Window Approach (DWA) implementation sampling $(v, \omega)$ space under acceleration limits.
* `collision_checker.py`: Static and dynamic collision detection with circular footprint expansions.

### 3.3 `prediction/`
* `obstacle_tracker.py`: Tracks moving obstacles using 4-state Linear Kalman Filters ($[x, y, v_x, v_y]^T$).
* `motion_predictor.py`: Computes $m$-step ahead state rollouts $\hat{\mathbf{x}}(t + \tau) = F^m \hat{\mathbf{x}}(t)$.
* `uncertainty_estimator.py`: Computes propagating covariance ellipsoids $\Sigma_o(\tau)$ and extracts maximum eigenvalue uncertainties.
* `reliability_monitor.py`: Computes rolling-window prediction residuals and the prediction reliability coefficient $\Lambda(t) \in (0, 1]$.

### 3.4 `recovery/`
* `deviation_detector.py`: Detects when cross-track error exceeds deviation tolerance $\delta_{dev}$ and records departure progress $s_{dep}$.
* `candidate_generator.py`: Generates candidate rejoining waypoints $\{p_k\}$ along the remaining route with forward progress $s(p_k) > s_{dep}$.
* `feasibility_checker.py`: Applies hard kinematic reachability, turning limits, static clearance, and dynamic safety constraints.
* `recovery_selector.py`: Computes normalized multi-objective costs $J(p_k) = w_d D + w_r R + w_u U + w_p P + w_s S$.
* `stability_manager.py`: Implements target commitment duration $\tau_{commit}$ and hysteresis gap $\Delta J_{hysteresis}$ to suppress chattering.
* `recovery_executor.py`: Steers rover toward selected recovery target, monitors arrival within rejoining tolerance, and handles interrupts.

### 3.5 `experiments/`
* `scenarios.py`: Configures the 18 standardized benchmark scenarios (empty, static, crossing, high uncertainty, narrow passage, repeated interference, etc.).
* `experiment_runner.py`: Executes multi-trial batch simulations across algorithms M1–M4.
* `metrics.py`: Evaluates the 15 mandated performance metrics (success rate, collision rate, clearance, path length, travel time, recovery time, switches, etc.).
* `statistical_analysis.py`: Computes means, standard deviations, confidence intervals, and hypothesis comparisons.

### 3.6 `dashboard/`
* Multi-page Streamlit application comprising:
  1. `overview.py`: Executive summary, research question, active config, and real metrics.
  2. `environment_designer.py`: Interactive map canvas to set source, destination, waypoints, drawn paths, and obstacles.
  3. `rover_control.py`: Dynamic tuning of physical velocity/acceleration constraints and initial pose.
  4. `live_simulation.py`: Real-time animated simulation view with step-by-step playback controls and trajectory trails.
  5. `recovery_analysis.py`: Detailed inspection of candidate recovery points, rejected reasons, and score breakdowns.
  6. `prediction_analysis.py`: Real-time Kalman covariance ellipsoids, prediction error histories, and reliability scores.
  7. `experiment_lab.py`: Interactive batch runner to launch automated scenario tests across M1–M4.
  8. `performance.py`: Interactive Plotly comparison charts across all 15 metrics.
  9. `research_report.py`: In-depth automated scientific report generator with tables and figures.
  10. `diagnostics.py`: Timestamped event and warning logger with severity filtering.
