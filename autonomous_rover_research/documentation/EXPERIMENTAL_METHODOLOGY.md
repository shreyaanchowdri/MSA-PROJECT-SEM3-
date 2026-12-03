# Comprehensive Experimental Methodology

---

## 1. Experimental Design and Objectives

The objective of the experimental framework is to empirically evaluate the performance, safety, progress preservation, stability, and computational complexity of the proposed **Progress- and Uncertainty-Aware Global Path Recovery (PUA-GPR, Method 4)** framework against three foundational baseline methods (M1, M2, and M3).

### Research Hypotheses
1. **Hypothesis 1 (Progress Preservation):** Forward-progress-weighted candidate selection $P(p_k)$ eliminates retrograde motion and reduces recovery path length compared to naive nearest-waypoint pursuit (M2).
2. **Hypothesis 2 (Uncertainty-Aware Safety):** Time-propagating covariance scaling $\Sigma(\tau)$ and empirical reliability monitoring $\Lambda(t)$ increase minimum dynamic clearance under maneuvering targets compared to deterministic baselines (M1, M2).
3. **Hypothesis 3 (Decision Stability):** Incorporating switching penalties $S(p)$ and hysteresis deadbands $\Delta J_{hysteresis}$ suppresses high-frequency target chattering without compromising emergency collision avoidance.
4. **Hypothesis 4 (Repeated Interference Resilience):** An explicit 17-state finite state machine with interrupt triggers enables safe diversion and recovery resumption when secondary dynamic obstacles interfere.

---

## 2. Benchmark Navigation Configurations

Every trial evaluates one of the following four standardized algorithms operating in identical physical environments with identical vehicle kinematic constraints:

1. **Method 1 (M1) — Conventional Global Planner + Pure Reactive DWA (No Path Recovery):**
   * Deliberative $A^*$ planner computes initial route $P$.
   * Classical Dynamic Window Approach (Fox et al., 1997) executes reactive evasion.
   * Following avoidance, the robot steers straight toward the final destination $G$ without restoring its original global trajectory.
2. **Method 2 (M2) — Global Planner + DWA + Nearest-Waypoint Path Recovery:**
   * Standard industrial ROS navigation stack heuristic (`move_base` / `Nav2`).
   * When clear of dynamic obstacles, the rover targets the Euclidean-nearest waypoint $p_{near} \in P$, ignoring forward progress or turning angles.
3. **Method 3 (M3) — Dynamic Obstacle Prediction + Fixed-Lookahead Recovery:**
   * Dynamic obstacles tracked via Kalman filtering.
   * Recovery is performed by steering toward a static lookahead waypoint $k_{rec} = k_{current} + \Delta k_{fixed}$ along the global path without candidate optimization or stability hysteresis.
4. **Method 4 (M4) — Proposed Progress- and Uncertainty-Aware Global Path Recovery (PUA-GPR):**
   * Multi-candidate forward lookahead generation along remaining route.
   * Time-growing covariance propagation $\Sigma(\tau) = F(\tau) P F(\tau)^T + Q(\tau)$.
   * Online prediction residual tracking and reliability monitoring $\Lambda(t) = \exp(-\bar{e}/\sigma_{ref})$.
   * Normalized multi-objective cost optimization $J(p_k) = w_d D + w_r R + w_u U + w_p P + w_s S$.
   * Stability management via hysteresis deadband and commitment dwell time $\tau_{commit}$.
   * 17-state finite state machine managing repeated dynamic interference and recovery resumption.

---

## 3. The 18 Standardized Benchmark Scenarios

Experiments span 18 distinct scenario configurations covering isolated obstacles, dense multi-agent interactions, narrow passages, and high prediction uncertainty:

| Scenario ID | Name | Environmental Characteristics & Stress Conditions |
| :--- | :--- | :--- |
| `empty` | Empty Baseline | Open $50 \times 50\ \mathrm{m}$ map without obstacles. Measures nominal trajectory tracking. |
| `static_obstacle` | Static Blockage | Static rectangle ($8 \times 8\ \mathrm{m}$) and circle ($r=3.5\ \mathrm{m}$) obstructing direct route. |
| `single_crossing` | Single Dynamic Crossing | One dynamic obstacle ($r=0.7\ \mathrm{m}, v=0.9\ \mathrm{m/s}$) intersecting path at 45°. |
| `multiple_dynamic` | Multiple Dynamic Obstacles | 3 moving obstacles with straight, horizontal, and circular trajectory patterns. |
| `sudden_turn` | Sudden Heading Shift | Dynamic obstacle executing an abrupt 90° turn midway, spiking prediction residuals. |
| `sudden_accel` | Sudden Acceleration | High-speed crossing obstacle ($v=1.4\ \mathrm{m/s}$) testing emergency braking dynamics. |
| `nearest_unsafe` | Nearest Recovery Unsafe | Moving obstacle lingering directly behind the departure point, penalizing M2. |
| `multi_candidate_feasible` | Multi-Candidate Feasible | Environment where several forward waypoints are simultaneously accessible. |
| `high_uncertainty` | High Sensor Jitter | Fast Brownian drifting obstacle testing covariance ellipsoid inflation. |
| `narrow_passage` | Narrow Corridor | $6\ \mathrm{m}$ wide corridor bounded by static walls with an active moving obstacle. |
| `repeated_interference` | Repeated Interference | Secondary dynamic obstacle intercepts the rover while executing recovery. |
| `multi_interference_dense`| Dense Repeated Interference | Successive encounters with 3 distinct moving obstacles during transit. |
| `all_candidates_unsafe` | All Candidates Blocked | Broad moving obstacle blocking all forward points, forcing safe-stop / wait state. |
| `destination_blocked` | Destination Blocked | Dynamic obstacle orbiting destination $G$, testing terminal safety behavior. |
| `close_to_route` | Displaced Initial Pose | Rover starts $2.0\ \mathrm{m}$ lateral to global path, testing initial path rejoining. |
| `drawn_path_scenario` | Drawn Custom Path | Freehand curved mission path with sinusoidal crossing dynamic obstacle. |
| `high_speed_rover` | High-Speed Rover | High-velocity rover ($v_{max}=2.5\ \mathrm{m/s}, a_{max}=1.5\ \mathrm{m/s^2}$) with tight stopping limits. |
| `dense_obstacle_clutter` | Dense Clutter | 3 static geometric obstacles combined with 3 unpredictable dynamic obstacles. |

---

## 4. Evaluation Metrics and Statistical Protocols

To ensure rigorous academic reporting, 15 distinct performance metrics are evaluated across every simulation trial:

1. **Goal Success Rate ($S_{goal} \in \{0, 1\}$):** Binary indicator of reaching within $0.5\ \mathrm{m}$ of $G$ without collision.
2. **Collision Rate ($C_{rate} \in \{0, 1\}$):** Binary indicator of any surface clearance $\le 0.0\ \mathrm{m}$.
3. **Minimum Clearance ($d_{min}^{clear}\ [\mathrm{m}]$):** Minimum observed spatial clearance to any obstacle.
4. **Path Length ($L_{actual}\ [\mathrm{m}]$):** Integrated arc-length distance traversed by rover.
5. **Travel Time ($T_{travel}\ [\mathrm{s}]$):** Elapsed simulation duration to reach goal or terminate.
6. **Maximum Deviation ($d_{max}^{\perp}\ [\mathrm{m}]$):** Peak cross-track perpendicular distance from the global path.
7. **Recovery Success Rate ($S_{rec} \in \{0, 1\}$):** Success in completing path rejoining following departure.
8. **Recovery Time ($T_{rec}\ [\mathrm{s}]$):** Total time spent in deviation, avoidance, and recovery states.
9. **Number of Recovery Attempts ($N_{rec}$):** Frequency of entering deviation mode.
10. **Target Switch Count ($N_{switch}$):** Discretionary changes of active rejoining target.
11. **Switches Prevented ($N_{prev}$):** Target oscillations suppressed by hysteresis and dwell time.
12. **Emergency Stops ($N_{stop}$):** Frequency of invoking zero-velocity braking.
13. **Replanning Frequency ($N_{replan}$):** Number of full global replanning requests.
14. **Mean Computation Time ($\bar{t}_{cpu}\ [\mathrm{ms}]$):** Average CPU calculation time per simulation step.
15. **Worst-Case Computation Time ($t_{cpu}^{max}\ [\mathrm{ms}]$):** Peak single-step execution time.

### Statistical Aggregation Protocol
* Multi-trial repetitions across distinct pseudo-random seeds ($seed = seed_{base} + 17 \cdot i$).
* Mean $\mu = \frac{1}{N}\sum x_i$ and sample standard deviation $s = \sqrt{\frac{1}{N-1}\sum (x_i - \mu)^2}$.
* Two-sided 95% Student's $t$ / Gaussian Confidence Intervals: $\mathrm{CI}_{95} = \pm 1.96 \frac{s}{\sqrt{N}}$.
