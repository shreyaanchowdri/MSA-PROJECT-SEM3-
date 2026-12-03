# Formal Research Gap and Proposed Technical Contribution

## Project Title
**Progress- and Uncertainty-Aware Global Path Recovery for Autonomous Mobile Robots in Dynamic Environments**

---

## 1. Context and Problem Statement

Hierarchical motion planning algorithms for autonomous mobile robots (AMRs) divide navigation into:
1. **Global Deliberative Planning:** Computes a static path $P = \{p_0, p_1, \dots, p_n\}$ optimizing global geometric clearance and path length.
2. **Local Reactive Avoidance:** Modulates robot velocity commands $(v, \omega)$ in real time to steer clear of dynamic obstacles (e.g., using Dynamic Window Approach, Artificial Potential Fields, or Timed Elastic Bands).

When a dynamic obstacle blocks the planned route, the robot temporarily departs from $P$. Once the immediate threat clears, the robot must rejoin the global path. Existing systems exhibit acute technical failures during this rejoining phase:
* **Retrograde Motion:** Returning to the departure point or the nearest waypoint often forces the robot backwards along the route it already covered or demands sharp 180-degree turns.
* **Predictive Blindness:** Rejoining points are chosen assuming obstacles are static or following deterministic linear paths, ignoring the rapid growth of predictive uncertainty over the lookahead horizon.
* **Target Chattering:** Evaluating candidate points independently at each time step causes the robot to oscillate between competing recovery targets as obstacle trajectories update.
* **Fragility to Secondary Interference:** If a second dynamic obstacle emerges during path recovery, existing controllers either freeze (deadlock) or abort back to global replanning.

---

## 2. Identified Research Gaps

Based on our systematic review of literature from 1986 through 2024 (spanning IEEE, Springer, Elsevier, and MDPI), we delineate four specific, unaddressed research gaps:

### Research Gap 1: Absence of Progress-Aware Multi-Candidate Path Rejoining
* **Current State:** Conventional hybrid planners [Wu et al., 2022; Hou et al., 2024] select a recovery target by either searching for the Euclidean nearest waypoint $p_{near} \in P$ or using a fixed index offset $p_{k + \delta}$.
* **Deficiency:** Neither approach evaluates whether the candidate point represents positive progress along the path relative to the robot's current pose, nor whether reaching it requires excessive turning energy. This leads to reverse driving, unnecessary path length, and high energy expenditure.
* **Gap Definition:** There is no closed-form, multi-candidate lookahead generator that simultaneously weights arc-length progress along the original global path, heading alignment, and remaining distance to goal under non-holonomic kinematic constraints.

### Research Gap 2: Disconnection Between Dynamic Prediction Uncertainty and Recovery Feasibility
* **Current State:** Dynamic obstacle trackers estimate velocities using Kalman Filters [Fulgenzi et al., 2007; Hu et al., 2023], but local planners typically evaluate collision risk using either deterministic point predictions or constant-radius circular safety buffers.
* **Deficiency:** Predictive uncertainty is fundamentally time-dependent: covariance ellipsoids $\Sigma_k(\tau)$ expand rapidly with lookahead time $\tau$. Treating a candidate recovery point as "safe" based on mean predicted obstacle positions leads to dangerous near-misses or late emergency stops. Moreover, when obstacles maneuver unpredictably, prediction error spikes, yet planners do not adaptively adjust safety margins based on observed prediction reliability.
* **Gap Definition:** Lack of an integrated recovery candidate evaluation metric that explicitly penalizes the time-propagated prediction covariance and scales safety thresholds with empirical prediction reliability.

### Research Gap 3: Decision Chattering and Lack of Recovery Commitment Hysteresis
* **Current State:** Multi-objective scoring functions evaluate candidate points at every control cycle (typically 10–20 Hz).
* **Deficiency:** Small fluctuations in sensor noise or minor shifts in obstacle velocity vectors frequently cause the minimum-cost candidate to jump between distant path waypoints. This causes severe angular acceleration spikes ("steering chattering"), high wear on robot actuators, and degraded trajectory tracking.
* **Gap Definition:** Lack of a formal hysteresis formulation—combining explicit target switching penalties, minimum commitment dwell times, and safety-override triggers—tailored specifically to path recovery selection.

### Research Gap 4: Inadequate Handling of Repeated Obstacle Interference During Recovery
* **Current State:** State-of-the-art architectures treat obstacle avoidance as an atomic event: [Normal Following $\to$ Avoidance $\to$ Normal Following].
* **Deficiency:** In real-world environments, a second obstacle often appears while the robot is actively executing a recovery trajectory toward a selected rejoining waypoint. Existing systems lack an explicit intermediate state machine to safely interrupt recovery, hold or divert velocity, reassess the viability of the committed candidate, and cleanly transition without full global replanning.
* **Gap Definition:** Absence of a dedicated, verified finite state machine that models repeated obstacle interference during recovery execution.

---

## 3. Proposed Technical Contributions

To address these gaps without making unsubstantiated claims of universal novelty, this project introduces the **Progress- and Uncertainty-Aware Global Path Recovery (PUA-GPR)** system. Our defensible contributions are:

```
+--------------------------------------------------------------------------------------------------+
|                     PROGRESS- AND UNCERTAINTY-AWARE GLOBAL PATH RECOVERY (PUA-GPR)               |
+--------------------------------------------------------------------------------------------------+
|  1. Multi-Candidate Progress-Preserving Generator:                                              |
|     - Discretizes the remaining global route into forward candidate waypoints {p_k}.             |
|     - Rejects any candidate with negative route progress (s_k <= s_departure).                   |
|     - Calculates kinematically feasible Dubins/Reeds-Shepp or dynamic window arrival times.       |
|                                                                                                  |
|  2. Uncertainty-Aware and Reliability-Monitored Dynamic Obstacle Prediction:                     |
|     - Kalman filter state estimation with time-propagated covariance Sigma(tau) = F Sigma F^T + Q|
|     - Online tracking of prediction error residuals e_t = ||p_actual - p_pred||.                 |
|     - Dynamic reliability coefficient Lambda(t) that dynamically scales repulsive buffers.     |
|                                                                                                  |
|  3. Normalized Multi-Objective Candidate Optimization:                                           |
|     J(p) = w_d * D(p) + w_r * R(p) + w_u * U(p) + w_p * P(p) + w_s * S(p)                         |
|     - Incorporating hard collision constraints prior to cost optimization.                       |
|     - Hysteresis switching penalty w_s to suppress target chattering.                            |
|     - Minimum commitment duration tau_commit before non-emergency target switching.              |
|                                                                                                  |
|  4. Repeated-Interference Recovery Finite State Machine:                                         |
|     - 17 explicit discrete states managing deviation, recovery commitment, interruption,        |
|       safe braking, and resumption without catastrophic global replanning overhead.             |
+--------------------------------------------------------------------------------------------------+
```

---

## 4. Rigorous Comparison Against Baseline Architectures

To ensure honest and reproducible benchmarking, the proposed PUA-GPR method is evaluated alongside three rigorously implemented baselines operating under identical environmental conditions and vehicle models:

1. **Method 1 (M1) — Conventional Global Planner + DWA (Pure Reactive):**
   * Computes $A^*$ global route.
   * Employs standard Fox et al. (1997) DWA for local avoidance.
   * Possesses no explicit recovery mechanism; attempts to steer toward the final goal directly once obstacles are cleared.
2. **Method 2 (M2) — Global Planner + DWA + Nearest-Waypoint Recovery:**
   * Computes $A^*$ global route.
   * Employs DWA for local avoidance.
   * Uses standard industrial heuristic: pursues the Euclidean-nearest waypoint on the global path to recover, regardless of forward progress or turning angle.
3. **Method 3 (M3) — Dynamic Obstacle Prediction + Uncertainty-Aware Avoidance:**
   * Kalman filter obstacle tracking and predictive collision avoidance.
   * Reconnects to the global path using a fixed forward lookahead index without stability hysteresis or multi-candidate progress optimization.
4. **Method 4 (M4) — Proposed PUA-GPR Framework:**
   * Complete progress-aware candidate generation, time-growing covariance uncertainty scoring, online prediction reliability monitoring, hysteresis-governed target selection, and repeated-interference recovery state handling.

This comparative matrix ensures that our performance gains are scientifically attributable to the proposed algorithmic components rather than an artificially weakened baseline.
