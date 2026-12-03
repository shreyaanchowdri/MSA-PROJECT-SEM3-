# Comprehensive Literature Review

## Title: Progress- and Uncertainty-Aware Global Path Recovery for Autonomous Mobile Robots in Dynamic Environments

---

## 1. Introduction and Scope

Autonomous Mobile Robots (AMRs) operating in unstructured and shared dynamic environments (such as warehouses, industrial facilities, agricultural fields, and planetary exploration sites) face the continuous challenge of balancing long-range goal optimality with immediate local safety. The prevailing paradigm in autonomous navigation is the **hierarchical architecture**, which decouples navigation into:
1. **Global Path Planning:** Deliberative algorithms that compute an optimal, collision-free geometric route $P = \{p_0, p_1, \dots, p_n\}$ through static obstacles from start $S = (x_s, y_s)$ to goal $G = (x_g, y_g)$.
2. **Local Reactive Collision Avoidance:** High-frequency motion controllers that sample feasible kinematic control inputs $(v, \omega)$ to safely bypass dynamic obstacles or unexpected unmapped blockages.

While substantial academic effort has focused on perfecting global path search ($A^*$, Dijkstra, Jump Point Search, $RRT^*$) and real-time reactive collision evasion (Dynamic Window Approach, Timed Elastic Bands, Artificial Potential Fields, Velocity Obstacles), a fundamental gap remains in the **recovery transition phase**:
> *When an unexpected dynamic obstacle forces the robot to veer off its planned global path, how should the robot select a safe, feasible, progress-preserving, and stable rejoining point along the remaining route under dynamic obstacle prediction uncertainty?*

This review synthesizes the state of the art, analyzes foundational and contemporary methodologies across IEEE, Springer, Elsevier, and MDPI, and presents a comprehensive comparative analysis of existing approaches.

---

## 2. Theoretical Categorization of Related Work

### 2.1 Reactive Collision Avoidance Paradigms
Classic local planners like the **Dynamic Window Approach (DWA)** [Fox et al., 1997] translate non-holonomic acceleration limits directly into velocity search windows:
$$V_d = \{ (v, \omega) \mid v \in [v_{min}, v_{max}] \cap [\hat{v} - \dot{v}_{max}\Delta t, \hat{v} + \dot{v}_{max}\Delta t] \}$$
Trajectories are scored using heuristic weighted sums of target heading alignment, clearance to the nearest obstacle, and forward velocity. Although robust and widely adopted, traditional DWA is memoryless and myopic: when evading an obstacle, it focuses only on the immediate local step, frequently diverging far from the global corridor or oscillating around moving obstacles.

**Artificial Potential Fields (APF)** [Khatib, 1986] and **Vector Field Histograms (VFH)** [Borenstein & Koren, 1991] guide robots via gradient descent over virtual forces. Despite their computational simplicity, both are notoriously vulnerable to local minimum traps, oscillations between competing obstacles, and severe goal-unreachable scenarios.

Optimization-based techniques, notably the **Timed Elastic Band (TEB)** [Rösmann et al., 2013, 2017], deform paths over discretized temporal intervals $\Delta T_i$, explicitly optimizing velocity and acceleration limits. TEB natively maintains global path proximity by treating path waypoints as elastic anchors; however, in dense dynamic environments with moving obstacles, non-linear optimization often falls into suboptimal local homotopy minima or incurs prohibitive computation times on resource-constrained microcontrollers.

### 2.2 Obstacle Motion Prediction and Predictive Uncertainty
In dynamic environments, treating moving obstacles as stationary instantaneously causes collision risks. Early extensions introduced **Velocity Obstacles (VO)** and **Reciprocal Velocity Obstacles (RVO)** [van den Berg et al., 2008], which assume constant linear velocity vectors. While mathematically elegant for cooperative multi-agent setups, standard VO models are deterministic and fail when dynamic obstacles maneuver unpredictably.

To incorporate perception uncertainty, **Probabilistic Velocity Obstacles (PVO)** [Fulgenzi et al., 2007] employ Bayesian Occupancy Filters to represent collision risk probabilistically. In modern robotics, **Kalman Filter (KF)** and **Extended Kalman Filter (EKF)** state estimation track obstacle position $(x_o, y_o)$ and velocity $(v_x, v_y)$. 

Crucially, as established in recent trajectory prediction literature [Hu et al., 2023], predictive uncertainty is **time-dependent**:
$$\Sigma_o(t + \tau) = F(\tau) \Sigma_o(t) F^T(\tau) + Q(\tau)$$
The covariance ellipsoid grows monotonically over the forecast horizon $\tau$. Neglecting this growth leads to dangerous overconfidence in distant predictions. Furthermore, observing past prediction residuals $e_t = \|p_{actual}(t) - p_{pred}(t)\|$ provides a critical online measure of **prediction reliability**. If an obstacle abruptly accelerates or changes heading, prediction reliability plunges, mandating conservative safety buffers.

### 2.3 Path Recovery and Rejoining Strategies
In conventional ROS navigation stacks and hybrid planners [Wu et al., 2022; Guo et al., 2023; Hou et al., 2024], path recovery is handled in one of three primitive manners:
1. **Full Global Replanning:** Re-running $A^*$ or $RRT^*$ from the robot's displaced position to the goal. While mathematically simple, this incurs heavy CPU spikes, erases global intention, and causes erratic global path jumping ("path thrashing").
2. **Nearest-Waypoint Pursuit:** Steering toward the Euclidean-closest waypoint on the original route. If the obstacle pushed the robot backward or sideways, the closest waypoint may lie behind the robot, resulting in retrograde motion, unnecessary U-turns, and loss of mission efficiency.
3. **Fixed Lookahead Tracking:** Directing the local controller toward a point fixed at an index $k = k_{current} + \Delta k$. This heuristic ignores kinematic feasibility, does not verify whether the lookahead point will be occupied by moving obstacles upon arrival, and cannot adapt to varying deviation distances.

### 2.4 Decision Stability, Hysteresis, and Repeated Interference
When multiple candidate rejoining points along the original path are evaluated, sensor noise and dynamic obstacle movement frequently cause the optimal candidate index $k^*$ to alternate rapidly between adjacent waypoints. This generates **high-frequency target chattering**, where the rover repeatedly jerks its steering between recovery targets.

To ensure stability in hybrid dynamical systems, switching theory mandates the introduction of **hysteresis bands** and **switching penalties**:
$$J(p_k) = J_{raw}(p_k) + S(p_k)$$
where $S(p_k) = 0$ if $p_k = p_{active}$ and $S(p_k) = w_s$ if $p_k \neq p_{active}$, alongside a minimum dwell time $\tau_{commit}$ before allowing discretionary target replacement.

Finally, in realistic dynamic environments, obstacle encounters are rarely isolated. An AMR executing a recovery maneuver toward candidate $p^*$ may encounter a second dynamic obstacle. Existing frameworks typically lack explicit state transitions for **repeated interference**, leading to state deadlock, failure to brake in time, or severe tracking degradation.

---

## 3. Systematic Literature Comparison Table

The following comparison table evaluates prior art across all 13 critical technical criteria specified in the research protocol:

| Research Paper | Year | Research Problem | Method | Dynamic Obstacle Handling | Prediction Method | Uncertainty Handling | Global Path Recovery | Recovery-Point Selection | Stability Handling | Experimental Validation | Limitations | Relevance to Proposed Project |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Fox et al. [REF-01]** | 1997 | High-speed reactive collision avoidance | Dynamic Window Approach (DWA) | Instantaneous dynamic window search | None (quasi-static assumption) | None (deterministic clearance) | None (pure local goal pursuit) | None | Velocity limit bounds (implicit) | Physical robot (B21) | No memory, local traps, ignores global path recovery | Foundational baseline local avoidance model (M1) |
| **Khatib [REF-02]** | 1986 | Real-time obstacle avoidance | Artificial Potential Fields (APF) | Repulsive potential gradients | None | None | None | None | None (susceptible to oscillations) | Simulation | Local minima, narrow passage trapping | Classical baseline comparison |
| **Borenstein & Koren [REF-03]** | 1991 | Local minimum avoidance in reactive planning | Vector Field Histogram (VFH) | Polar obstacle density reduction | None | None | None | None | Low-pass filter on polar histogram | Physical mobile platform | Kinematics not tightly bounded; no path rejoining | Demonstrates need for stable steering directions |
| **Rösmann et al. [REF-04]** | 2013 | Kinodynamic local trajectory optimization | Timed Elastic Band (TEB) | Optimization obstacle penalty vertices | Constant velocity over local horizon | None (hard/soft Euclidean margins) | Elastic deformation along path | Deformation of original waypoints | Continuity in optimization initialization | Simulation & Pioneer 3-DX | High computation in dense scenes; local minima traps | Alternative optimization baseline |
| **Rösmann et al. [REF-05]** | 2017 | Navigation in distinct homotopy classes | Homotopy TEB | Multi-hypothesis trajectory optimization | Constant velocity | None | Parallel band deformation | Homotopy candidate ranking | Trajectory warm-starting | Pioneer 3-DX robot | No explicit predictive uncertainty growth; high CPU | Benchmark for multi-candidate evaluation |
| **Fulgenzi et al. [REF-06]** | 2007 | Navigation in uncertain dynamic environments | Probabilistic Velocity Obstacles + BOF | Velocity Obstacles with collision probability | Bayesian Occupancy Filter | Occupancy probability distributions | None (goal-oriented VO) | None | Probability thresholding | Simulated robotic wheelchair | Only reactive avoidance; no global path restoration | Informs probabilistic collision risk formulation |
| **van den Berg et al. [REF-07]** | 2008 | Multi-agent reciprocal collision avoidance | Reciprocal Velocity Obstacles (RVO) | Reciprocal velocity cone formulation | Linear extrapolation | None (exact geometry) | None (waypoint tracking) | None | Symmetry breaking via reciprocity | Simulation (multi-agent) | Assumes reciprocal agents; fails with uncooperative dynamic obstacles | Demonstrates dynamic avoidance mechanics |
| **Wu et al. [REF-08]** | 2022 | Dynamic path planning for automated forklifts | Smoothing A* + Improved DWA | DWA local reactive avoidance | None (reactive trigger) | Fixed safety radius | Lookahead index switching | Fixed forward waypoint step | None | Simulation & AGV platform | Fixed lookahead heuristic; no uncertainty modeling; no chattering suppression | Standard industrial hybrid baseline (M2) |
| **Guo et al. [REF-09]** | 2023 | AGV navigation under unexpected obstacles | Improved A* + DWA Fusion | Adaptive weighting in DWA | None | Distance buffer | Global route re-tracking | Nearest forward node | None | Simulation & industrial AGV | Lacks motion prediction; chattering near decision boundaries | Baseline hybrid planner |
| **Hou et al. [REF-10]** | 2024 | Mobile robot navigation in dynamic environment | Improved SSA + Adaptive DWA | Dynamic window with adaptive weights | None | None | Re-triggers path following | Closest path waypoint | None | Simulation (MATLAB) | Can cause backward travel; ignores future obstacle trajectory | Illustrates need for forward progress awareness |
| **Hu et al. [REF-11]** | 2023 | Real-time vehicle trajectory forecasting | Context-Aware Timewise VAE | Deep probabilistic trajectory prediction | Variational Autoencoder | Covariance estimation over time | None (autonomous driving focus) | None | Temporal latent conditioning | Public datasets (nuScenes, INTERACTION) | High computational demand; requires neural hardware | Justifies covariance expansion over horizon $\tau$ |
| **Sani et al. [REF-12]** | 2024 | Survey of autonomous AMR navigation methods | Systematic Review | Broad survey of DWA, APF, RRT, MPC | Reviews EKF, UKF, NN | Reviews chance constraints | Identifies recovery as an unresolved issue | Highlights lookahead limitations | Highlights chattering problems | Literature synthesis | Survey paper; no novel algorithmic implementation | Directly validates the research gap addressed here |

---

## 4. Critical Synthesis and Theoretical Insights

From this rigorous comparative analysis, three major scientific insights emerge:

1. **The Fallacy of Nearest-Point Rejoining:** 
   Standard industrial stacks (e.g., standard ROS `move_base` / `Nav2`) and recent publications [Wu et al., 2022; Hou et al., 2024] default to pursuing the nearest waypoint on the original route after an obstacle avoidance maneuver. If the rover has traveled alongside an obstacle or was forced rearward, the closest point lies behind the rover's current forward heading, inducing counterproductive retrograde travel, angular oscillations, and increased mission duration.
2. **The Danger of Horizon-Invariant Uncertainty:**
   Dynamic obstacle predictions that ignore time-growing covariance ($\Sigma(\tau) \propto \tau^2$) treat predictions 5 seconds into the future with the same confidence as predictions 0.5 seconds ahead. Under actual non-linear or maneuvering obstacle paths, this produces false clearance estimates, leading to catastrophic late emergency stops.
3. **The Necessity of Explicit Recovery Stability:**
   Evaluating multiple candidate rejoining points creates a discrete combinatorial decision problem. Without a mathematically rigorous hysteresis mechanism (switching penalty $w_s$ combined with a commitment horizon $\tau_{commit}$), minor variations in predicted obstacle distance trigger high-frequency switching between distant candidates, destabilizing the rover's steering controller.

---

## 5. Conclusion

Existing literature provides strong isolated foundations for global route calculation and local dynamic avoidance, but systematically neglects the **progress-preserving, uncertainty-aware, and stability-governed rejoining phase**. This project bridges that gap by formulating an integrated mathematical framework and state-machine architecture that addresses each of these documented deficiencies.
