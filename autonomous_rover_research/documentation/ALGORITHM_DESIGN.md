# Algorithmic Design and State Machine Specification

---

## 1. The 17-State Navigation Finite State Machine

The autonomous navigation system operates via an explicit 17-state Finite State Machine (FSM). Every state transition is logged with a high-resolution simulation timestamp, trigger reason, and active vehicle telemetry.

```mermaid
stateDiagram-v2
    [*] --> INITIALIZATION
    INITIALIZATION --> GLOBAL_PLANNING: Environment & Goal Set
    GLOBAL_PLANNING --> PATH_FOLLOWING: Valid Path Generated
    GLOBAL_PLANNING --> FAILURE_OR_REPLANNING: Goal Unreachable

    PATH_FOLLOWING --> OBSTACLE_DETECTION: Sensor Detects Obstacle within Sensing Radius
    PATH_FOLLOWING --> GOAL_REACHED: Distance to Goal < Tolerance

    OBSTACLE_DETECTION --> OBSTACLE_PREDICTION: Obstacle Identified
    OBSTACLE_PREDICTION --> RISK_EVALUATION: Trajectory & Covariance Propagated

    RISK_EVALUATION --> PATH_FOLLOWING: Collision Risk Low
    RISK_EVALUATION --> TEMPORARY_AVOIDANCE: Collision Risk > Threshold

    TEMPORARY_AVOIDANCE --> DEVIATION_TRACKING: Rover Veers Off Global Path (d_perp > d_dev)
    TEMPORARY_AVOIDANCE --> SAFE_STOP: No Feasible Velocity in Dynamic Window

    DEVIATION_TRACKING --> RECOVERY_CANDIDATE_GENERATION: Immediate Obstacle Threat Cleared
    DEVIATION_TRACKING --> TEMPORARY_AVOIDANCE: Ongoing Obstacle Maneuver

    RECOVERY_CANDIDATE_GENERATION --> RECOVERY_FEASIBILITY_CHECK: Candidates Generated
    RECOVERY_FEASIBILITY_CHECK --> RECOVERY_TARGET_SELECTION: Feasible Set Non-Empty
    RECOVERY_FEASIBILITY_CHECK --> SAFE_STOP: Feasible Set Empty

    RECOVERY_TARGET_SELECTION --> RECOVERY_EXECUTION: Optimal Candidate p* Committed
    
    RECOVERY_EXECUTION --> RECOVERY_VERIFICATION: Rover Enters Rejoining Threshold (d < d_rejoin)
    RECOVERY_EXECUTION --> TEMPORARY_AVOIDANCE: Secondary Obstacle Intercepts (Repeated Interference)
    RECOVERY_EXECUTION --> SAFE_STOP: Kinematic Deadlock

    RECOVERY_VERIFICATION --> GLOBAL_PATH_CONTINUATION: Path Alignment Confirmed (heading & progress)
    RECOVERY_VERIFICATION --> RECOVERY_EXECUTION: Alignment Incomplete

    GLOBAL_PATH_CONTINUATION --> PATH_FOLLOWING: Resumed Standard Path Tracking
    GLOBAL_PATH_CONTINUATION --> GOAL_REACHED: Goal Within Reach

    SAFE_STOP --> RECOVERY_CANDIDATE_GENERATION: Obstacle Cleared
    SAFE_STOP --> FAILURE_OR_REPLANNING: Timeout Reached

    FAILURE_OR_REPLANNING --> GLOBAL_PLANNING: Global Replanning Triggered
    FAILURE_OR_REPLANNING --> [*]: Unrecoverable Failure

    GOAL_REACHED --> [*]: Mission Completed
```

### 1.1 Detailed State Definitions and Trigger Conditions

1. **`INITIALIZATION`**:
   * *Entry Condition:* System power-up or scenario reset.
   * *Actions:* Load environment grid, rover physical constants ($v_{max}, \omega_{max}, a_{max}, \alpha_{max}, R_r$), initialize Kalman filters.
   * *Exit Condition:* Source $S$, destination $G$, and map bounds verified valid and free of static overlap.

2. **`GLOBAL_PLANNING`**:
   * *Actions:* Execute $A^*$ search over 8-connected grid; apply line-of-sight waypoint pruning; parameterize path with cumulative arc-length distances $s_i$.
   * *Exit Condition:* Collision-free path $P = \{p_0, \dots, p_n\}$ constructed $\to$ `PATH_FOLLOWING`. If no route exists $\to$ `FAILURE_OR_REPLANNING`.

3. **`PATH_FOLLOWING`**:
   * *Actions:* Pure pursuit tracking along $P$; compute cross-track deviation $d_\perp(t)$ and path progress $s(t)$.
   * *Exit Condition:* Obstacle detected within sensor range $R_{sense} \to$ `OBSTACLE_DETECTION`. Goal distance $< d_{goal\_tol} \to$ `GOAL_REACHED`.

4. **`OBSTACLE_DETECTION`**:
   * *Actions:* Associate sensor point clusters with existing tracks or initiate new obstacle track objects.
   * *Exit Condition:* Track objects instantiated $\to$ `OBSTACLE_PREDICTION`.

5. **`OBSTACLE_PREDICTION`**:
   * *Actions:* Execute Kalman filter prediction and measurement updates; propagate state rollout $\hat{\mathbf{x}}_o(t+\tau) = F^m \hat{\mathbf{x}}_o(t)$ and covariance $\Sigma_o(\tau)$ across horizon $T_h$.
   * *Exit Condition:* Covariance ellipsoids computed $\to$ `RISK_EVALUATION`.

6. **`RISK_EVALUATION`**:
   * *Actions:* Check distance between rover forward trajectory and obstacle predicted envelopes $R_{safe}(\tau)$.
   * *Exit Condition:* If minimum clearance $< R_{safe} \to$ `TEMPORARY_AVOIDANCE`. Otherwise, if path remains safe $\to$ `PATH_FOLLOWING`.

7. **`TEMPORARY_AVOIDANCE`**:
   * *Actions:* Dynamic Window Approach samples allowable $(v, \omega)$; prioritizes dynamic obstacle clearance while biasing motion generally toward the goal hemisphere.
   * *Exit Condition:* Rover cross-track distance $d_\perp > \delta_{dev} \to$ `DEVIATION_TRACKING`. If zero allowable velocities exist $\to$ `SAFE_STOP`.

8. **`DEVIATION_TRACKING`**:
   * *Actions:* Record departure path progress $s_{dep} = s(t_{dep})$ and departure coordinate $p_{dep}$; log deviation trajectory trail.
   * *Exit Condition:* If obstacle has passed and clearance is restored ($d_{obs} > R_{clear}$) $\to$ `RECOVERY_CANDIDATE_GENERATION`. If obstacle still threatens $\to$ `TEMPORARY_AVOIDANCE`.

9. **`RECOVERY_CANDIDATE_GENERATION`**:
   * *Actions:* Discretize the remaining global path $P_{rem} = \{p_k \in P \mid s(p_k) \in [s_{dep} + \delta s_{min}, s_{dep} + D_{search}]\}$.
   * *Exit Condition:* Candidate set $\{p_k\}_{k=1}^M$ populated $\to$ `RECOVERY_FEASIBILITY_CHECK`.

10. **`RECOVERY_FEASIBILITY_CHECK`**:
    * *Actions:* Filter $\{p_k\}$ against:
      1. Progress check: $s(p_k) > s_{dep}$.
      2. Turning check: $|\Delta \theta_k| \le \theta_{max\_turn}$.
      3. Static collision check along transition arc.
      4. Dynamic collision check against predicted obstacle positions at estimated arrival time $\tau_k$.
    * *Exit Condition:* If feasible set $\mathcal{K}_{feas} \neq \emptyset \to$ `RECOVERY_TARGET_SELECTION`. If $\mathcal{K}_{feas} = \emptyset \to$ `SAFE_STOP`.

11. **`RECOVERY_TARGET_SELECTION`**:
    * *Actions:* Compute normalized objective $J(p_k) = w_d D + w_r R + w_u U + w_p P + w_s S$. Apply hysteresis gap $\Delta J_{hysteresis}$ and commitment dwell time $\tau_{commit}$. Commit to winning candidate $p^*$.
    * *Exit Condition:* Target $p^*$ assigned $\to$ `RECOVERY_EXECUTION`.

12. **`RECOVERY_EXECUTION`**:
    * *Actions:* Steer rover toward $p^*$ using kinematically constrained local planner. Continuously monitor for secondary obstacles.
    * *Exit Condition:* Rover distance to $p^* < d_{rejoin\_tol} \to$ `RECOVERY_VERIFICATION`. Secondary obstacle intercepts trajectory $\to$ `TEMPORARY_AVOIDANCE` (Repeated Interference).

13. **`RECOVERY_VERIFICATION`**:
    * *Actions:* Verify:
      1. Spatial proximity: $d_\perp \le d_{rejoin\_tol}$.
      2. Heading alignment: $|\theta_r - \theta_{path}| \le \Delta \theta_{tol}$.
      3. Forward progress: $s(t) \ge s(p^*) - \epsilon$.
    * *Exit Condition:* If all three checks pass $\to$ `GLOBAL_PATH_CONTINUATION`. Otherwise $\to$ `RECOVERY_EXECUTION`.

14. **`GLOBAL_PATH_CONTINUATION`**:
    * *Actions:* Reset departure telemetry; re-anchor pure pursuit tracker to the remaining path starting at $p^*$.
    * *Exit Condition:* Resumed nominal motion $\to$ `PATH_FOLLOWING`.

15. **`GOAL_REACHED`**:
    * *Actions:* Apply deceleration profile to stop rover at $G$; log final trajectory metrics and mission duration.

16. **`SAFE_STOP`**:
    * *Actions:* Command linear velocity $v=0, \omega=0$; activate waiting timer.
    * *Exit Condition:* Obstacle moves away and feasible recovery candidate appears $\to$ `RECOVERY_CANDIDATE_GENERATION`. Wait timeout exceeded $\to$ `FAILURE_OR_REPLANNING`.

17. **`FAILURE_OR_REPLANNING`**:
    * *Actions:* Assess whether a new global route can be computed from the current rover pose $q(t)$ to $G$.
    * *Exit Condition:* If global replan succeeds $\to$ `GLOBAL_PLANNING`. If unrecoverable $\to$ abort mission.

---

## 2. Core Algorithm Pseudocode

### 2.1 Multi-Candidate Progress-Aware Recovery Algorithm
```python
def select_recovery_candidate(rover_pose, s_dep, path, obstacles, tracker, active_target, t_commit):
    # 1. Generate forward candidates along path
    candidates = []
    for waypoint in path:
        s_w = path.get_arc_length(waypoint)
        if s_w > s_dep + DELTA_S_MIN and s_w <= s_dep + MAX_SEARCH_DIST:
            candidates.append((waypoint, s_w))
            
    feasible_candidates = []
    
    # 2. Hard feasibility filtering
    for (wp, s_w) in candidates:
        # Distance and heading
        dist = euclidean_distance(rover_pose.position, wp)
        req_heading = atan2(wp.y - rover_pose.y, wp.x - rover_pose.x)
        heading_err = abs(wrap_to_pi(req_heading - rover_pose.theta))
        
        if heading_err > MAX_ALLOWABLE_TURN:
            continue
            
        # Static collision check along transition arc
        if not check_static_line_clearance(rover_pose.position, wp, ROVER_RADIUS + MARGIN):
            continue
            
        # Dynamic arrival time estimation
        tau_arr = dist / NOMINAL_RECOVERY_SPEED
        
        # Dynamic clearance check
        dynamic_safe = True
        max_uncertainty = 0.0
        max_risk = 0.0
        
        for obs in obstacles:
            pred_state, cov = tracker.predict_at_tau(obs.id, tau_arr)
            sigma_u = sqrt(max_eigenvalue(cov[:2, :2]))
            reliability = tracker.get_reliability(obs.id)
            
            r_safe = ROVER_RADIUS + obs.radius + MARGIN + (GAMMA * sigma_u / reliability)
            d_obs = euclidean_distance(wp, pred_state.position)
            
            if d_obs < r_safe:
                dynamic_safe = False
                break
                
            risk = exp(-((d_obs - r_safe)**2) / (2 * SIGMA_RISK**2))
            max_risk = max(max_risk, risk)
            max_uncertainty = max(max_uncertainty, sigma_u)
            
        if dynamic_safe:
            feasible_candidates.append({
                'waypoint': wp,
                's': s_w,
                'dist': dist,
                'risk': max_risk,
                'uncertainty': max_uncertainty
            })
            
    if not feasible_candidates:
        return None, "NO_FEASIBLE_CANDIDATE"
        
    # 3. Multi-objective scoring
    scored_candidates = []
    for cand in feasible_candidates:
        norm_d = cand['dist'] / MAX_SEARCH_DIST
        norm_r = cand['risk']
        norm_u = min(1.0, cand['uncertainty'] / MAX_UNCERTAINTY_BOUND)
        norm_p = 1.0 - (cand['s'] - s_dep) / (path.total_length - s_dep)
        norm_s = 0.0 if (active_target and cand['waypoint'] == active_target) else 1.0
        
        j_cost = (W_D * norm_d + 
                  W_R * norm_r + 
                  W_U * norm_u + 
                  W_P * norm_p + 
                  W_S * norm_s)
                  
        cand['cost'] = j_cost
        scored_candidates.append(cand)
        
    scored_candidates.sort(key=lambda c: c['cost'])
    best_candidate = scored_candidates[0]
    
    # 4. Stability hysteresis evaluation
    if active_target is not None:
        # Find active target cost if still feasible
        active_cand = next((c for c in scored_candidates if c['waypoint'] == active_target), None)
        if active_cand is not None:
            time_since_commit = get_sim_time() - t_commit
            if time_since_commit < MIN_COMMIT_DURATION:
                return active_target, "COMMITTED_DWELL"
            if best_candidate['cost'] > active_cand['cost'] - HYSTERESIS_THRESHOLD:
                return active_target, "HYSTERESIS_MAINTAINED"
                
    return best_candidate['waypoint'], "OPTIMAL_SELECTED"
```
