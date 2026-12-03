# Rigorous Mathematical Modeling of the Rover Navigation, Prediction, and Path Recovery System

---

## 1. Notation and Coordinate System

All coordinates are defined in a continuous 2D Cartesian inertial reference frame $\mathcal{F}_W = \{O, X_W, Y_W\}$, where:
* The rover's pose at time $t$ is denoted by $\mathbf{q}(t) = [x_r(t), y_r(t), \theta_r(t)]^T \in \mathbb{R}^2 \times [-\pi, \pi)$.
* Dynamic obstacles $o \in \{1, \dots, N_{obs}\}$ have positions $\mathbf{p}_o(t) = [x_o(t), y_o(t)]^T \in \mathbb{R}^2$ and velocities $\mathbf{v}_o(t) = [\dot{x}_o(t), \dot{y}_o(t)]^T \in \mathbb{R}^2$.
* The environment boundary is $\Omega = [0, X_{max}] \times [0, Y_{max}] \subset \mathbb{R}^2$.

---

## 2. Rover Kinematics and Actuation Constraints

### 2.1 Unicycle Kinematic Model
The rover is modeled as a non-holonomic unicycle robot operating under rolling without slipping constraints:
$$\begin{aligned}
\dot{x}_r(t) &= v(t) \cos(\theta_r(t)) \\
\dot{y}_r(t) &= v(t) \sin(\theta_r(t)) \\
\dot{\theta}_r(t) &= \omega(t)
\end{aligned}$$
where:
* $v(t) \in [v_{min}, v_{max}]$ is the forward linear velocity ($\mathrm{m/s}$).
* $\omega(t) \in [-\omega_{max}, \omega_{max}]$ is the angular velocity ($\mathrm{rad/s}$).

### 2.2 Dynamic and Acceleration Limits
The physical limits of the rover actuators impose acceleration bounds:
$$\begin{aligned}
a_{min} \le &\dot{v}(t) \le a_{max} \quad (\mathrm{m/s^2}) \\
-\alpha_{max} \le &\dot{\omega}(t) \le \alpha_{max} \quad (\mathrm{rad/s^2})
\end{aligned}$$

### 2.3 Numerical Integration Scheme
For continuous time-step $\Delta t$, state propagation is performed via fourth-order Runge-Kutta (RK4) or second-order predictor-corrector Euler integration:
$$\begin{aligned}
x_r(t + \Delta t) &= x_r(t) + v(t) \cos\left(\theta_r(t) + \frac{\omega(t)\Delta t}{2}\right) \Delta t \\
y_r(t + \Delta t) &= y_r(t) + v(t) \sin\left(\theta_r(t) + \frac{\omega(t)\Delta t}{2}\right) \Delta t \\
\theta_r(t + \Delta t) &= \mathrm{wrap\_to\_pi}\left(\theta_r(t) + \omega(t)\Delta t\right)
\end{aligned}$$
where $\mathrm{wrap\_to\_pi}(\theta) = (\theta + \pi \pmod{2\pi}) - \pi$.

---

## 3. Global Path Representation and Arc-Length Tracking

### 3.1 Path Definition
The global path $P$ is an ordered sequence of $N$ waypoints:
$$P = \{\mathbf{p}_0, \mathbf{p}_1, \dots, \mathbf{p}_{N-1}\}, \quad \mathbf{p}_i = [x_i, y_i]^T \in \Omega \setminus \mathcal{C}_{obs}^{static}$$
with $\mathbf{p}_0 = S = [x_s, y_s]^T$ (source) and $\mathbf{p}_{N-1} = G = [x_g, y_g]^T$ (goal).

### 3.2 Arc-Length Parameterization
Each waypoint $\mathbf{p}_i$ is associated with a cumulative arc-length distance $s_i$:
$$s_0 = 0, \quad s_i = s_{i-1} + \|\mathbf{p}_i - \mathbf{p}_{i-1}\|_2, \quad \forall i \in \{1, \dots, N-1\}$$
The total path length is $L = s_{N-1}$.

### 3.3 Rover Path Progress Projection
At any time $t$, the rover position $\mathbf{p}_r(t) = [x_r(t), y_r(t)]^T$ is orthogonally projected onto the nearest path segment $[\mathbf{p}_{i^*}, \mathbf{p}_{i^*+1}]$:
$$\lambda^* = \frac{(\mathbf{p}_r(t) - \mathbf{p}_{i^*}) \cdot (\mathbf{p}_{i^*+1} - \mathbf{p}_{i^*})}{\|\mathbf{p}_{i^*+1} - \mathbf{p}_{i^*}\|_2^2}, \quad \lambda = \mathrm{clip}(\lambda^*, 0, 1)$$
The current progress along the path is given by:
$$s(t) = s_{i^*} + \lambda \|\mathbf{p}_{i^*+1} - \mathbf{p}_{i^*}\|_2$$
The cross-track deviation distance is:
$$d_{\perp}(t) = \|\mathbf{p}_r(t) - (\mathbf{p}_{i^*} + \lambda (\mathbf{p}_{i^*+1} - \mathbf{p}_{i^*}))\|_2$$

---

## 4. Dynamic Obstacle Kinematics and Movement Models

Obstacles exhibit parametric or piecewise-linear trajectories:

### 4.1 Linear Constant Velocity (LCV)
$$\mathbf{p}_o(t + \tau) = \mathbf{p}_o(t) + \mathbf{v}_o \tau$$

### 4.2 Sinusoidal Motion
$$\begin{aligned}
x_o(t + \tau) &= x_o(t) + v_{ox} \tau \\
y_o(t + \tau) &= y_{base} + A \sin\left(\frac{2\pi}{T_{period}} (t + \tau) + \phi\right)
\end{aligned}$$

### 4.3 Circular / Orbital Motion
$$\begin{aligned}
x_o(t + \tau) &= x_c + R_c \cos\left(\omega_c (t + \tau) + \phi_0\right) \\
y_o(t + \tau) &= y_c + R_c \sin\left(\omega_c (t + \tau) + \phi_0\right)
\end{aligned}$$

### 4.4 Piecewise Waypoint Trajectory
$$\mathbf{p}_o(t + \tau) = \mathbf{w}_j + \mu_j (\mathbf{w}_{j+1} - \mathbf{w}_j)$$
interpolated continuously along user-specified or scenario-defined waypoints $\{\mathbf{w}_1, \dots, \mathbf{w}_m\}$.

---

## 5. Obstacle State Estimation and Kalman Filtering

The tracker maintains a discrete-time linear Kalman filter for each observed dynamic obstacle.

### 5.1 State-Space Representation
The state vector $\mathbf{x}_o(t) \in \mathbb{R}^4$ comprises position and Cartesian velocities:
$$\mathbf{x}_o(t) = [x_o(t), y_o(t), \dot{x}_o(t), \dot{y}_o(t)]^T$$
The discrete-time state transition matrix $F$ and process noise covariance $Q$:
$$F = \begin{bmatrix} 1 & 0 & \Delta t & 0 \\ 0 & 1 & 0 & \Delta t \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}, \quad Q = q_{noise} \begin{bmatrix} \frac{\Delta t^3}{3} & 0 & \frac{\Delta t^2}{2} & 0 \\ 0 & \frac{\Delta t^3}{3} & 0 & \frac{\Delta t^2}{2} \\ \frac{\Delta t^2}{2} & 0 & \Delta t & 0 \\ 0 & \frac{\Delta t^2}{2} & 0 & \Delta t \end{bmatrix}$$

### 5.2 Measurement Model
Position measurements $\mathbf{z}(t) = [z_x, z_y]^T$ are acquired via sensor observations:
$$\mathbf{z}(t) = H \mathbf{x}_o(t) + \mathbf{r}(t), \quad H = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \end{bmatrix}, \quad R_m = \begin{bmatrix} \sigma_{pos}^2 & 0 \\ 0 & \sigma_{pos}^2 \end{bmatrix}$$

### 5.3 Kalman Predict-Update Equations
$$\begin{aligned}
\hat{\mathbf{x}}_{k|k-1} &= F \hat{\mathbf{x}}_{k-1|k-1} \\
P_{k|k-1} &= F P_{k-1|k-1} F^T + Q \\
K_k &= P_{k|k-1} H^T \left(H P_{k|k-1} H^T + R_m\right)^{-1} \\
\hat{\mathbf{x}}_{k|k} &= \hat{\mathbf{x}}_{k|k-1} + K_k \left(\mathbf{z}_k - H \hat{\mathbf{x}}_{k|k-1}\right) \\
P_{k|k} &= (I - K_k H) P_{k|k-1}
\end{aligned}$$

---

## 6. Time-Growing Predictive Uncertainty and Reliability

### 6.1 Prediction Propagation over Lookahead Horizon $\tau$
When forecasting the obstacle state $\tau = m \Delta t$ seconds into the future:
$$\hat{\mathbf{x}}_o(t + \tau) = F^m \hat{\mathbf{x}}_o(t)$$
The state error covariance matrix grows monotonically:
$$\Sigma_o(\tau) = F^m P_{k|k} (F^m)^T + \sum_{j=0}^{m-1} F^j Q (F^j)^T$$
The position block submatrix is $\Sigma_{pos}(\tau) \in \mathbb{R}^{2 \times 2}$. The maximum positional uncertainty radius is given by the principal eigenvalue:
$$\sigma_{max}(\tau) = \sqrt{\lambda_{max}(\Sigma_{pos}(\tau))}$$

### 6.2 Empirical Prediction Error and Reliability Metric
The observation residual between actual observed position $\mathbf{z}_t$ and prior one-step prediction $\hat{\mathbf{z}}_{t|t-1}$ is:
$$e_t = \|\mathbf{z}_t - H \hat{\mathbf{x}}_{t|t-1}\|_2$$
A sliding window of length $W$ computes the moving average error:
$$\bar{e}(t) = \frac{1}{W} \sum_{i=0}^{W-1} e_{t - i}$$
The **Predictive Reliability Coefficient** $\Lambda(t) \in (0, 1]$ is:
$$\Lambda(t) = \exp\left(-\frac{\bar{e}(t)}{\sigma_{ref}}\right)$$
where $\sigma_{ref} > 0$ is the nominal sensor noise tolerance. When an obstacle maneuvers unexpectedly, $\bar{e}(t)$ rises, causing $\Lambda(t) \to 0$, which mandates an adaptive enlargement of safety boundaries.

---

## 7. Dynamic Safety Boundaries and Collision Checking

### 7.1 Time-Dependent Adaptive Safety Radius
At forecast time $\tau$, the safe clearance distance $R_{safe}(\tau)$ accounts for the rover radius $R_r$, obstacle physical radius $R_o$, nominal margin $d_m$, and the uncertainty-scaled expansion:
$$R_{safe}(\tau) = R_r + R_o + d_m + \frac{\gamma \cdot \sigma_{max}(\tau)}{\Lambda(t)}$$
where $\gamma > 0$ is a risk-aversion parameter (typically set to $2.0$ or $3.0$ corresponding to a $95.4\%$ or $99.7\%$ Gaussian confidence interval).

### 7.2 Trajectory Collision Metric
Given a projected rover trajectory $\Gamma_r(\tau)$ and predicted obstacle position $\hat{\mathbf{p}}_o(t + \tau)$:
$$d_{min}(\Gamma_r, o) = \min_{\tau \in [0, T_h]} \|\Gamma_r(\tau) - \hat{\mathbf{p}}_o(t + \tau)\|_2$$
A trajectory is deemed **collision-free** if:
$$d_{min}(\Gamma_r, o) \ge R_{safe}(\tau^*), \quad \forall o \in \{1, \dots, N_{obs}\}$$
where $\tau^*$ is the epoch of closest approach.

---

## 8. Progress- and Uncertainty-Aware Recovery Formulation

When the rover leaves the global route at departure progress $s_{dep}$, it enters the recovery generation phase.

### 8.1 Candidate Rejoining Point Generation
The candidate generator samples $M$ points $\{p_k\}_{k=1}^M \subset P$ along the remaining global path:
$$s(p_k) \in [s_{dep} + \delta s_{min}, s_{dep} + D_{search}]$$
with uniform or curvature-adaptive spacing $\Delta s$.

### 8.2 Candidate Hard Feasibility Filters
A candidate $p_k$ is accepted into the eligible set $\mathcal{K}_{feas}$ if and only if it satisfies four simultaneous hard constraints:
1. **Positive Path Progress:**
   $$s(p_k) > s_{dep} + \epsilon_{progress}, \quad \epsilon_{progress} > 0$$
   *(Guarantees rejection of backward travel).*
2. **Kinematic Turning Reachability:**
   Let $\theta_{req} = \mathrm{atan2}(y_k - y_r, x_k - x_r)$. The initial heading disparity must satisfy:
   $$|\mathrm{wrap\_to\_pi}(\theta_{req} - \theta_r)| \le \theta_{max\_turn}$$
3. **Static Clearance:**
   The straight-line or Dubins transition curve to $p_k$ maintains a clearance $d \ge R_r + d_{margin}$ from all static obstacles.
4. **Dynamic Clearance:**
   The minimum predicted distance to all dynamic obstacles satisfies $d_{min} \ge R_{safe}(\tau_k)$, where $\tau_k = \frac{\|\mathbf{p}_k - \mathbf{p}_r\|_2}{\bar{v}_{rec}}$ is the estimated time of arrival.

### 8.3 Multi-Objective Cost Function
For each $p_k \in \mathcal{K}_{feas}$, the total normalized recovery objective is:
$$J(p_k) = w_d D(p_k) + w_r R(p_k) + w_u U(p_k) + w_p P(p_k) + w_s S(p_k)$$
where the weights satisfy $\sum w_i = 1.0$, with individual components normalized to $[0, 1]$:

1. **Travel Distance Cost $D(p_k)$:**
   $$D(p_k) = \frac{\|\mathbf{p}_k - \mathbf{p}_r(t)\|_2}{D_{search}}$$
2. **Predicted Collision Risk $R(p_k)$:**
   $$R(p_k) = \max_o \exp\left(-\frac{\left(d_{min}(p_k, o) - (R_r + R_o)\right)^2}{2 \sigma_{risk}^2}\right)$$
3. **Predictive Uncertainty Cost $U(p_k)$:**
   $$U(p_k) = \frac{\sigma_{max}(\tau_k)}{\sigma_{upper\_bound}}$$
4. **Lost-Progress Penalty $P(p_k)$:**
   $$P(p_k) = 1.0 - \frac{s(p_k) - s_{dep}}{L - s_{dep}}$$
   *(Heavily penalizes rejoining too close to the departure point when forward points are accessible).*
5. **Stability Switching Penalty $S(p_k)$:**
   $$S(p_k) = \begin{cases} 0, & \text{if } p_k = p^*_{active} \\ 1.0, & \text{if } p_k \neq p^*_{active} \end{cases}$$

### 8.4 Hysteresis and Commitment Rules
To eliminate decision chattering:
* **Hysteresis Deadband:** A newly optimal candidate $p_{new}^*$ replaces the actively committed candidate $p_{active}^*$ only if:
  $$J(p_{new}^*) < J(p_{active}^*) - \Delta J_{hysteresis}$$
* **Commitment Dwell Time:** Discretionary switches are inhibited until a minimum dwell time $\tau_{commit}$ has elapsed since the last target switch, unless $p_{active}^*$ becomes kinematically unreachable or violates dynamic safety.

---

## 9. Handling Repeated Dynamic Interference

If a new obstacle endangers the rover while traversing the recovery trajectory:
1. The collision checker triggers the `REPEATED_INTERFERENCE` interrupt flag if $d_{min} < R_{safe}$.
2. The rover executes a velocity scaling or emergency brake maneuver:
   $$v(t + \Delta t) = \max(0, v(t) - a_{brake} \Delta t)$$
3. The stability manager invalidates $p_{active}^*$ and forces an immediate regeneration of recovery candidates under updated Kalman obstacle positions.
4. If $\mathcal{K}_{feas} = \emptyset$, the rover transitions to `SAFE_STOP` and monitors obstacle clearance before attempting resumption.
