# Project Limitations and Assumptions

---

## 1. Explicit Academic Disclosures

In accordance with rigorous scientific standards and the explicit instructions of this research protocol, the following theoretical, computational, and practical limitations are disclosed:

### 1. Planar 2D Simulation Environment
The simulation environment is strictly two-dimensional ($X-Y$ plane). It does not model:
* 3D spatial terrain topography (elevation changes, slopes, hills, or ruts).
* Vehicle 3D roll, pitch, and suspension dynamics.
* Terrestrial wheel-soil interaction mechanics (Bekker terramechanics, wheel slip ratios, sinkage).
* 3D LiDAR point cloud clustering, occlusion, or vertical obstacle cross-sections.

### 2. Absence of Physical Hardware Validation
The quantitative results, trajectory logs, and performance metrics reported in this project were generated entirely through high-fidelity mathematical simulation in Python. The system has **not been validated on physical robotic hardware** (e.g., TurtleBot, Clearpath Jackal, or custom planetary rover chassis) in a physical laboratory or field test environment. Transfer to physical hardware would introduce hardware-in-the-loop latency, sensor calibration drift, uneven motor torque responses, and wireless communication dropouts.

### 3. Linear Kinematic and Obstacle Prediction Assumptions
* The dynamic obstacle tracker implements a 4-state discrete Linear Kalman Filter (LKF) operating under piecewise constant velocity assumptions. While effective for pedestrians and industrial automated guided vehicles (AGVs) over short horizons ($\tau \le 4\ \mathrm{s}$), highly agile or non-linear target maneuvers (such as erratic swerves or abrupt stops) induce transient prediction errors until the innovation residual stabilizes.
* Advanced non-linear estimators (such as Extended Kalman Filters, Unscented Kalman Filters, or interacting multiple model [IMM] filters) would offer superior non-linear tracking at the cost of higher onboard computational burden.

### 4. Known Static Map Availability
The deliberative global planning phase ($A^*$) assumes that static obstacles (walls, fixed machinery, boundaries) are known *a priori* or pre-mapped via simultaneous localization and mapping (SLAM). If the static topology of the environment undergoes massive restructuring during mission execution (e.g., collapsed passageways), full global replanning remains necessary.

### 5. Sensor Perception Model
Sensor observations are modeled as 2D spatial coordinates with additive Gaussian noise $\mathcal{N}(0, \sigma^2)$ subject to a radial cutoff ($R_{sense} = 8.0\ \mathrm{m}$). Sensor occlusion (where a foreground obstacle temporarily conceals a background obstacle) and false-positive clutter detections are not explicitly modeled in the perception pipeline.

---

## 2. Directions for Future Research

1. **Hardware-in-the-Loop (HIL) Deployment:** Porting the core simulation and recovery modules to ROS 2 (Humble/Iron) as a custom `Nav2` recovery behavior plugin for validation on physical differential-drive AMRs.
2. **Terrain-Aware Kinodynamics:** Incorporating digital elevation models (DEM), slope stability criteria, and surface friction coefficients into candidate reachability checks for planetary exploration rovers.
3. **Multimodal Trajectory Forecasting:** Integrating neural intention predictors (e.g., Trajectron++ or lightweight Variational Autoencoders) to forecast non-linear human pedestrian paths in shared industrial workspaces.
