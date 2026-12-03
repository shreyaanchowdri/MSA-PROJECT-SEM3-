# Comprehensive Academic Reference List

This document catalogues all foundational, classic, and recent peer-reviewed research papers informing the mathematical modeling, prediction, trajectory planning, and path recovery systems of the autonomous rover navigation project. All references have been verified against publisher registries, DOIs, and original proceedings.

---

## 1. Primary References and Bibliographic Details

### [REF-01] The Dynamic Window Approach to Collision Avoidance
* **Authors:** Dieter Fox, Wolfram Burgard, Sebastian Thrun
* **Year:** 1997
* **Publication:** *IEEE Robotics & Automation Magazine*, Volume 4, Issue 1, pp. 23–33
* **DOI:** [10.1109/100.580977](https://doi.org/10.1109/100.580977)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Introduces the Dynamic Window Approach (DWA) for mobile robots operating at high speeds in dynamic environments. Safely considers kinematic constraints (linear and angular acceleration limits) by searching directly within the allowable velocity space $(v, \omega)$. Trajectories are evaluated over target heading alignment, clearance to nearest obstacle, and forward velocity.
* **Limitations:** Reactive local approach with short lookahead horizon; prone to local minima in complex traps; does not maintain global path context or multi-point recovery.

### [REF-02] Real-Time Obstacle Avoidance for Manipulators and Mobile Robots
* **Authors:** Oussama Khatib
* **Year:** 1986
* **Publication:** *The International Journal of Robotics Research*, Volume 5, Issue 1, pp. 90–98
* **DOI:** [10.1177/027836498600500106](https://doi.org/10.1177/027836498600500106)
* **Publisher:** SAGE Publications
* **Abstract / Core Contribution:** Establishes the Artificial Potential Field (APF) paradigm where robots move under virtual attractive forces toward goals and repulsive potential fields surrounding obstacles.
* **Limitations:** Susceptible to local minima (saddle points, dead ends); oscillations in narrow corridors; fails when dynamic obstacles move faster than gradient descent convergence.

### [REF-03] The Vector Field Histogram - Fast Obstacle Avoidance for Mobile Robots
* **Authors:** Johann Borenstein, Yoram Koren
* **Year:** 1991
* **Publication:** *IEEE Transactions on Robotics and Automation*, Volume 7, Issue 3, pp. 278–288
* **DOI:** [10.1109/70.88137](https://doi.org/10.1109/70.88137)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Proposes the Vector Field Histogram (VFH) algorithm to overcome APF local minimum traps by building a two-stage data-reduction polar histogram of obstacle polar densities, selecting low-density sectors aligned with target headings.
* **Limitations:** Kinematic and dynamic deceleration constraints not fully integrated into sector selection; purely local; no concept of resuming interrupted global missions.

### [REF-04] Efficient Trajectory Optimization Using a Sparse Model
* **Authors:** Christoph Rösmann, Frank Hoffmann, Torsten Bertram
* **Year:** 2013
* **Publication:** *2013 European Conference on Mobile Robots (ECMR)*, pp. 138–143
* **DOI:** [10.1109/ECMR.2013.6698833](https://doi.org/10.1109/ECMR.2013.6698833)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Introduces the Timed Elastic Band (TEB) approach, explicitly deforming initial discrete paths by adding temporal differences $\Delta T_i$ between consecutive poses. Formulates multi-objective non-linear optimization for non-holonomic mobile robots subjected to velocity, acceleration, and clearance constraints.
* **Limitations:** Solving non-linear optimization in real time can suffer from local minima and high computational burden when large numbers of dynamic obstacles are tracked.

### [REF-05] Integrated Online Trajectory Planning and Optimization in Distinctive Topologies
* **Authors:** Christoph Rösmann, Frank Hoffmann, Torsten Bertram
* **Year:** 2017
* **Publication:** *Robotics and Autonomous Systems*, Volume 88, pp. 158–173
* **DOI:** [10.1016/j.robot.2016.11.007](https://doi.org/10.1016/j.robot.2016.11.007)
* **Publisher:** Elsevier
* **Abstract / Core Contribution:** Extends TEB by exploring distinct homotopy classes (trajectories navigating on opposite sides of obstacles) in parallel, selecting the globally optimal homotopy candidate while maintaining kinematic constraints.
* **Limitations:** Assumes obstacle motions are known or quasi-static within the local optimization horizon; lacks explicit long-range global path rejoining and target commitment hysteresis.

### [REF-06] Dynamic Obstacle Avoidance in Uncertain Environment Combining PVOs and Occupancy Grid
* **Authors:** Chiara Fulgenzi, Anne Spalanzani, Christian Laugier
* **Year:** 2007
* **Publication:** *Proceedings of the 2007 IEEE International Conference on Robotics and Automation (ICRA)*, pp. 1610–1616
* **DOI:** [10.1109/ROBOT.2007.363554](https://doi.org/10.1109/ROBOT.2007.363554)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Integrates Probabilistic Velocity Obstacles (PVO) with Bayesian Occupancy Filters (BOF) to plan safe trajectories among dynamic obstacles under perception and velocity estimation uncertainty.
* **Limitations:** Focuses strictly on short-term reactive collision avoidance; does not address how the robot returns to an interrupted global reference route after evading moving obstacles.

### [REF-07] Reciprocal Velocity Obstacles for Real-Time Multi-Agent Navigation
* **Authors:** Jur van den Berg, Ming C. Lin, Dinesh Manocha
* **Year:** 2008
* **Publication:** *2008 IEEE International Conference on Robotics and Automation (ICRA)*, pp. 1928–1935
* **DOI:** [10.1109/ROBOT.2008.4543489](https://doi.org/10.1109/ROBOT.2008.4543489)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Introduces Reciprocal Velocity Obstacles (RVO) to resolve the oscillation phenomenon typical in standard Velocity Obstacles (VO) when interacting agents reciprocally avoid each other.
* **Limitations:** Assumes mutual reciprocity from dynamic agents; ignores robot mission path rejoining and predictive uncertainty growth over long time horizons.

### [REF-08] Dynamic Path Planning for Forklift AGV Based on Smoothing A* and Improved DWA Hybrid Algorithm
* **Authors:** Bin Wu, Xiaonan Chi, Congcong Zhao, Wei Zhang, Yi Lu, Di Jiang
* **Year:** 2022
* **Publication:** *Sensors*, Volume 22, Issue 18, Article 7079
* **DOI:** [10.3390/s22187079](https://doi.org/10.3390/s22187079)
* **Publisher:** MDPI
* **Abstract / Core Contribution:** Combines an improved A* algorithm (with redundant node pruning and continuous cubic-spline smoothing) with an enhanced DWA. Implements a lookahead switching strategy to return to the global path once dynamic obstacles pass.
* **Limitations:** Rejoining point selection uses fixed lookahead indices without formal optimization of recovery cost vs. progress vs. uncertainty; does not handle repeated dynamic obstacle interference during recovery.

### [REF-09] An Automated Guided Vehicle Path Planning Algorithm Based on Improved A* and Dynamic Window Approach Fusion
* **Authors:** Tao Guo, Yunquan Sun, Yong Liu, Li Liu, Jing Lu
* **Year:** 2023
* **Publication:** *Applied Sciences*, Volume 13, Issue 18, Article 10326
* **DOI:** [10.3390/app131810326](https://doi.org/10.3390/app131810326)
* **Publisher:** MDPI
* **Abstract / Core Contribution:** Proposes an A*-DWA fusion framework utilizing adaptive weight evaluation functions and dynamic window boundaries. When a moving obstacle is detected, DWA navigates locally, then hands control back to A* path tracking.
* **Limitations:** Does not incorporate Kalman filter predictive uncertainty; target switching can chatter if obstacle hovers near path; recovery candidate feasibility is not verified against future obstacle motion.

### [REF-10] Dynamic Path Planning for Mobile Robots by Integrating Improved Sparrow Search Algorithm and Dynamic Window Approach
* **Authors:** Junting Hou, Wensong Jiang, Zai Luo, Li Yang, Xiaofeng Hu, Bin Guo
* **Year:** 2024
* **Publication:** *Actuators*, Volume 13, Issue 1, Article 24
* **DOI:** [10.3390/act13010024](https://doi.org/10.3390/act13010024)
* **Publisher:** MDPI
* **Abstract / Core Contribution:** Proposes an improved Sparrow Search Algorithm (ISSA) for global trajectory generation coupled with an adaptive DWA for dynamic environments. Dynamically weights the heading angle, distance to obstacles, and speed evaluation.
* **Limitations:** Heuristic swarm-based global planner; recovery behavior simply re-tracks the closest waypoint after deviation, causing retrograde motion if the rover was pushed backwards.

### [REF-11] Context-Aware Timewise VAEs for Real-Time Vehicle Trajectory Prediction
* **Authors:** Y. Hu, W. Zhan, M. Tomizuka
* **Year:** 2023
* **Publication:** *IEEE Robotics and Automation Letters*, Volume 8, Issue 8, pp. 4930–4937
* **DOI:** [10.1109/LRA.2023.3295990](https://doi.org/10.1109/LRA.2023.3295990)
* **Publisher:** IEEE
* **Abstract / Core Contribution:** Employs probabilistic timewise variational autoencoders to forecast multimodal dynamic agent trajectories with explicit predictive distributions and confidence intervals in real-time robotics applications.
* **Limitations:** Requires offline neural training on domain-specific driving datasets; high model complexity compared to onboard analytical estimators for small mobile rovers.

### [REF-12] Obstacle Avoidance and Path Planning Methods for Autonomous Navigation of Mobile Robot: A Systematic Review
* **Authors:** M. A. A. Sani, N. A. M. Subha, M. F. M. Romlay, S. M. Said
* **Year:** 2024
* **Publication:** *Sensors*, Volume 24, Issue 11, Article 3573
* **DOI:** [10.3390/s24113573](https://doi.org/10.3390/s24113573)
* **Publisher:** MDPI
* **Abstract / Core Contribution:** Synthesizes contemporary methodologies in mobile robot path planning across global algorithms (A*, Dijkstra, RRT*), reactive local planners (DWA, APF), and hybrid methods. Identifies path resumption, chattering near decision boundaries, and dynamic obstacle uncertainty as persistent challenges in current robotic systems.
