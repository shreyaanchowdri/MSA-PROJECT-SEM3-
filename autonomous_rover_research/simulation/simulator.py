"""
Integrated Autonomous Rover Simulation Orchestrator.
Seamlessly couples kinematics, environment, tracking, prediction, recovery, and FSM.
"""

from typing import Dict, List, Tuple, Any, Optional
import numpy as np
import time
import math

from .environment import Environment
from .rover import Rover, RoverState
from .obstacles import DynamicObstacle
from .state_machine import NavigationStateMachine, NavigationState

from ..planning.global_planner import GlobalPath, AStarPlanner
from ..planning.path_tracker import PathTracker
from ..planning.local_planner import DWALocalPlanner
from ..planning.collision_checker import CollisionChecker

from ..prediction.obstacle_tracker import ObstacleTracker
from ..prediction.motion_predictor import MotionPredictor
from ..prediction.uncertainty_estimator import PredictiveUncertaintyEstimator
from ..prediction.reliability_monitor import PredictionReliabilityMonitor

from ..recovery.deviation_detector import DeviationDetector
from ..recovery.candidate_generator import RecoveryCandidateGenerator, RecoveryCandidate
from ..recovery.feasibility_checker import RecoveryFeasibilityChecker
from ..recovery.recovery_selector import RecoverySelector
from ..recovery.stability_manager import StabilityManager
from ..recovery.recovery_executor import RecoveryExecutor


class Simulator:
    """
    Core simulation orchestrator running headless or interactive step-by-step simulations.
    Supports algorithms M1, M2, M3, and M4.
    """

    def __init__(
        self,
        environment: Environment,
        rover: Rover,
        algorithm_id: str = "M4",
        dt: float = 0.1,
        sensing_radius: float = 8.0,
        goal_tolerance: float = 0.5,
        config: Optional[Dict[str, Any]] = None
    ):
        self.env = environment
        self.rover = rover
        self.algorithm_id = algorithm_id
        self.dt = float(dt)
        self.sensing_radius = float(sensing_radius)
        self.goal_tolerance = max(1.5, float(goal_tolerance))
        self.config = config or {}

        # Sim time
        self.sim_time = 0.0
        self.step_count = 0
        self.is_finished = False
        self.goal_reached = False
        self.collision_occurred = False
        self.emergency_stop_count = 0

        # Subsystems
        self.fsm = NavigationStateMachine(NavigationState.INITIALIZATION)
        self.global_path: Optional[GlobalPath] = None
        self.dynamic_obstacles: List[DynamicObstacle] = []

        # Planning
        self.path_tracker = PathTracker(
            lookahead_distance=self.config.get("planning", {}).get("pure_pursuit_lookahead", 1.5),
            v_desired=self.rover.v_max
        )
        self.local_planner = DWALocalPlanner()
        self.collision_checker = CollisionChecker(rover_radius=self.rover.radius)

        # Prediction
        self.tracker = ObstacleTracker(dt=self.dt)
        self.motion_predictor = MotionPredictor(horizon=4.0, dt_pred=0.2)
        self.uncertainty_estimator = PredictiveUncertaintyEstimator()
        self.reliability_monitor = PredictionReliabilityMonitor()

        # Recovery
        self.deviation_detector = DeviationDetector(
            deviation_threshold=self.config.get("planning", {}).get("deviation_threshold", 0.35)
        )
        self.candidate_generator = RecoveryCandidateGenerator(
            search_distance=self.config.get("recovery", {}).get("search_distance", 24.0),
            min_progress_delta=self.config.get("recovery", {}).get("min_progress_delta", 5.0),
            candidate_spacing=self.config.get("recovery", {}).get("candidate_spacing", 1.0)
        )
        self.feasibility_checker = RecoveryFeasibilityChecker(
            rover_radius=self.rover.radius,
            max_turn_angle=self.config.get("recovery", {}).get("max_turn_angle", 2.35),
            gamma_risk=self.config.get("prediction", {}).get("gamma_risk", 2.0)
        )
        self.recovery_selector = RecoverySelector(
            w_distance=self.config.get("recovery", {}).get("w_distance", 0.25),
            w_risk=self.config.get("recovery", {}).get("w_risk", 0.25),
            w_uncertainty=self.config.get("recovery", {}).get("w_uncertainty", 0.15),
            w_progress=self.config.get("recovery", {}).get("w_progress", 0.25),
            w_switching=self.config.get("recovery", {}).get("w_switching", 0.10),
            max_search_dist=self.config.get("recovery", {}).get("search_distance", 24.0)
        )
        self.stability_manager = StabilityManager(
            hysteresis_delta=self.config.get("recovery", {}).get("hysteresis_delta", 0.08),
            commit_duration=self.config.get("recovery", {}).get("commit_duration", 1.2)
        )
        self.recovery_executor = RecoveryExecutor(
            rejoin_dist_tol=self.config.get("planning", {}).get("rejoin_tolerance", 0.4),
            rejoin_heading_tol=self.config.get("planning", {}).get("heading_tolerance", 0.35)
        )

        # Diagnostics telemetry
        self.all_candidates: List[RecoveryCandidate] = []
        self.active_recovery_candidate: Optional[RecoveryCandidate] = None
        self.min_clearance_observed = float("inf")
        self.last_decision_reason = "INIT"

        # Multi-color trail, deviation episodes, and active A* detour polyline
        self.current_episode_id: int = 0
        self.trail_episodes: List[Tuple[float, float, int]] = [(self.rover.state.x, self.rover.state.y, 0)]
        self.departure_points: List[Tuple[float, float, int]] = []
        self.was_deviated: bool = False
        self.in_active_deviation_episode: bool = False
        self.active_detour_path: Optional[GlobalPath] = None
        self.path_blocked_unsolvable: bool = False
        self.last_detour_plan_time: float = -999.0

        # Progress and stall watchdog
        self.stall_pos: Tuple[float, float] = (self.rover.state.x, self.rover.state.y)
        self.stall_check_time: float = 0.0
        self.zero_speed_timer: float = 0.0
        self.corner_escape_timer: float = 0.0
        self.corner_escape_w: float = 0.0

        # Narrow-corridor yielding & reverse-out evasion state
        self.corridor_evasion_active: bool = False
        self.corridor_phase: Optional[str] = None
        self.corridor_hold_timer: float = 0.0
        self.corridor_sidestep_target: Optional[Tuple[float, float]] = None
        self.corridor_threat_obs_id: Optional[int] = None
        self.rover.v_min = min(self.rover.v_min, -1.5)

    def set_global_path(self, path: GlobalPath) -> None:
        """Sets the global path and transitions to PATH_FOLLOWING."""
        self.global_path = path
        self.fsm.transition_to(
            NavigationState.PATH_FOLLOWING,
            self.sim_time,
            "Global path loaded"
        )

    def add_dynamic_obstacle(self, obs: DynamicObstacle) -> None:
        self.dynamic_obstacles.append(obs)

    def clear_dynamic_obstacles(self) -> None:
        self.dynamic_obstacles.clear()

    def step(self) -> Dict[str, Any]:
        """
        Advances the simulation by one time step dt.
        Returns instantaneous telemetry snapshot.
        """
        if self.is_finished:
            return self.get_telemetry()

        if self.path_blocked_unsolvable:
            self.rover.set_control_command(0.0, 0.0)
            self.rover.state.v = 0.0
            self.rover.state.w = 0.0
            return self.get_telemetry()

        # 0. FIX GOAL ORBITING LOOP: Check dist(rover, goal) <= 1.5m at the VERY TOP of every step
        if self.global_path is not None and len(self.global_path.waypoints) > 0:
            gx, gy = self.global_path.waypoints[-1]
            dist_to_goal = float(np.hypot(gx - self.rover.state.x, gy - self.rover.state.y))
            if dist_to_goal <= 1.5:
                self.goal_reached = True
                self.is_finished = True
                self.fsm.transition_to(
                    NavigationState.GOAL_REACHED,
                    self.sim_time,
                    f"Destination reached cleanly (dist={dist_to_goal:.2f}m <= 1.5m)"
                )
                self.rover.set_control_command(0.0, 0.0)
                self.rover.state.v = 0.0
                self.rover.state.w = 0.0
                self.trail_episodes.append((self.rover.state.x, self.rover.state.y, 0))
                return self.get_telemetry()

        self.sim_time += self.dt
        self.step_count += 1

        # 1. Step dynamic obstacles
        env_bounds = (self.env.width, self.env.height)
        sensed_obstacles = []
        for obs in self.dynamic_obstacles:
            obs.step(self.dt, env_bounds=env_bounds)
            dist_to_rover = float(np.hypot(obs.x - self.rover.state.x, obs.y - self.rover.state.y))
            if dist_to_rover <= self.sensing_radius:
                sensed_obstacles.append((obs.id, obs.x, obs.y))

        # 2. Update prediction trackers and reliability monitor
        if self.algorithm_id in ("M3", "M4"):
            self.tracker.update(sensed_obstacles)
            for obs_id, ox, oy in sensed_obstacles:
                track = self.tracker.get_track(obs_id)
                if track is not None:
                    self.reliability_monitor.update_residual(obs_id, track.last_residual)

        # 3. Check physical collisions (Rover against static/dynamic obstacles)
        min_stat = self.env.get_min_static_clearance(self.rover.state.x, self.rover.state.y) - self.rover.radius
        min_dyn = min((np.hypot(self.rover.state.x - o.x, self.rover.state.y - o.y) - (self.rover.radius + o.radius)
                       for o in self.dynamic_obstacles), default=float("inf"))
        current_clearance = min(min_stat, min_dyn)
        self.min_clearance_observed = min(self.min_clearance_observed, current_clearance)

        if current_clearance <= 0.0:
            self.collision_occurred = True
            self.is_finished = True
            self.fsm.transition_to(
                NavigationState.SAFE_STOP,
                self.sim_time,
                f"COLLISION DETECTED (clearance={current_clearance:.3f}m)"
            )
            self.rover.set_control_command(0.0, 0.0)
            self.rover.step(self.dt)
            return self.get_telemetry()

        # 4. Check goal reached
        if self.global_path is not None:
            gx, gy = self.global_path.waypoints[-1]
            dist_to_goal = float(np.hypot(gx - self.rover.state.x, gy - self.rover.state.y))
            if dist_to_goal <= self.goal_tolerance:
                self.goal_reached = True
                self.is_finished = True
                self.fsm.transition_to(
                    NavigationState.GOAL_REACHED,
                    self.sim_time,
                    f"Destination reached (dist={dist_to_goal:.2f}m)"
                )
                self.rover.set_control_command(0.0, 0.0)
                self.rover.step(self.dt)
                return self.get_telemetry()

        # Track zero-speed stall duration outside goal
        if abs(self.rover.state.v) < 0.15 and not self.goal_reached and self.fsm.current_state != NavigationState.GOAL_REACHED:
            if not (self.corridor_evasion_active and self.corridor_phase == 'HOLD'):
                self.zero_speed_timer += self.dt
            else:
                self.zero_speed_timer = 0.0
        else:
            self.zero_speed_timer = 0.0

        # 5. Execute FSM and Navigation Logic
        self._execute_navigation_cycle()

        # 6. Integrate rover kinematics
        self.rover.step(self.dt)

        # 7. Record multi-color trail point and track departure episodes (Spam Protected)
        is_deviated_now = (
            self.deviation_detector.is_deviated or
            self.fsm.current_state in (NavigationState.TEMPORARY_AVOIDANCE, NavigationState.RECOVERY_EXECUTION) or
            self.active_detour_path is not None
        )

        # Check if rover has cleanly returned to the planned Cyan route
        if (not self.deviation_detector.is_deviated and
                self.active_detour_path is None and
                self.deviation_detector.current_deviation <= 0.40 and
                self.fsm.current_state in (NavigationState.PATH_FOLLOWING, NavigationState.GLOBAL_PATH_CONTINUATION)):
            self.in_active_deviation_episode = False

        # Only increment D# and place badge when transitioning from on-path into a fresh detour episode
        if is_deviated_now and not self.in_active_deviation_episode:
            self.current_episode_id += 1
            self.in_active_deviation_episode = True
            dep_pt = self.deviation_detector.departure_point or (self.rover.state.x, self.rover.state.y)
            self.departure_points.append((
                float(dep_pt[0]),
                float(dep_pt[1]),
                int(self.current_episode_id)
            ))

        if is_deviated_now:
            pt_ep = max(1, self.current_episode_id)
        else:
            pt_ep = 0

        # Memory hygiene: append to trail only if displaced >= 0.05m or episode changed
        should_append = False
        if not self.trail_episodes:
            should_append = True
        else:
            last_x, last_y, last_ep = self.trail_episodes[-1]
            if last_ep != pt_ep or np.hypot(self.rover.state.x - last_x, self.rover.state.y - last_y) >= 0.05:
                should_append = True

        if should_append:
            self.trail_episodes.append((float(self.rover.state.x), float(self.rover.state.y), int(pt_ep)))
            if len(self.trail_episodes) > 10000:
                self.trail_episodes = self.trail_episodes[::2]

        # 8. Progress & Stall Watchdog (moves < 0.5m over 4.0s while not intentionally holding)
        if (self.fsm.current_state not in (NavigationState.GOAL_REACHED, NavigationState.SAFE_STOP) and
                not (self.corridor_evasion_active and self.corridor_phase == 'HOLD')):
            if self.sim_time - self.stall_check_time >= 4.0:
                disp = float(np.hypot(self.rover.state.x - self.stall_pos[0], self.rover.state.y - self.stall_pos[1]))
                if disp < 0.5:
                    # Stall detected! Force A* replan to G
                    self.active_detour_path = None
                    cur_prog = getattr(self.deviation_detector, "current_progress_s", 0.0)
                    self.plan_static_detour(cur_prog)
                self.stall_pos = (self.rover.state.x, self.rover.state.y)
                self.stall_check_time = self.sim_time

        return self.get_telemetry()

    def check_corridor_threat(self) -> Tuple[bool, float, str, Optional[Tuple[float, float]]]:
        """
        Scans both static obstacles and dynamic obstacles (plus predicted trajectories & risk cones)
        within a 7.0m forward corridor along the rover's heading and checks for approaching threats.
        Returns:
            is_blocked: bool
            threat_distance: float
            threat_reason: str
            threat_pos: Optional[Tuple[float, float]]
        """
        rx = self.rover.state.x
        ry = self.rover.state.y
        rtheta = self.rover.state.theta

        # 1. Scan immediate static obstacle proximity in forward heading (up to 2.0m ahead)
        forward_samples = np.linspace(0.4, 2.0, 10)
        lateral_offsets = (-0.50, 0.0, 0.50)
        for s in forward_samples:
            cos_th = math.cos(rtheta)
            sin_th = math.sin(rtheta)
            for lat in lateral_offsets:
                px = rx + s * cos_th - lat * sin_th
                py = ry + s * sin_th + lat * cos_th
                c = self.env.get_min_static_clearance(px, py) - self.rover.radius
                if c < 0.70:
                    return True, float(s), "STATIC_OBSTACLE_BLOCKAGE", (px, py)

        # 2. Scan dynamic obstacles in forward corridor and approaching risk cone (up to 7.0m)
        rvx = self.rover.state.v * math.cos(rtheta)
        rvy = self.rover.state.v * math.sin(rtheta)

        closest_dist = float("inf")
        closest_reason = "CLEAR"
        closest_pos = None
        has_threat = False

        for obs in self.dynamic_obstacles:
            dx = obs.x - rx
            dy = obs.y - ry
            dist = float(np.hypot(dx, dy))
            clr = dist - (self.rover.radius + obs.radius)
            x_loc = dx * math.cos(rtheta) + dy * math.sin(rtheta)
            y_loc = -dx * math.sin(rtheta) + dy * math.cos(rtheta)

            rel_vx = obs.vx - rvx
            rel_vy = obs.vy - rvy
            closing_speed = -(dx * rel_vx + dy * rel_vy) / max(0.01, dist)

            obs_threat = False
            obs_reason = ""

            # 1. Immediate proximity check (any angle around the rover)
            if clr < 1.35 and (closing_speed > -0.05 or clr < 0.90):
                obs_threat = True
                obs_reason = f"DYNAMIC_PROXIMITY_{obs.id}"

            # 2. Flank and rear threats (x_loc <= 0.0)
            elif x_loc <= 0.0:
                if closing_speed > 0.10:
                    ttc = dist / closing_speed
                    if (self.rover.state.v < 0.35 and dist <= 4.0) or (ttc < 2.5 and dist <= 3.5) or (dist <= 2.2):
                        obs_threat = True
                        obs_reason = f"DYNAMIC_REAR_THREAT_{obs.id}"

            # 3. Approach threat check within 6.0m and inside lateral collision corridor
            elif dist <= 6.0 and closing_speed > 0.15 and abs(y_loc) <= (obs.radius + self.rover.radius + 2.0):
                obs_threat = True
                obs_reason = f"DYNAMIC_APPROACH_{obs.id}"

            # 4. Forward corridor check
            elif 0.0 <= x_loc <= 7.0 and abs(y_loc) <= (obs.radius + self.rover.radius + 1.4):
                tca, dca = self.collision_checker.compute_time_to_closest_approach(
                    rx, ry, rvx, rvy, obs.x, obs.y, obs.vx, obs.vy
                )
                if 0.0 <= tca <= 4.0 and dca < (self.rover.radius + obs.radius + 1.4):
                    obs_threat = True
                    obs_reason = f"DYNAMIC_INTERCEPT_{obs.id}"

            # 5. Trajectory prediction risk cone (using Kalman / velocity rollout)
            if not obs_threat:
                for tau in (0.4, 0.9, 1.5, 2.2, 3.2):
                    pred_ox = obs.x + obs.vx * tau
                    pred_oy = obs.y + obs.vy * tau
                    v_proj = max(0.6, self.rover.state.v)
                    pred_rx = rx + v_proj * math.cos(rtheta) * tau
                    pred_ry = ry + v_proj * math.sin(rtheta) * tau
                    u_rad = obs.radius + self.rover.radius + 0.15 * tau + 0.95
                    sep = float(np.hypot(pred_ox - pred_rx, pred_oy - pred_ry))
                    if sep < u_rad and dist <= 7.0:
                        obs_threat = True
                        obs_reason = f"PREDICTED_RISK_{obs.id}"
                        break

            if obs_threat and dist < closest_dist:
                has_threat = True
                closest_dist = dist
                closest_reason = obs_reason
                closest_pos = (obs.x, obs.y)

        if has_threat:
            return True, closest_dist, closest_reason, closest_pos

        return False, float("inf"), "CLEAR", None

    def get_safe_cruise_speed(self) -> float:
        """
        Dynamically regulates rover cruise speed based on dynamic obstacle proximity and density.
        In wide open areas, cruises at full v_max (e.g. 3.0 m/s).
        When entering dense obstacle clusters or approaching moving obstacles,
        smoothly throttles speed so braking distance (v^2 / 2a) remains safely within
        the available clear lookahead distance.
        """
        v_max = float(self.rover.v_max)
        if not self.dynamic_obstacles:
            return v_max

        rx = self.rover.state.x
        ry = self.rover.state.y
        rtheta = self.rover.state.theta
        rvx = self.rover.state.v * math.cos(rtheta)
        rvy = self.rover.state.v * math.sin(rtheta)

        min_threat_dist = float("inf")
        dense_count = 0

        for obs in self.dynamic_obstacles:
            dx = obs.x - rx
            dy = obs.y - ry
            dist = float(np.hypot(dx, dy)) - (self.rover.radius + obs.radius)
            if dist > 10.0:
                continue

            cos_fwd = (dx * math.cos(rtheta) + dy * math.sin(rtheta)) / max(0.01, float(np.hypot(dx, dy)))
            closing = -((dx) * (obs.vx - rvx) + (dy) * (obs.vy - rvy)) / max(0.01, float(np.hypot(dx, dy)))

            # Count dynamic obstacles in vicinity
            if dist < 6.5:
                dense_count += 1

            if cos_fwd > -0.2 or closing > 0.10:
                min_threat_dist = min(min_threat_dist, dist)

        if math.isinf(min_threat_dist):
            return v_max

        # Kinematic safe speed: v = sqrt(2 * a_brake * dist_available)
        safe_dist = max(0.2, min_threat_dist - 1.0)
        v_kinematic = math.sqrt(2.0 * max(0.4, self.rover.a_max) * safe_dist)
        v_safe = min(v_max, max(0.70, v_kinematic))

        # In dense obstacle swarms (2 or more obstacles within 6.5m), cap speed for agility
        if dense_count >= 2:
            v_safe = min(v_safe, 1.15)
        if dense_count >= 4:
            v_safe = min(v_safe, 0.90)

        return float(v_safe)

    def evaluate_open_flank(self, threat_pos: Optional[Tuple[float, float]] = None) -> float:
        """
        Determines whether the left (+w_max) or right (-w_max) flank provides maximum safe clearance
        and remains safely inside the environment boundaries.
        Returns:
            +1.0 for Left Flank, -1.0 for Right Flank
        """
        rx = self.rover.state.x
        ry = self.rover.state.y
        rtheta = self.rover.state.theta

        def get_flank_clearance(angle_offset: float) -> float:
            probe_th = RoverState._wrap_to_pi(rtheta + angle_offset)
            min_clr = float("inf")
            for dist in (0.8, 1.6, 2.6):
                px = rx + dist * math.cos(probe_th)
                py = ry + dist * math.sin(probe_th)
                if px < 1.0 or px > (self.env.width - 1.0) or py < 1.0 or py > (self.env.height - 1.0):
                    return -1.0
                c_stat = self.env.get_min_static_clearance(px, py) - self.rover.radius
                for obs in self.dynamic_obstacles:
                    c_dyn = float(np.hypot(px - obs.x, py - obs.y)) - (self.rover.radius + obs.radius)
                    c_stat = min(c_stat, c_dyn)
                min_clr = min(min_clr, c_stat)
            return min_clr

        clr_left = get_flank_clearance(1.05)
        clr_right = get_flank_clearance(-1.05)

        # Goal direction bias
        goal_pt = self.global_path.waypoints[-1] if self.global_path else (45.0, 45.0)
        th_goal = math.atan2(goal_pt[1] - ry, goal_pt[0] - rx)
        diff_goal = RoverState._wrap_to_pi(th_goal - rtheta)
        if diff_goal > 0:
            clr_left += 0.4
        else:
            clr_right += 0.4

        # Lateral bias from threat position if available
        if threat_pos is not None:
            dx = threat_pos[0] - rx
            dy = threat_pos[1] - ry
            y_loc = -dx * math.sin(rtheta) + dy * math.cos(rtheta)
            if y_loc > 0:  # Threat is on the left -> favor steering right
                clr_right += 0.8
            else:          # Threat is on the right -> favor steering left
                clr_left += 0.8

        return 1.0 if clr_left >= clr_right else -1.0

    def get_recovery_preview_trajectory(self) -> List[Tuple[float, float]]:
        """
        Generates a preview trajectory to p*.
        If an active A* detour polyline is committed, returns its exact waypoints.
        """
        if self.active_detour_path is not None and len(self.active_detour_path.waypoints) > 1:
            return [p for p in self.active_detour_path.waypoints]

        if not self.active_recovery_candidate or not self.deviation_detector.is_deviated:
            return []

        rx = self.rover.state.x
        ry = self.rover.state.y
        rtheta = self.rover.state.theta

        tx = self.active_recovery_candidate.x
        ty = self.active_recovery_candidate.y

        dist = float(np.hypot(tx - rx, ty - ry))
        if dist < 0.2:
            return [(rx, ry), (tx, ty)]

        tangent_scale = min(4.0, dist * 0.45)
        p0 = np.array([rx, ry])
        p3 = np.array([tx, ty])

        t0 = np.array([math.cos(rtheta), math.sin(rtheta)]) * tangent_scale
        target_th = self.active_recovery_candidate.heading if hasattr(self.active_recovery_candidate, 'heading') else math.atan2(ty - ry, tx - rx)
        t3 = np.array([math.cos(target_th), math.sin(target_th)]) * tangent_scale

        p1 = p0 + t0
        p2 = p3 - t3

        curve = []
        for u in np.linspace(0.0, 1.0, 24):
            pt = (1 - u)**3 * p0 + 3 * (1 - u)**2 * u * p1 + 3 * (1 - u) * u**2 * p2 + u**3 * p3
            curve.append((float(pt[0]), float(pt[1])))
        return curve

    def check_static_obstacle_ahead(self) -> Tuple[bool, float, Optional[Tuple[float, float]]]:
        """
        Continuously checks 7.5m ahead along both the rover's heading and upcoming Cyan route
        for static walls/pillars.
        Returns:
            is_blocked: bool
            distance_ahead: float
            block_pt: Optional[Tuple[float, float]]
        """
        if self.global_path is None or not self.env.static_obstacles:
            return False, float("inf"), None

        rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta

        # 1. Check upcoming Cyan path up to 7.5m ahead
        curr_s, _, _, _ = self.global_path.project_pose(rx, ry)
        path_samples = np.linspace(curr_s + 0.3, min(self.global_path.total_length, curr_s + 7.5), 25)
        for s_val in path_samples:
            pt = self.global_path.get_point_at_s(s_val)
            for obs in self.env.static_obstacles:
                if obs.distance_to_point(pt[0], pt[1]) < (self.rover.radius + 0.4):
                    return True, float(s_val - curr_s), (pt[0], pt[1])

        # 2. Check along forward heading cone up to 7.5m ahead
        cos_th = math.cos(rtheta)
        sin_th = math.sin(rtheta)
        heading_samples = np.linspace(0.4, 7.5, 20)
        for dist_fwd in heading_samples:
            for lat in (-0.45, 0.0, 0.45):
                px = rx + dist_fwd * cos_th - lat * sin_th
                py = ry + dist_fwd * sin_th + lat * cos_th
                for obs in self.env.static_obstacles:
                    if obs.distance_to_point(px, py) < (self.rover.radius + 0.4):
                        return True, float(dist_fwd), (px, py)

        return False, float("inf"), None

    def plan_static_detour(self, progress_s: float) -> bool:
        """
        Computes an A* detour polyline around static obstacles.
        Throttled to 0.4s cooldown to guarantee smooth 60 FPS without UI freezing.
        Prioritizes rejoining the earliest clear forward waypoint p* on the Cyan route
        (enforcing s_k >= s_rover + 5.0m, >= 2.2m edge clearance, and >= 5.0m forward runway).
        Routes directly to Goal G only when no valid intermediate rejoin p* exists or near G.
        """
        if self.global_path is None:
            return False

        if (self.sim_time - getattr(self, 'last_detour_plan_time', -999.0)) < 0.4:
            return (self.active_detour_path is not None)
        self.last_detour_plan_time = self.sim_time

        rx, ry = self.rover.state.x, self.rover.state.y
        goal_pt = self.global_path.waypoints[-1]
        dist_to_goal = float(np.hypot(goal_pt[0] - rx, goal_pt[1] - ry))
        dep_s = float(getattr(self.deviation_detector, 'departure_progress_s', progress_s))
        base_s = max(float(progress_s), dep_s)

        # Helper to measure exact static edge clearance (matching CandidateGenerator / Wang et al. 2025)
        def static_edge_clr(px: float, py: float) -> float:
            if not self.env.static_obstacles:
                return float("inf")
            return min((o.distance_to_point(px, py) for o in self.env.static_obstacles), default=float("inf"))

        # Helper to check >= 5.0m clear runway immediately ahead of candidate along Cyan route
        def has_clear_runway(cand_s: float) -> bool:
            if not self.env.static_obstacles:
                return True
            end_run = min(self.global_path.total_length, cand_s + 5.0)
            for s_f in np.linspace(cand_s, end_run, max(5, int((end_run - cand_s) / 0.5) + 1)):
                p_f = self.global_path.get_point_at_s(s_f)
                req_clr = 1.5 if (self.global_path.total_length - s_f) < 0.5 else 2.2
                if static_edge_clr(p_f[0], p_f[1]) < req_clr:
                    return False
            return True

        # 1. Primary candidate: Earliest valid forward rejoin point p* on the initial Cyan route
        # Enforce strictly monotonic forward progress s_k >= s_rover + 5.0m (and rejoin Cyan if >1.0m from Goal)
        start_scan_s = min(self.global_path.total_length, base_s + 5.0)
        if start_scan_s > self.global_path.total_length - 1.5 and dist_to_goal > 1.0 and (self.global_path.total_length - base_s) > 1.5:
            start_scan_s = min(self.global_path.total_length - 1.0, base_s + 1.2)
        clear_pstar = None
        target_s = None

        if dist_to_goal > 1.0 and (self.global_path.total_length - base_s) > 1.5:
            # Skip any immediately blocked segment on Cyan path ahead
            scan_s = start_scan_s
            for s_val in np.arange(scan_s, self.global_path.total_length - 0.8, 0.5):
                pt = self.global_path.get_point_at_s(s_val)
                if static_edge_clr(pt[0], pt[1]) >= 2.2 and has_clear_runway(float(s_val)):
                    clear_pstar = pt
                    target_s = float(s_val)
                    break

        # 2. Fallback candidate: If no intermediate clear p* with 5.0m runway exists (Blind Bottleneck)
        # or rover is within 7.5m of Goal G, target Goal G directly around outer perimeter (Wang et al., 2025)
        if clear_pstar is None:
            c_goal = self.env.get_min_static_clearance(goal_pt[0], goal_pt[1]) - self.rover.radius
            if c_goal >= 0.2:
                clear_pstar = goal_pt
                target_s = self.global_path.total_length
            else:
                best_cand = None
                best_clr = -1.0
                for ang in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                    cand_x = float(np.clip(goal_pt[0] + 2.0 * math.cos(ang), 1.0, self.env.width - 1.0))
                    cand_y = float(np.clip(goal_pt[1] + 2.0 * math.sin(ang), 1.0, self.env.height - 1.0))
                    clr = self.env.get_min_static_clearance(cand_x, cand_y) - self.rover.radius
                    if clr > best_clr:
                        best_clr = clr
                        best_cand = (cand_x, cand_y)
                if best_cand is not None and best_clr >= 0.35:
                    clear_pstar = best_cand
                    target_s = self.global_path.total_length

        if clear_pstar is None:
            return False

        # Plan A* detour to clear_pstar (AStarPlanner tries progressive margins 1.8m -> 1.4m -> 1.0m -> 0.65m)
        planner = AStarPlanner(self.env, rover_radius=self.rover.radius, obstacle_inflation=1.2)
        detour = planner.plan((rx, ry), clear_pstar)

        # If planning to intermediate Cyan point failed, try directly to Goal G as backup
        if detour is None and clear_pstar != goal_pt:
            c_goal = self.env.get_min_static_clearance(goal_pt[0], goal_pt[1]) - self.rover.radius
            if c_goal >= 0.2:
                detour = planner.plan((rx, ry), goal_pt)
                if detour is not None:
                    clear_pstar = goal_pt
                    target_s = self.global_path.total_length

        if detour is None:
            return False

        if detour is not None and len(detour.waypoints) >= 2:
            self.path_blocked_unsolvable = False
            self.active_detour_path = detour
            d_rover = float(np.hypot(clear_pstar[0] - rx, clear_pstar[1] - ry))
            req_th = float(np.arctan2(clear_pstar[1] - ry, clear_pstar[0] - rx))
            self.active_recovery_candidate = RecoveryCandidate(
                index=999,
                position=clear_pstar,
                progress_s=float(target_s),
                heading=self.global_path.get_heading_at_s(target_s),
                dist_to_rover=d_rover,
                heading_diff=abs(RoverState._wrap_to_pi(req_th - self.rover.state.theta)),
                est_arrival_time=d_rover / max(0.5, self.rover.v_max)
            )
            self.active_recovery_candidate.is_feasible = True
            return True

        return False

    def unfreeze_zero_speed_deadlock(self) -> Tuple[float, float]:
        """
        Evaluates forward-hemisphere candidate headings [-75, +75] deg relative to path/goal heading
        to escape a zero-speed deadlock while strictly forbidding retrograde (180-deg backward) turns.
        Selects candidate with maximum clearance (static + dynamic) and forward progress toward goal.
        """
        rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta
        goal_pt = self.global_path.waypoints[-1] if self.global_path and len(self.global_path.waypoints) > 0 else (rx + 5.0, ry + 5.0)
        th_goal = math.atan2(goal_pt[1] - ry, goal_pt[0] - rx)
        if self.active_detour_path is not None:
            det_s, _, _, _ = self.active_detour_path.project_pose(rx, ry)
            ref_heading = self.active_detour_path.get_heading_at_s(det_s)
        elif self.global_path is not None:
            cur_s, _, _, _ = self.global_path.project_pose(rx, ry)
            ref_heading = self.global_path.get_heading_at_s(cur_s)
        else:
            ref_heading = th_goal

        # Evaluate forward-progress fan first; expand to +/-135 deg if needed to escape static corners
        detour_th = None
        if self.active_detour_path is not None:
            _, w_det, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.active_detour_path, v_desired=0.6)
            detour_th = RoverState._wrap_to_pi(rtheta + w_det * 0.5)

        heading_offsets = np.radians([-75.0, -55.0, -35.0, -15.0, 0.0, 15.0, 35.0, 55.0, 75.0, -105.0, 105.0, -135.0, 135.0, 180.0])

        best_score = -float("inf")
        best_cand_th = ref_heading

        for offset in heading_offsets:
            cand_th = RoverState._wrap_to_pi(ref_heading + float(offset))
            score = 0.0
            min_c_along = float("inf")

            for d in (0.7, 1.4, 2.4):
                px = rx + d * math.cos(cand_th)
                py = ry + d * math.sin(cand_th)

                # Boundary check
                margin = 1.0
                if px < margin or px > (self.env.width - margin) or py < margin or py > (self.env.height - margin):
                    min_c_along = min(min_c_along, -1.0)
                    break

                # Static wall check
                c_stat = self.env.get_min_static_clearance(px, py) - self.rover.radius
                min_c_along = min(min_c_along, c_stat)

                # Dynamic obstacle check
                for obs in self.dynamic_obstacles:
                    tau_obs = d / 0.5
                    pox = obs.x + getattr(obs, 'vx', 0.0) * tau_obs
                    poy = obs.y + getattr(obs, 'vy', 0.0) * tau_obs
                    c_dyn = float(np.hypot(px - pox, py - poy)) - (self.rover.radius + obs.radius)
                    min_c_along = min(min_c_along, c_dyn)

            # Continuous scoring
            if min_c_along < 0.30:
                score = -100.0 + min_c_along * 10.0
            else:
                score = min_c_along * 4.0
                goal_align = math.cos(RoverState._wrap_to_pi(cand_th - th_goal))
                score += goal_align * 2.5
                if detour_th is not None:
                    score += math.cos(RoverState._wrap_to_pi(cand_th - detour_th)) * 2.0
                score -= abs(float(offset)) * 0.4

            if score > best_score:
                best_score = score
                best_cand_th = cand_th

        self.zero_speed_timer = 0.0
        heading_diff = RoverState._wrap_to_pi(best_cand_th - rtheta)
        w_cmd = float(np.clip(2.0 * heading_diff, -self.rover.w_max, self.rover.w_max))

        if abs(heading_diff) > 0.78:
            v_cmd = 0.25
        else:
            v_cmd = 0.55

        v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd, target_heading=best_cand_th)
        if v_s < 0.20 and best_score > -50.0:
            v_s = 0.25
        return max(0.20, v_s), w_s

    def compute_emergency_evasion_command(self, threat_pos: Optional[Tuple[float, float]] = None) -> Tuple[float, float]:
        """
        Computes an active emergency escape velocity (forward flank, or reverse-turn ONLY when
        trapped against a static wall/corner per Kobayashi & Motoi, 2022).
        In open space, enforces forward-progress evasion so the rover never reverses backwards.
        """
        rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta

        curr_wall_c = self.env.get_min_static_clearance(rx, ry) - self.rover.radius
        fwd_wall_c = self.env.get_min_static_clearance(rx + 0.9 * math.cos(rtheta), ry + 0.9 * math.sin(rtheta)) - self.rover.radius
        near_static_wall = (curr_wall_c < 0.65 or fwd_wall_c < 0.55)
        flank_dir = self.evaluate_open_flank(threat_pos)

        path_heading = rtheta
        if self.global_path is not None:
            cur_s, _, _, _ = self.global_path.project_pose(rx, ry)
            path_heading = self.global_path.get_heading_at_s(cur_s)

        candidates = []
        if near_static_wall:
            # Trapped against static wall/corner: unlock reverse-turn escape maneuvers (Kobayashi & Motoi, 2022)
            candidates.extend([
                (-0.85, 0.0),                               # Reverse straight
                (-0.80, 0.9 * self.rover.w_max),             # Reverse-turn left
                (-0.80, -0.9 * self.rover.w_max),            # Reverse-turn right
            ])

        # Forward flank escape maneuvers
        candidates.extend([
            (1.40, flank_dir * self.rover.w_max),
            (1.00, flank_dir * self.rover.w_max),
            (0.70, flank_dir * self.rover.w_max),
            (1.40, -flank_dir * self.rover.w_max),
            (1.00, -flank_dir * self.rover.w_max),
            (0.70, -flank_dir * self.rover.w_max),
            (1.60, flank_dir * 0.7 * self.rover.w_max),
            (1.20, flank_dir * 0.7 * self.rover.w_max),
        ])

        best_score = -float("inf")
        best_cmd = (0.70, flank_dir * self.rover.w_max)
        max_dyn_clr = -float("inf")
        max_dyn_cmd = (0.70, flank_dir * self.rover.w_max)

        for v_cand, w_cand in candidates:
            min_stat = float("inf")
            min_dyn = float("inf")
            px, py = rx, ry
            th_end = rtheta

            for t in (0.3, 0.7, 1.2, 1.8):
                th_t = rtheta + w_cand * t
                th_end = th_t
                if abs(w_cand) > 0.01:
                    px = rx + (v_cand / w_cand) * (math.sin(th_t) - math.sin(rtheta))
                    py = ry - (v_cand / w_cand) * (math.cos(th_t) - math.cos(rtheta))
                else:
                    px = rx + v_cand * math.cos(rtheta) * t
                    py = ry + v_cand * math.sin(rtheta) * t

                # Arena boundary check
                margin = 1.0
                if px < margin or px > (self.env.width - margin) or py < margin or py > (self.env.height - margin):
                    min_stat = min(min_stat, -1.0)
                    break

                # Static wall clearance
                c_s = self.env.get_min_static_clearance(px, py) - self.rover.radius
                min_stat = min(min_stat, c_s)

                # Dynamic obstacle clearance
                for obs in self.dynamic_obstacles:
                    ox = obs.x + getattr(obs, 'vx', 0.0) * t
                    oy = obs.y + getattr(obs, 'vy', 0.0) * t
                    c_d = float(np.hypot(px - ox, py - oy)) - (self.rover.radius + obs.radius + 0.25)
                    min_dyn = min(min_dyn, c_d)

            # Forward-progress heading alignment check (prevents open-field retrograde looping)
            fwd_align = math.cos(RoverState._wrap_to_pi(th_end - path_heading))

            # Track candidate that maximizes dynamic clearance while maintaining wall clearance
            if min_stat >= 0.25 and (v_cand < 0.0 or fwd_align >= -0.15) and min_dyn > max_dyn_clr:
                max_dyn_clr = min_dyn
                max_dyn_cmd = (v_cand, w_cand)

            # Rejection of unsafe maneuvers
            if min_stat < 0.20:
                continue
            if min_dyn < 0.10:
                continue
            if v_cand < 0.0 and min_dyn < 0.15:
                continue

            score = min_dyn * 4.0 + min_stat * 1.5
            if v_cand > 0:
                score += v_cand * 0.5 + fwd_align * 2.5

            # If threat position is known, reward moving away from threat
            if threat_pos is not None:
                d_threat_start = float(np.hypot(rx - threat_pos[0], ry - threat_pos[1]))
                d_threat_end = float(np.hypot(px - threat_pos[0], py - threat_pos[1]))
                if v_cand > 0 or near_static_wall:
                    score += (d_threat_end - d_threat_start) * 3.0

            if score > best_score:
                best_score = score
                best_cmd = (v_cand, w_cand)

        # If no candidate satisfied ideal buffers, choose the candidate that maximizes dynamic clearance
        if best_score == -float("inf") and max_dyn_clr > -float("inf"):
            best_cmd = max_dyn_cmd

        v_s, w_s = self.apply_safety_barriers(best_cmd[0], best_cmd[1], target_heading=path_heading)
        return v_s, w_s

    def apply_safety_barriers(
        self,
        v_cmd: float,
        w_cmd: float,
        target_heading: Optional[float] = None
    ) -> Tuple[float, float]:
        """
        Speed-scaled dynamic forward/reverse veto and hard static-wall safety barrier.
        1. When reversing (v_cmd < 0):
           - Checks immediate proximity behind/beside rover (< 1.6m).
           - Evaluates rear rollouts (0.3s, 0.7s, 1.1s) against static walls (>= 0.60m)
             and dynamic obstacles (>= 1.25m, >= 1.6m for unpredictable).
           - Vetoes reverse (v_cmd = 0.0) if blocked.
        2. When moving forward (v_cmd >= 0):
           - Slows down smoothly for sharp turns: v_cmd *= max(0.25, cos(heading_err)).
           - Hard static-wall barrier: clamps forward motion into wall if predicted position
             comes within 0.60m of any static wall/pillar edge over 0.5s horizon.
           - Distinguishes hard collision veto (< 0.65m over 0.3s) from soft steering bias (0.65-1.4m).
           - When clearance >= 0.75m, maintains controlled forward speed (0.25-0.65 m/s)
             and steers toward open flank.
        """
        rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta

        # =====================================================================
        # CASE 1: REVERSE MOTION SAFETY BARRIER (v_cmd < 0)
        # =====================================================================
        if v_cmd < 0.0:
            # 1. Immediate rear proximity check (< 1.6m behind or beside)
            for obs in self.dynamic_obstacles:
                dx = obs.x - rx
                dy = obs.y - ry
                dist_o = float(np.hypot(dx, dy)) - (self.rover.radius + obs.radius)
                cos_b = (dx * math.cos(rtheta) + dy * math.sin(rtheta)) / max(0.01, float(np.hypot(dx, dy)))
                if cos_b <= 0.25 and dist_o < 1.6:
                    flank_dir = self.evaluate_open_flank((obs.x, obs.y))
                    return 0.0, flank_dir * self.rover.w_max

            # 2. Multi-horizon rear rollout (0.3s, 0.7s, 1.1s)
            reverse_veto = False
            veto_threat = None
            for tau in (0.3, 0.7, 1.1):
                th_tau = RoverState._wrap_to_pi(rtheta + w_cmd * tau * 0.5)
                prx = rx + v_cmd * math.cos(th_tau) * tau
                pry = ry + v_cmd * math.sin(th_tau) * tau

                # Static wall check (>= 0.60m)
                d_wall = self.env.get_min_static_clearance(prx, pry) - self.rover.radius
                if d_wall < 0.60:
                    reverse_veto = True
                    break

                # Dynamic obstacle check (>= 1.25m, or >= 1.6m if unpredictable)
                for obs in self.dynamic_obstacles:
                    is_unpred = (
                        getattr(obs, 'pattern', '') in ('random', 'unpredictable') or
                        getattr(obs, 'is_unpredictable', False)
                    )
                    req_clr = 1.4 if is_unpred else 0.85
                    pox = obs.x + getattr(obs, 'vx', 0.0) * tau
                    poy = obs.y + getattr(obs, 'vy', 0.0) * tau
                    clr = float(np.hypot(prx - pox, pry - poy)) - (self.rover.radius + obs.radius)

                    # Any obstacle that approaches within req_clr of the reverse path vetoes reverse motion
                    if clr < req_clr:
                        reverse_veto = True
                        veto_threat = (obs.x, obs.y)
                        break
                if reverse_veto:
                    break

            if reverse_veto:
                flank_dir = self.evaluate_open_flank(veto_threat)
                fwd_flank_ok = False
                for tau in (0.3, 0.6):
                    th_tau = RoverState._wrap_to_pi(rtheta + flank_dir * self.rover.w_max * tau * 0.5)
                    prx = rx + 0.60 * math.cos(th_tau) * tau
                    pry = ry + 0.60 * math.sin(th_tau) * tau
                    if self.env.get_min_static_clearance(prx, pry) - self.rover.radius < 0.50:
                        break
                    dyn_clear = all(
                        float(np.hypot(prx - (o.x + getattr(o, 'vx', 0.0) * tau), pry - (o.y + getattr(o, 'vy', 0.0) * tau))) - (self.rover.radius + o.radius) >= 0.35
                        for o in self.dynamic_obstacles
                    )
                    if not dyn_clear:
                        break
                else:
                    fwd_flank_ok = True

                if fwd_flank_ok:
                    return 0.60, flank_dir * self.rover.w_max
                else:
                    return 0.0, flank_dir * self.rover.w_max

            return v_cmd, w_cmd

        # =====================================================================
        # CASE 2: FORWARD MOTION SAFETY BARRIER (v_cmd >= 0)
        # =====================================================================
        # 1. Smoothly slow down for sharp turns
        if target_heading is not None:
            heading_err = abs(RoverState._wrap_to_pi(target_heading - rtheta))
            v_cmd *= max(0.25, float(np.cos(heading_err)))

        # 2. Hard Static-Wall Proximity & Forward Rollout Barrier (Kinematic Horizon)
        curr_wall_c = self.env.get_min_static_clearance(rx, ry) - self.rover.radius
        lat_c = 1.5
        c_l_stat = self.env.get_min_static_clearance(rx - lat_c * math.sin(rtheta), ry + lat_c * math.cos(rtheta)) - self.rover.radius
        c_r_stat = self.env.get_min_static_clearance(rx + lat_c * math.sin(rtheta), ry - lat_c * math.cos(rtheta)) - self.rover.radius
        both_walls_blocked = (c_l_stat < 0.75 and c_r_stat < 0.75)

        t_wall_stop = max(0.6, abs(self.rover.state.v) / max(0.4, self.rover.a_max) + 0.35)
        wall_horizons = [0.2, 0.4, min(t_wall_stop, 1.0), t_wall_stop]

        for tau_w in wall_horizons:
            th_w = RoverState._wrap_to_pi(rtheta + w_cmd * tau_w * 0.5)
            px = rx + v_cmd * math.cos(th_w) * tau_w
            py = ry + v_cmd * math.sin(th_w) * tau_w
            d_wall = self.env.get_min_static_clearance(px, py) - self.rover.radius
            v_eff = max(v_cmd, abs(self.rover.state.v))
            req_wall_margin = max(0.65, (v_eff**2 / (2.0 * max(0.4, self.rover.a_max))) + 0.45)
            if d_wall < req_wall_margin:
                min_dyn_curr = min((float(np.hypot(rx - o.x, ry - o.y)) - (self.rover.radius + o.radius) for o in self.dynamic_obstacles), default=99.0)
                # Only stop for both_walls_blocked when a dynamic threat is nearby or forward wall is critically close
                if d_wall <= 0.25 or (both_walls_blocked and min_dyn_curr < 2.5):
                    if both_walls_blocked and min_dyn_curr < 2.5:
                        return 0.0, 0.0
                    # If threatened by dynamic obstacle near static wall, check if reverse escape is open
                    c_rev = self.env.get_min_static_clearance(rx - 1.0 * math.cos(rtheta), ry - 1.0 * math.sin(rtheta)) - self.rover.radius
                    if min_dyn_curr < 2.0 and c_rev >= 0.40:
                        return -0.70, 0.0
                    flank_dir = self.evaluate_open_flank()
                    if abs(w_cmd) > 0.2 and (both_walls_blocked or w_cmd * flank_dir > 0):
                        w_out = float(np.clip(w_cmd, -self.rover.w_max, self.rover.w_max))
                    else:
                        w_out = flank_dir * self.rover.w_max
                    # Allow slow pivot-crawl if turning into measurably greater static clearance
                    th_turn = RoverState._wrap_to_pi(rtheta + w_out * 0.4)
                    c_turn = self.env.get_min_static_clearance(rx + 0.4 * math.cos(th_turn), ry + 0.4 * math.sin(th_turn)) - self.rover.radius
                    if curr_wall_c > 0.18 and c_turn > max(curr_wall_c + 0.03, 0.25):
                        return 0.28, w_out
                    # Wall-only reverse-pivot when pinned right against a static corner with clear rear
                    if curr_wall_c <= 0.25 and c_rev >= 0.30:
                        self.rover.v_min = min(self.rover.v_min, -0.55)
                        self.corner_escape_timer = 0.65
                        self.corner_escape_w = w_out
                        return -0.45, w_out
                    return 0.0, w_out
                else:
                    # Allow controlled non-zero escape scaled to remaining static clearance
                    v_cmd = min(v_cmd, max(0.35, math.sqrt(2.0 * max(0.4, self.rover.a_max) * max(0.05, d_wall - 0.25))))

        # 3. Dynamic Forward Obstacle Evaluation
        t_lookahead = max(0.8, abs(self.rover.state.v) / 2.0)
        hard_collision_veto = False
        soft_steering_bias = False
        threat_pos = None
        veto_obs_speed = 0.8

        for obs in self.dynamic_obstacles:
            is_unpred = (
                getattr(obs, 'pattern', '') in ('random', 'unpredictable') or
                getattr(obs, 'is_unpredictable', False)
            )
            dx = obs.x - rx
            dy = obs.y - ry
            dist_c = float(np.hypot(dx, dy))
            d_curr = dist_c - (self.rover.radius + obs.radius)
            cos_fwd = (dx * math.cos(rtheta) + dy * math.sin(rtheta)) / max(0.01, dist_c)
            rvx = self.rover.state.v * math.cos(rtheta)
            rvy = self.rover.state.v * math.sin(rtheta)
            closing = -((obs.x - rx) * (obs.vx - rvx) + (obs.y - ry) * (obs.vy - rvy)) / max(0.01, dist_c)

            # Speed-adaptive safety thresholds
            closing_buffer = max(0.0, closing * 0.40)
            speed_buffer = max(0.0, (self.rover.state.v - 0.8) * 0.25)
            hard_thresh = (0.85 if is_unpred else 0.65) + closing_buffer + speed_buffer
            soft_thresh = (1.40 if is_unpred else 1.10) + closing_buffer * 1.4 + speed_buffer

            ttc = (d_curr / closing) if closing > 0.15 else float("inf")

            # Imminent hard collision
            if d_curr < (hard_thresh - 0.05) or (ttc < 1.4 and d_curr < 2.5) or (d_curr < 1.0 and closing > 0.10):
                hard_collision_veto = True
                threat_pos = (obs.x, obs.y)
                veto_obs_speed = float(getattr(obs, 'speed', 0.8))
                break

            # If obstacle is approaching from rear or flank (cos_fwd < 0.20) and closing within 2.2m:
            if cos_fwd < 0.20:
                if d_curr < 2.2 and closing > 0.05 and curr_wall_c >= 0.8:
                    soft_steering_bias = True
                    threat_pos = (obs.x, obs.y)
                    veto_obs_speed = float(getattr(obs, 'speed', 0.8))
                continue

            rollout_horizons = [t for t in (0.3, 0.7, 1.2) if t < t_lookahead] + [t_lookahead]
            obs_spd = float(getattr(obs, 'speed', 0.8))
            for tau in rollout_horizons:
                th_tau = RoverState._wrap_to_pi(rtheta + w_cmd * tau * 0.5)
                prx = rx + v_cmd * math.cos(th_tau) * tau
                pry = ry + v_cmd * math.sin(th_tau) * tau
                pox = obs.x + getattr(obs, 'vx', 0.0) * tau
                poy = obs.y + getattr(obs, 'vy', 0.0) * tau
                clr = float(np.hypot(prx - pox, pry - poy)) - (self.rover.radius + obs.radius)
                dx_tau = pox - prx
                dy_tau = poy - pry
                cos_tau = (dx_tau * math.cos(rtheta) + dy_tau * math.sin(rtheta)) / max(0.01, float(np.hypot(dx_tau, dy_tau)))
                if cos_tau < -0.20:
                    continue

                is_immediate_or_moving = (tau <= 0.35 or obs_spd > 0.20 or self.rover.state.v > 1.2)
                if clr < (hard_thresh - 1e-4) and is_immediate_or_moving:
                    hard_collision_veto = True
                    threat_pos = (obs.x, obs.y)
                    veto_obs_speed = obs_spd
                    break
                elif clr < soft_thresh:
                    soft_steering_bias = True
                    threat_pos = (obs.x, obs.y)
                    veto_obs_speed = obs_spd

            if hard_collision_veto:
                break

        if hard_collision_veto:
            lat_p = 2.0
            c_l_check = self.env.get_min_static_clearance(rx - lat_p * math.sin(rtheta), ry + lat_p * math.cos(rtheta)) - self.rover.radius
            c_r_check = self.env.get_min_static_clearance(rx + lat_p * math.sin(rtheta), ry - lat_p * math.cos(rtheta)) - self.rover.radius
            pinched_both_sides = (c_l_check < 0.75 and c_r_check < 0.75)

            flank_dir = self.evaluate_open_flank(threat_pos)
            fwd_wall_c = self.env.get_min_static_clearance(rx + 0.9 * math.cos(rtheta), ry + 0.9 * math.sin(rtheta)) - self.rover.radius
            near_static_wall = (curr_wall_c < 0.65 or fwd_wall_c < 0.55)

            path_hdg = None
            if self.global_path is not None:
                cur_s_chk, _, _, _ = self.global_path.project_pose(rx, ry)
                path_hdg = self.global_path.get_heading_at_s(cur_s_chk)
            curr_hdg_err = abs(RoverState._wrap_to_pi(rtheta - path_hdg)) if path_hdg is not None else 0.0

            best_esc_v = 0.0
            best_esc_w = flank_dir * self.rover.w_max
            best_esc_score = -float("inf")
            best_esc_c = -float("inf")

            if pinched_both_sides and threat_pos is not None:
                return 0.0, 0.0

            # Stationary obstacle directly in front of non-moving rover in open terrain: stop forward & pivot
            if self.rover.state.v < 0.20 and veto_obs_speed < 0.20 and not near_static_wall:
                return 0.0, flank_dir * self.rover.w_max

            min_w_req = min(0.20, max(0.05, curr_wall_c - 0.02))
            best_cone_v = 0.0
            best_cone_w = flank_dir * self.rover.w_max
            best_cone_score = -float("inf")
            best_cone_c = -float("inf")

            if curr_wall_c >= 0.05:
                dt_eval = max(0.08, self.dt)
                eval_steps = max(6, int(round(0.90 / dt_eval)))
                v_cands = (min(self.rover.v_max, 2.2), 1.8, 1.4, 1.0, 0.6, 0.0)
                w_cands = (flank_dir * self.rover.w_max, -flank_dir * self.rover.w_max, flank_dir * 0.75 * self.rover.w_max, -flank_dir * 0.75 * self.rover.w_max, 0.0)

                for v_cand in v_cands:
                    # Only consider zero-speed brake if moving forward arcs are unsafe
                    if v_cand == 0.0 and best_esc_c >= 0.02:
                        continue
                    for w_cand in w_cands:
                        min_c_eval = float("inf")
                        min_w_eval = float("inf")
                        end_w_eval = curr_wall_c
                        sim_x, sim_y, sim_th = rx, ry, rtheta
                        sim_v, sim_w = self.rover.state.v, self.rover.state.w
                        max_hdg_err = curr_hdg_err

                        for step_i in range(1, eval_steps + 1):
                            tau = step_i * dt_eval
                            dv = float(np.clip(v_cand - sim_v, -self.rover.a_max * dt_eval, self.rover.a_max * dt_eval))
                            new_v = float(np.clip(sim_v + dv, 0.0, self.rover.v_max))
                            dw = float(np.clip(w_cand - sim_w, -self.rover.alpha_max * dt_eval, self.rover.alpha_max * dt_eval))
                            new_w = float(np.clip(sim_w + dw, -self.rover.w_max, self.rover.w_max))

                            v_avg = 0.5 * (sim_v + new_v)
                            w_avg = 0.5 * (sim_w + new_w)
                            mid_th = sim_th + 0.5 * w_avg * dt_eval
                            sim_x += v_avg * math.cos(mid_th) * dt_eval
                            sim_y += v_avg * math.sin(mid_th) * dt_eval
                            sim_th = RoverState._wrap_to_pi(sim_th + w_avg * dt_eval)
                            sim_v, sim_w = new_v, new_w
                            if path_hdg is not None:
                                max_hdg_err = max(max_hdg_err, abs(RoverState._wrap_to_pi(sim_th - path_hdg)))

                            d_w = self.env.get_min_static_clearance(sim_x, sim_y) - self.rover.radius
                            min_w_eval = min(min_w_eval, d_w)
                            end_w_eval = d_w
                            if min_w_eval < min_w_req:
                                break
                            for o in self.dynamic_obstacles:
                                pox = o.x + getattr(o, 'vx', 0.0) * tau
                                poy = o.y + getattr(o, 'vy', 0.0) * tau
                                c_d = float(np.hypot(sim_x - pox, sim_y - poy)) - (self.rover.radius + o.radius + 0.22)
                                min_c_eval = min(min_c_eval, c_d)

                        # When already near wall (< 0.30m), only accept moves that increase or maintain wall clearance
                        if curr_wall_c < 0.30 and v_cand > 0.0 and end_w_eval < curr_wall_c + 0.02:
                            continue

                        # Penalize candidates with insufficient braking margin against static obstacles
                        stop_dist = (v_cand**2 / (2.0 * max(0.4, self.rover.a_max)))
                        if curr_wall_c >= 0.30 and min_w_eval < stop_dist * 0.6:
                            continue

                        if min_w_eval >= min_w_req:
                            end_hdg_err = abs(RoverState._wrap_to_pi(sim_th - path_hdg)) if path_hdg is not None else 0.0
                            tie_break = 0.0
                            if min_c_eval >= 0.02 and path_hdg is not None:
                                tie_break = 0.04 * math.cos(RoverState._wrap_to_pi(sim_th - path_hdg))
                            if v_cand > 0.0:
                                tie_break += 0.02
                            eval_score = min_c_eval + tie_break

                            if eval_score > best_esc_score:
                                best_esc_score = eval_score
                                best_esc_c = min_c_eval
                                best_esc_v = v_cand
                                best_esc_w = w_cand

                # Reverse-turn escape ONLY unlocked when trapped near a static wall/corner (Kobayashi & Motoi, 2022)
                if best_esc_c < 0.0 and near_static_wall:
                    rev_w_req = min(0.25, max(0.05, curr_wall_c - 0.02))
                    for v_cand in (-0.80, -0.60):
                        for w_cand in (0.0, flank_dir * self.rover.w_max, -flank_dir * self.rover.w_max):
                            min_c_eval = float("inf")
                            min_w_eval = float("inf")
                            end_w_eval = curr_wall_c
                            for tau in (0.2, 0.4, 0.7):
                                th_tau = RoverState._wrap_to_pi(rtheta + w_cand * tau * 0.5)
                                prx = rx + v_cand * math.cos(th_tau) * tau
                                pry = ry + v_cand * math.sin(th_tau) * tau
                                d_w = self.env.get_min_static_clearance(prx, pry) - self.rover.radius
                                min_w_eval = min(min_w_eval, d_w)
                                end_w_eval = d_w
                                if min_w_eval < rev_w_req:
                                    break
                                for o in self.dynamic_obstacles:
                                    pox = o.x + getattr(o, 'vx', 0.0) * tau
                                    poy = o.y + getattr(o, 'vy', 0.0) * tau
                                    c_d = float(np.hypot(prx - pox, pry - poy)) - (self.rover.radius + o.radius + 0.25)
                                    min_c_eval = min(min_c_eval, c_d)

                            if curr_wall_c < 0.30 and end_w_eval < curr_wall_c:
                                continue
                            if min_w_eval >= rev_w_req and min_c_eval > best_esc_score:
                                best_esc_score = min_c_eval
                                best_esc_c = min_c_eval
                                best_esc_v = v_cand
                                best_esc_w = w_cand

            if curr_wall_c >= 0.05:
                if abs(best_esc_v) > 0.0:
                    v_cmd = best_esc_v
                    w_cmd = best_esc_w
                else:
                    v_cmd = 0.0
                    w_cmd = flank_dir * self.rover.w_max
            elif c_l_check >= 0.75 and c_r_check < 0.75:
                v_cmd = 0.0
                w_cmd = +self.rover.w_max
            elif c_r_check >= 0.75 and c_l_check < 0.75:
                v_cmd = 0.0
                w_cmd = -self.rover.w_max
            else:
                v_cmd = 0.0
                w_cmd = flank_dir * self.rover.w_max

        elif soft_steering_bias:
            flank_dir = self.evaluate_open_flank(threat_pos)
            if target_heading is not None:
                nominal_th = target_heading
            elif self.global_path is not None:
                cur_s_soft, _, _, _ = self.global_path.project_pose(rx, ry)
                nominal_th = self.global_path.get_heading_at_s(cur_s_soft)
            else:
                nominal_th = rtheta
            evade_th = RoverState._wrap_to_pi(nominal_th + flank_dir * 0.95)
            # In open space, clamp soft steering bias within the forward hemisphere (<= 79 deg)
            # so obstacle dodging never spirals backward before the obstacle passes.
            if self.global_path is not None:
                cur_s_soft, _, _, _ = self.global_path.project_pose(rx, ry)
                path_hdg_soft = self.global_path.get_heading_at_s(cur_s_soft)
                curr_dyn_soft = min(
                    (float(np.hypot(rx - o.x, ry - o.y)) - (self.rover.radius + o.radius) for o in self.dynamic_obstacles),
                    default=99.0,
                )
                if curr_dyn_soft >= 0.85 and curr_wall_c >= 0.80:
                    off_soft = RoverState._wrap_to_pi(evade_th - path_hdg_soft)
                    if abs(off_soft) > 1.38:
                        evade_th = RoverState._wrap_to_pi(path_hdg_soft + math.copysign(1.38, off_soft))
            yaw_diff = RoverState._wrap_to_pi(evade_th - rtheta)
            w_cmd = float(np.clip(2.5 * yaw_diff, -self.rover.w_max, self.rover.w_max))
            if curr_wall_c >= 0.35:
                if self.rover.v_max <= 1.8 and v_cmd <= 1.05:
                    v_cmd = float(np.clip(v_cmd * 0.55, 0.30, 0.65))
                else:
                    v_cmd = float(np.clip(max(0.60, v_cmd * 0.8), 0.50, min(self.rover.v_max, 1.40)))
            else:
                v_cmd = 0.0

        # Post-Barrier Anti-Retrograde Guard: prevent turning further backward past forward cone
        # during open-field dynamic evasion (only bypass for static A* detours when no dynamic obstacle is within 4.5m).
        _dyn_guard_dist = min((float(np.hypot(rx - o.x, ry - o.y)) - (self.rover.radius + o.radius) for o in self.dynamic_obstacles), default=99.0)
        if self.global_path is not None and v_cmd >= 0.0 and (self.active_detour_path is None or _dyn_guard_dist < 4.5):
            cur_s_g, _, _, _ = self.global_path.project_pose(rx, ry)
            path_hdg_g = self.global_path.get_heading_at_s(cur_s_g)
            curr_off_g = RoverState._wrap_to_pi(rtheta - path_hdg_g)
            next_th_g = RoverState._wrap_to_pi(rtheta + w_cmd * self.dt)
            next_off_g = RoverState._wrap_to_pi(next_th_g - path_hdg_g)
            curr_dyn_min = min(
                (float(np.hypot(rx - o.x, ry - o.y)) - (self.rover.radius + o.radius) for o in self.dynamic_obstacles),
                default=99.0,
            )
            max_cone_g = 1.54 if (curr_dyn_min >= 0.90 and curr_wall_c >= 0.80) else 1.85
            if abs(next_off_g) > max_cone_g and abs(next_off_g) > abs(curr_off_g):
                dt_g = max(0.08, self.dt)
                n_g = max(5, int(round(0.50 / dt_g)))
                def _eval_g(cv, cw):
                    sx_g, sy_g, sth_g = rx, ry, rtheta
                    sv_g, sw_g = self.rover.state.v, self.rover.state.w
                    md, mw = float("inf"), float("inf")
                    for ti_g in range(1, n_g + 1):
                        tau_g = ti_g * dt_g
                        sv_g = float(np.clip(sv_g + np.clip(cv - sv_g, -self.rover.a_max * dt_g, self.rover.a_max * dt_g), 0.0, self.rover.v_max))
                        sw_g = float(np.clip(sw_g + np.clip(cw - sw_g, -self.rover.alpha_max * dt_g, self.rover.alpha_max * dt_g), -self.rover.w_max, self.rover.w_max))
                        sth_g = RoverState._wrap_to_pi(sth_g + sw_g * dt_g)
                        sx_g += sv_g * math.cos(sth_g) * dt_g
                        sy_g += sv_g * math.sin(sth_g) * dt_g
                        mw = min(mw, self.env.get_min_static_clearance(sx_g, sy_g) - self.rover.radius)
                        for o in self.dynamic_obstacles:
                            pox_g = o.x + getattr(o, 'vx', 0.0) * tau_g
                            poy_g = o.y + getattr(o, 'vy', 0.0) * tau_g
                            md = min(md, float(np.hypot(sx_g - pox_g, sy_g - poy_g)) - (self.rover.radius + o.radius))
                    return md, mw

                orig_md, orig_mw = _eval_g(v_cmd, w_cmd)
                w_fwd_g = float(np.clip(-2.0 * curr_off_g, -self.rover.w_max, self.rover.w_max))
                cands_g = [(v_cmd, w_fwd_g), (v_cmd, 0.0), (min(v_cmd, 0.8), w_fwd_g)]
                if abs(next_off_g) > 2.05:
                    cands_g.append((0.0, w_fwd_g))
                for cand_v_g, cand_w_g in cands_g:
                    c_md, c_mw = _eval_g(cand_v_g, cand_w_g)
                    if c_mw >= max(0.32, orig_mw - 0.05) and c_md >= max(0.35, orig_md - 0.12):
                        v_cmd, w_cmd = cand_v_g, cand_w_g
                        break

        return v_cmd, w_cmd

    def _execute_navigation_cycle(self) -> None:
        """Executes navigation decision cycle according to active algorithm (M1–M4)."""
        if self.global_path is None:
            return

        rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta
        gx, gy = self.global_path.waypoints[-1]
        dist_to_goal = float(np.hypot(gx - rx, gy - ry))

        # =====================================================================
        # TERMINAL GOAL-CAPTURE OVERRIDE (Within 1.0m of Goal G)
        # =====================================================================
        if dist_to_goal <= 1.0:
            # Check line of sight clearance to Goal G (static >= 0.65m, dynamic >= 0.90m)
            line_clear = True
            for u in np.linspace(0.05, 1.0, 15):
                chk_x = rx + u * (gx - rx)
                chk_y = ry + u * (gy - ry)
                if self.env.get_min_static_clearance(chk_x, chk_y) - self.rover.radius < 0.65:
                    line_clear = False
                    break
                for obs in self.dynamic_obstacles:
                    if float(np.hypot(chk_x - obs.x, chk_y - obs.y)) - (self.rover.radius + obs.radius) < 0.90:
                        line_clear = False
                        break
                    pox = obs.x + getattr(obs, 'vx', 0.0) * 0.5
                    poy = obs.y + getattr(obs, 'vy', 0.0) * 0.5
                    if float(np.hypot(chk_x - pox, chk_y - poy)) - (self.rover.radius + obs.radius) < 0.90:
                        line_clear = False
                        break
                if not line_clear:
                    break

            if line_clear:
                th_goal = math.atan2(gy - ry, gx - rx)
                yaw_err = RoverState._wrap_to_pi(th_goal - rtheta)
                w_cmd = float(np.clip(2.5 * yaw_err, -self.rover.w_max, self.rover.w_max))
                # Smooth, anti-orbiting deceleration into Goal G
                if dist_to_goal < 1.5:
                    v_approach = float(np.clip(0.40 * dist_to_goal, 0.20, 0.50))
                else:
                    v_approach = float(np.clip(0.60 * dist_to_goal, 0.35, min(1.0, self.rover.v_max)))
                if abs(yaw_err) > 0.4:
                    v_approach *= max(0.20, float(np.cos(yaw_err)))
                if abs(yaw_err) > 0.9 and dist_to_goal < 2.0:
                    v_approach = 0.08  # Pivot cleanly toward goal pin before driving in

                v_s, w_s = self.apply_safety_barriers(v_approach, w_cmd, target_heading=th_goal)
                self.fsm.transition_to(
                    NavigationState.PATH_FOLLOWING,
                    self.sim_time,
                    f"Terminal Goal Capture (dist={dist_to_goal:.2f}m <= 3.5m)"
                )
                self.rover.set_control_command(v_s, w_s)
                return

        elif dist_to_goal <= 6.0 and not self.deviation_detector.is_deviated:
            # Smooth approach if line of sight is clear
            line_clear = True
            for u in np.linspace(0.05, 1.0, 15):
                chk_x = rx + u * (gx - rx)
                chk_y = ry + u * (gy - ry)
                if self.env.get_min_static_clearance(chk_x, chk_y) - self.rover.radius < 0.65:
                    line_clear = False
                    break
                for obs in self.dynamic_obstacles:
                    if float(np.hypot(chk_x - obs.x, chk_y - obs.y)) - (self.rover.radius + obs.radius) < 0.90:
                        line_clear = False
                        break
                if not line_clear:
                    break

            if line_clear:
                th_goal = math.atan2(gy - ry, gx - rx)
                yaw_err = RoverState._wrap_to_pi(th_goal - rtheta)
                w_cmd = float(np.clip(2.5 * yaw_err, -self.rover.w_max, self.rover.w_max))
                v_approach = float(np.clip(0.45 * dist_to_goal, 0.25, min(1.1, self.rover.v_max)))
                if abs(yaw_err) > 0.6:
                    v_approach = 0.20

                v_s, w_s = self.apply_safety_barriers(v_approach, w_cmd, target_heading=th_goal)
                self.fsm.transition_to(
                    NavigationState.PATH_FOLLOWING,
                    self.sim_time,
                    f"Terminal Goal Approach (dist={dist_to_goal:.2f}m <= 6.0m)"
                )
                self.rover.set_control_command(v_s, w_s)
                return

        # Update deviation detector
        is_deviated, cross_track_err, progress_s = self.deviation_detector.update(
            self.rover.state, self.global_path, self.sim_time
        )

        # Sensed obstacles for reactive checking
        threatening_obstacles = [
            o for o in self.dynamic_obstacles
            if np.hypot(o.x - self.rover.state.x, o.y - self.rover.state.y) < 4.5
        ]

        # Execute latched corner-escape reverse-pivot before forward re-planning
        if self.corner_escape_timer > 0.0 and self.algorithm_id == "M4":
            self.corner_escape_timer = max(0.0, self.corner_escape_timer - self.dt)
            c_rev_chk = self.env.get_min_static_clearance(
                rx - 0.8 * math.cos(rtheta), ry - 0.8 * math.sin(rtheta)
            ) - self.rover.radius
            if c_rev_chk >= 0.25:
                self.rover.v_min = min(self.rover.v_min, -0.55)
                self.rover.set_control_command(-0.45, self.corner_escape_w)
                if self.corner_escape_timer == 0.0:
                    self.active_detour_path = None
                return
            self.corner_escape_timer = 0.0

        # Check watchdog for zero-speed stall outside of goal
        if self.zero_speed_timer >= 0.8 and self.algorithm_id == "M4":
            v_uf, w_uf = self.unfreeze_zero_speed_deadlock()
            if v_uf > 0.05 or abs(w_uf) > 0.1:
                self.fsm.transition_to(
                    NavigationState.TEMPORARY_AVOIDANCE,
                    self.sim_time,
                    "Deadlock unfreeze: steering to clear heading"
                )
                self.rover.set_control_command(v_uf, w_uf)
                return

        # -------------------------------------------------------------
        # METHOD 1: A* + Conventional DWA (No recovery)
        # -------------------------------------------------------------
        if self.algorithm_id == "M1":
            if threatening_obstacles:
                self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Obstacle nearby")
                goal_pt = self.global_path.waypoints[-1]
                v_opt, w_opt, safe = self.local_planner.plan_velocity(
                    self.rover, goal_pt, self.env, threatening_obstacles, self.dt
                )
                if not safe:
                    self.emergency_stop_count += 1
                    self.rover.set_control_command(0.0, 0.0)
                else:
                    self.rover.set_control_command(v_opt, w_opt)
            else:
                self.fsm.transition_to(NavigationState.PATH_FOLLOWING, self.sim_time, "Path clear")
                v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path)
                self.rover.set_control_command(v_cmd, w_cmd)
            return

        # -------------------------------------------------------------
        # METHOD 2: A* + DWA + Nearest-Waypoint Recovery
        # -------------------------------------------------------------
        elif self.algorithm_id == "M2":
            if threatening_obstacles:
                self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Obstacle nearby")
                goal_pt = self.global_path.waypoints[-1]
                v_opt, w_opt, safe = self.local_planner.plan_velocity(
                    self.rover, goal_pt, self.env, threatening_obstacles, self.dt
                )
                if not safe:
                    self.emergency_stop_count += 1
                    self.rover.set_control_command(0.0, 0.0)
                else:
                    self.rover.set_control_command(v_opt, w_opt)
            elif is_deviated:
                self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Recovering to nearest waypoint")
                nearest_idx = self.global_path.get_nearest_index(self.rover.state.x, self.rover.state.y)
                nearest_pt = self.global_path.waypoints[nearest_idx]
                dist_to_near = np.hypot(nearest_pt[0] - self.rover.state.x, nearest_pt[1] - self.rover.state.y)
                if dist_to_near < 0.4:
                    self.deviation_detector.reset_deviation()
                    self.fsm.transition_to(NavigationState.GLOBAL_PATH_CONTINUATION, self.sim_time, "Rejoined path")
                else:
                    dx = nearest_pt[0] - self.rover.state.x
                    dy = nearest_pt[1] - self.rover.state.y
                    target_th = np.arctan2(dy, dx)
                    w_cmd = float(np.clip(1.5 * RoverState._wrap_to_pi(target_th - self.rover.state.theta), -self.rover.w_max, self.rover.w_max))
                    self.rover.set_control_command(self.rover.v_max * 0.7, w_cmd)
            else:
                self.fsm.transition_to(NavigationState.PATH_FOLLOWING, self.sim_time, "Path following")
                v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path)
                self.rover.set_control_command(v_cmd, w_cmd)
            return

        # -------------------------------------------------------------
        # METHOD 3: Prediction + Fixed-Lookahead Recovery
        # -------------------------------------------------------------
        elif self.algorithm_id == "M3":
            if threatening_obstacles:
                self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Obstacle nearby")
                goal_pt = self.global_path.waypoints[-1]
                v_opt, w_opt, safe = self.local_planner.plan_velocity(
                    self.rover, goal_pt, self.env, threatening_obstacles, self.dt
                )
                if not safe:
                    self.emergency_stop_count += 1
                    self.rover.set_control_command(0.0, 0.0)
                else:
                    self.rover.set_control_command(v_opt, w_opt)
            elif is_deviated:
                self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Fixed-lookahead recovery")
                fixed_s = min(self.global_path.total_length, self.deviation_detector.departure_progress_s + 4.0)
                target_pt = self.global_path.get_point_at_s(fixed_s)
                dist = np.hypot(target_pt[0] - self.rover.state.x, target_pt[1] - self.rover.state.y)
                if dist < 0.4:
                    self.deviation_detector.reset_deviation()
                    self.fsm.transition_to(NavigationState.GLOBAL_PATH_CONTINUATION, self.sim_time, "Rejoined path")
                else:
                    dx = target_pt[0] - self.rover.state.x
                    dy = target_pt[1] - self.rover.state.y
                    target_th = np.arctan2(dy, dx)
                    w_cmd = float(np.clip(1.5 * RoverState._wrap_to_pi(target_th - self.rover.state.theta), -self.rover.w_max, self.rover.w_max))
                    self.rover.set_control_command(self.rover.v_max * 0.8, w_cmd)
            else:
                self.fsm.transition_to(NavigationState.PATH_FOLLOWING, self.sim_time, "Path following")
                v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path)
                self.rover.set_control_command(v_cmd, w_cmd)
            return

        # -------------------------------------------------------------
        # METHOD 4: Proposed PUA-GPR Framework
        # -------------------------------------------------------------
        elif self.algorithm_id == "M4":
            rx, ry, rtheta = self.rover.state.x, self.rover.state.y, self.rover.state.theta

            # ---------------------------------------------------------
            # 1. NARROW-CORRIDOR YIELDING & REVERSE-OUT EVASION CHECK
            # ---------------------------------------------------------
            lat_probe = 2.8
            cos_th = math.cos(rtheta)
            sin_th = math.sin(rtheta)
            c_left = self.env.get_min_static_clearance(rx - lat_probe * sin_th, ry + lat_probe * cos_th) - self.rover.radius
            c_right = self.env.get_min_static_clearance(rx + lat_probe * sin_th, ry - lat_probe * cos_th) - self.rover.radius
            is_narrow_corridor = (c_left < 1.5 and c_right < 1.5)

            # Lookahead: only probe immediate corridor entrance (1.5m - 3.5m ahead)
            corridor_ahead = False
            for ds_c in (1.5, 2.5, 3.5):
                pt_c = self.global_path.get_point_at_s(min(self.global_path.total_length, progress_s + ds_c))
                th_c = self.global_path.get_heading_at_s(min(self.global_path.total_length, progress_s + ds_c))
                c_l_c = self.env.get_min_static_clearance(pt_c[0] - 2.5 * math.sin(th_c), pt_c[1] + 2.5 * math.cos(th_c)) - self.rover.radius
                c_r_c = self.env.get_min_static_clearance(pt_c[0] + 2.5 * math.sin(th_c), pt_c[1] - 2.5 * math.cos(th_c)) - self.rover.radius
                if c_l_c < 1.8 and c_r_c < 1.8:
                    corridor_ahead = True
                    break

            # Check if a head-on dynamic obstacle is approaching inside a tight narrow corridor
            if (is_narrow_corridor or corridor_ahead) and not self.corridor_evasion_active:
                for obs in self.dynamic_obstacles:
                    d_obs = float(np.hypot(obs.x - rx, obs.y - ry))
                    o_s, o_lat, _, _ = self.global_path.project_pose(obs.x, obs.y)
                    if o_lat <= 1.5 and (progress_s + 0.5) <= o_s <= (progress_s + 14.0) and d_obs <= 13.0:
                        pt_o = self.global_path.get_point_at_s(min(self.global_path.total_length, o_s))
                        th_o = self.global_path.get_heading_at_s(min(self.global_path.total_length, o_s))
                        c_l_o = self.env.get_min_static_clearance(pt_o[0] - 2.5 * math.sin(th_o), pt_o[1] + 2.5 * math.cos(th_o)) - self.rover.radius
                        c_r_o = self.env.get_min_static_clearance(pt_o[0] + 2.5 * math.sin(th_o), pt_o[1] - 2.5 * math.cos(th_o)) - self.rover.radius
                        # Only obstacles physically confined inside the narrow passage moving head-on trigger corridor hold
                        if c_l_o < 1.8 and c_r_o < 1.8:
                            th_p = self.global_path.get_heading_at_s(o_s)
                            v_along = obs.vx * math.cos(th_p) + obs.vy * math.sin(th_p)
                            if v_along < -0.15:
                                # Only skip corridor reverse-out if an outer A* detour (>= 2.5m off-path) exists around the obstacles
                                if is_narrow_corridor and self.plan_static_detour(progress_s):
                                    detour_wps = self.active_detour_path.waypoints if self.active_detour_path else []
                                    max_detour_lat = max(
                                        (self.global_path.project_pose(px, py)[1] for px, py in detour_wps),
                                        default=0.0,
                                    )
                                    if max_detour_lat >= 2.5:
                                        break
                                    self.active_detour_path = None
                                self.corridor_evasion_active = True
                                if is_narrow_corridor:
                                    self.corridor_phase = 'REVERSE'
                                else:
                                    flank = self.evaluate_open_flank((obs.x, obs.y))
                                    self.corridor_phase = 'REVERSE' if (c_left < 1.8 and c_right < 1.8) else 'SIDESTEP'
                                    # Sidestep forward-laterally onto shoulder, never stepping -1.5m backwards
                                    self.corridor_sidestep_target = (rx + 0.3 * cos_th - 2.8 * sin_th * flank, ry + 0.3 * sin_th + 2.8 * cos_th * flank)
                                self.corridor_threat_obs_id = obs.id
                                self.corridor_hold_timer = 0.0
                                break

            if self.corridor_evasion_active:
                self.rover.v_min = -1.5
                if self.corridor_phase == 'REVERSE':
                    self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Corridor Reverse Evasion")
                    self.corridor_hold_timer += self.dt

                    # Bound reverse-out to at most 4.0s so narrow_passage exits cleanly without infinite loops
                    if self.corridor_hold_timer >= 4.0:
                        self.corridor_phase = 'HOLD'
                        self.corridor_hold_timer = 0.0
                        return

                    # Check if backed out into open space
                    c_l_back = self.env.get_min_static_clearance(rx - 3.0 * sin_th, ry + 3.0 * cos_th) - self.rover.radius
                    c_r_back = self.env.get_min_static_clearance(rx + 3.0 * sin_th, ry - 3.0 * cos_th) - self.rover.radius
                    if c_l_back >= 1.8 or c_r_back >= 1.8:
                        flank = 1.0 if c_l_back >= c_r_back else -1.0
                        w_rev = float(np.clip(-flank * 0.9, -self.rover.w_max, self.rover.w_max))
                        v_rev, w_rev = self.apply_safety_barriers(-1.2, w_rev)
                        self.rover.set_control_command(v_rev, w_rev)
                        if cross_track_err >= 2.2:
                            self.corridor_phase = 'HOLD'
                            self.corridor_hold_timer = 0.0
                    else:
                        v_rev, w_rev = self.apply_safety_barriers(-1.2, 0.0)
                        self.rover.set_control_command(v_rev, w_rev)
                    return

                elif self.corridor_phase == 'SIDESTEP':
                    self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Sidestepping Out of Corridor")
                    if self.corridor_sidestep_target:
                        tx, ty = self.corridor_sidestep_target
                        dx, dy = tx - rx, ty - ry
                        th_tgt = math.atan2(dy, dx)
                        w_cmd = float(np.clip(1.8 * RoverState._wrap_to_pi(th_tgt - rtheta), -self.rover.w_max, self.rover.w_max))
                        v_s, w_s = self.apply_safety_barriers(0.7, w_cmd, target_heading=th_tgt)
                        self.rover.set_control_command(v_s, w_s)
                        if math.hypot(dx, dy) < 0.8 or cross_track_err >= 2.2:
                            self.corridor_phase = 'HOLD'
                    return

                elif self.corridor_phase == 'HOLD':
                    self.fsm.transition_to(NavigationState.TEMPORARY_AVOIDANCE, self.sim_time, "Holding for Corridor to Clear")
                    self.corridor_hold_timer += self.dt

                    # 1. Proactive active evasion: If ANY dynamic obstacle approaches within 3.5m of holding rover
                    threat_closing_on_rover = False
                    threat_obs_pos = None
                    for obs in self.dynamic_obstacles:
                        d_o = math.hypot(obs.x - rx, obs.y - ry)
                        if d_o < 3.5:
                            threat_closing_on_rover = True
                            threat_obs_pos = (obs.x, obs.y)
                            break

                    if threat_closing_on_rover and threat_obs_pos is not None:
                        flank = self.evaluate_open_flank(threat_obs_pos)
                        v_esc, w_esc = self.apply_safety_barriers(0.70, flank * self.rover.w_max)
                        self.rover.set_control_command(v_esc, w_esc)
                    else:
                        self.rover.set_control_command(0.0, 0.0)
                        self.rover.state.v = 0.0

                    # 2. Check if the threatening obstacle that triggered corridor evasion has cleared
                    r_s, _, _, _ = self.global_path.project_pose(rx, ry)
                    threat_cleared = True
                    target_obs = None
                    if self.corridor_threat_obs_id is not None:
                        for obs in self.dynamic_obstacles:
                            if obs.id == self.corridor_threat_obs_id:
                                target_obs = obs
                                break

                    if target_obs is not None and self.corridor_hold_timer < 6.5:
                        d_target = math.hypot(target_obs.x - rx, target_obs.y - ry)
                        o_s, o_lat_t, _, _ = self.global_path.project_pose(target_obs.x, target_obs.y)
                        th_p = self.global_path.get_heading_at_s(o_s)
                        v_along = target_obs.vx * math.cos(th_p) + target_obs.vy * math.sin(th_p)
                        pt_ot = self.global_path.get_point_at_s(min(self.global_path.total_length, o_s))
                        c_lo = self.env.get_min_static_clearance(pt_ot[0] - 2.5 * math.sin(th_p), pt_ot[1] + 2.5 * math.cos(th_p)) - self.rover.radius
                        c_ro = self.env.get_min_static_clearance(pt_ot[0] + 2.5 * math.sin(th_p), pt_ot[1] - 2.5 * math.cos(th_p)) - self.rover.radius
                        obs_still_in_corridor = (c_lo < 1.8 and c_ro < 1.8 and o_lat_t <= 2.2)
                        if obs_still_in_corridor and o_s > (r_s - 0.5) and d_target < 12.0 and v_along < -0.05:
                            threat_cleared = False
                    elif self.corridor_hold_timer < 6.5:
                        for obs in self.dynamic_obstacles:
                            d_obs = math.hypot(obs.x - rx, obs.y - ry)
                            if d_obs < 2.5:
                                threat_cleared = False
                                break

                    # 3. Transition to REENTER once threat has cleared past the corridor entrance
                    if threat_cleared:
                        self.corridor_phase = 'REENTER'
                        self.corridor_hold_timer = 0.0
                    return

                elif self.corridor_phase == 'REENTER':
                    self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Re-entering Corridor to Cyan Path")
                    dep_s_cur = getattr(self.deviation_detector, 'departure_progress_s', progress_s)
                    target_s = min(self.global_path.total_length, max(progress_s, dep_s_cur) + 5.0)
                    reenter_pt = self.global_path.get_point_at_s(target_s)
                    dx, dy = reenter_pt[0] - rx, reenter_pt[1] - ry
                    th_e = math.atan2(dy, dx)
                    w_cmd = float(np.clip(1.5 * RoverState._wrap_to_pi(th_e - rtheta), -self.rover.w_max, self.rover.w_max))
                    v_s, w_s = self.apply_safety_barriers(max(0.75, self.rover.v_max * 0.7), w_cmd, target_heading=th_e)
                    self.rover.set_control_command(v_s, w_s)
                    if cross_track_err <= 0.5:
                        self.corridor_evasion_active = False
                        self.corridor_phase = None
                        self.corridor_hold_timer = 0.0
                        self.deviation_detector.reset_deviation()
                        self.fsm.transition_to(NavigationState.GLOBAL_PATH_CONTINUATION, self.sim_time, "Corridor Cleared - Resuming Route")
                    return

            # ---------------------------------------------------------
            # 2. TRUE A* DETOUR POLYLINE COMMITMENT AROUND STATIC WALLS
            # ---------------------------------------------------------
            if self.active_detour_path is not None:
                # If currently detouring directly to Goal G while far from Goal, check periodically
                # whether an intermediate rejoin point p* on the initial Cyan path is now open.
                g_pt_chk = self.global_path.waypoints[-1]
                d_goal_chk = float(np.hypot(g_pt_chk[0] - rx, g_pt_chk[1] - ry))
                is_goal_detour = (
                    self.active_recovery_candidate is None or
                    self.active_recovery_candidate.progress_s >= self.global_path.total_length - 1.5
                )
                if (is_goal_detour and d_goal_chk > 1.5 and cross_track_err > 1.0 and
                        (self.sim_time - getattr(self, 'last_detour_plan_time', -999.0)) >= 3.0):
                    self.plan_static_detour(progress_s)

                # If rover's current progress along global path has caught up to or passed the detour target p*,
                # invalidate stale p* so next step selects a forward p* (s_k >= s_rover + 5.0m) without cutting backward
                if (self.active_recovery_candidate is not None and
                        self.active_recovery_candidate.progress_s < self.global_path.total_length - 1.5 and
                        progress_s >= self.active_recovery_candidate.progress_s - 2.0 and
                        cross_track_err > 1.0):
                    self.active_detour_path = None
                    self.active_recovery_candidate = None
                    self.last_detour_plan_time = -999.0

            if self.active_detour_path is not None:
                # If a dynamic obstacle is actively threatening the rover, defer to dynamic evasion
                c_blocked, t_dist, t_reason, t_pos = self.check_corridor_threat()
                if c_blocked and (t_reason.startswith("DYNAMIC_") or t_reason.startswith("PREDICTED_")):
                    pass  # Defer to dynamic evasion engine
                else:
                    end_wp = self.active_detour_path.waypoints[-1]
                    dist_to_detour_end = float(np.hypot(end_wp[0] - rx, end_wp[1] - ry))
                    pstar_dist = float(np.hypot(self.active_recovery_candidate.x - rx, self.active_recovery_candidate.y - ry)) if self.active_recovery_candidate else dist_to_detour_end
                    if pstar_dist <= 1.5 or dist_to_detour_end <= 1.5:
                        self.active_detour_path = None
                        self.active_recovery_candidate = None
                        self.deviation_detector.reset_deviation()

                        # Check if detour was terminating at or near destination goal
                        g_pt = self.global_path.waypoints[-1] if self.global_path else (45.0, 45.0)
                        d_to_goal = float(np.hypot(g_pt[0] - rx, g_pt[1] - ry))
                        if d_to_goal <= max(2.5, self.goal_tolerance + 1.2):
                            self.goal_reached = True
                            self.is_finished = True
                            self.rover.set_control_command(0.0, 0.0)
                            self.rover.state.v = 0.0
                            self.rover.state.w = 0.0
                            self.fsm.transition_to(NavigationState.GOAL_REACHED, self.sim_time, "Destination Reached Safely via Bypass Detour")
                            return

                        self.fsm.transition_to(NavigationState.GLOBAL_PATH_CONTINUATION, self.sim_time, "Rejoined Cyan path past static obstacle")
                        v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path, v_desired=self.get_safe_cruise_speed())
                        v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                        self.rover.set_control_command(v_s, w_s)
                        return
                    else:
                        min_dyn_detour = min((np.hypot(self.rover.state.x - o.x, self.rover.state.y - o.y) - (self.rover.radius + o.radius)
                                              for o in self.dynamic_obstacles), default=float("inf"))
                        if min_dyn_detour >= 2.5:
                            v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed())
                            v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                            self.rover.set_control_command(v_s, w_s)
                            self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Following A* detour around static obstacle")
                            return

            # Static obstacle forward lookahead & early braking on Cyan route
            is_static_blocked, dist_static, block_pos = self.check_static_obstacle_ahead()
            if is_static_blocked and dist_static <= 7.5:
                # Dynamic obstacle closing in takes priority over static detour
                c_blocked, t_dist, t_reason, t_pos = self.check_corridor_threat()
                if not (c_blocked and (t_reason.startswith("DYNAMIC_") or t_reason.startswith("PREDICTED_")) and t_dist <= 5.5):
                    detour_ok = self.plan_static_detour(progress_s)
                    if detour_ok and self.active_detour_path is not None:
                        self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "A* detour initiated around static obstacle")
                        v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed())
                        if dist_static < 3.5:
                            v_cmd = min(v_cmd, max(0.5, dist_static * 0.35))
                        v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                        self.rover.set_control_command(v_s, w_s)
                        return

            # ---------------------------------------------------------
            # 3. DYNAMIC OBSTACLE AVOIDANCE & M4 RECOVERY
            # ---------------------------------------------------------
            if self.fsm.current_state == NavigationState.RECOVERY_EXECUTION:
                interfered, obs_id = self.recovery_executor.check_repeated_interference(
                    self.rover.state, threatening_obstacles
                )
                if interfered:
                    self.fsm.transition_to(
                        NavigationState.TEMPORARY_AVOIDANCE,
                        self.sim_time,
                        f"REPEATED INTERFERENCE (Obstacle {obs_id})"
                    )

            corridor_blocked, threat_dist, threat_reason, threat_pos = self.check_corridor_threat()

            min_dyn = min((np.hypot(self.rover.state.x - o.x, self.rover.state.y - o.y) - (self.rover.radius + o.radius)
                           for o in self.dynamic_obstacles), default=float("inf"))

            if min_dyn < 1.8 and threat_pos is None and self.dynamic_obstacles:
                closest_obs = min(self.dynamic_obstacles, key=lambda o: np.hypot(self.rover.state.x - o.x, self.rover.state.y - o.y))
                threat_pos = (closest_obs.x, closest_obs.y)
                threat_reason = f"Dynamic Proximity Threat (Obstacle {closest_obs.id})"

            has_cleared_immediate = (
                self.fsm.current_state == NavigationState.TEMPORARY_AVOIDANCE and
                min_dyn >= 2.0 and
                threat_dist > 3.5 and
                not corridor_blocked
            )

            if (corridor_blocked or min_dyn < 1.8) and not has_cleared_immediate:
                if (threat_reason == "STATIC_OBSTACLE_BLOCKAGE" or (threat_reason and "STATIC" in threat_reason)) and min_dyn >= 1.8:
                    # Static obstacle blocking: route A* detour immediately instead of entering temporary evasion loop
                    detour_ok = self.plan_static_detour(progress_s)
                    if detour_ok and self.active_detour_path is not None:
                        self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Following A* detour around static obstacle")
                        v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed())
                        v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                        self.rover.set_control_command(v_s, w_s)
                        return

                self.fsm.transition_to(
                    NavigationState.TEMPORARY_AVOIDANCE,
                    self.sim_time,
                    f"Active evasion: {threat_reason}"
                )
                flank_dir = self.evaluate_open_flank(threat_pos)
                path_heading = self.global_path.get_heading_at_s(progress_s) if self.global_path else self.rover.state.theta

                # Evasion heading MUST maintain forward along-path progress (strictly within forward cone)
                # Never allow evasion vector to point backwards (preventing retrograde loops toward Start)
                max_flank_angle = 1.05  # ~60 degrees for rapid lateral obstacle clearance
                evade_heading = RoverState._wrap_to_pi(path_heading + flank_dir * max_flank_angle)

                # If rover is already deviated laterally >= 2.2m, steer parallel/inward to cap lateral drift
                if cross_track_err >= 2.2:
                    evade_heading = path_heading

                guide_pt = (
                    self.rover.state.x + 4.0 * math.cos(evade_heading),
                    self.rover.state.y + 4.0 * math.sin(evade_heading)
                )
                v_opt, w_opt, safe = self.local_planner.plan_velocity(
                    self.rover,
                    guide_pt,
                    self.env,
                    self.dynamic_obstacles,
                    self.dt,
                    evasive_flank_dir=flank_dir,
                    allow_reverse=False,
                    forward_ref_heading=path_heading
                )
                if safe:
                    v_s, w_s = self.apply_safety_barriers(max(0.6, v_opt), w_opt, target_heading=evade_heading)
                    self.rover.set_control_command(v_s, w_s)
                elif threat_pos is not None:
                    # Rover cannot find safe forward DWA arc: actively evade threat immediately
                    v_esc, w_esc = self.compute_emergency_evasion_command(threat_pos)
                    self.rover.set_control_command(v_esc, w_esc)
                else:
                    v_s, w_s = self.apply_safety_barriers(0.0, flank_dir * self.rover.w_max, target_heading=evade_heading)
                    self.rover.set_control_command(v_s, w_s)

            elif is_deviated or has_cleared_immediate or (self.fsm.current_state == NavigationState.RECOVERY_EXECUTION and cross_track_err > 0.5):
                dep_s = self.deviation_detector.departure_progress_s if self.deviation_detector.is_deviated else progress_s
                gx, gy = self.global_path.waypoints[-1]
                dist_to_goal = float(np.hypot(gx - self.rover.state.x, gy - self.rover.state.y))

                # Candidate generation with monotonic progress (s_k >= s_rover + 5.0m) and 2.2m static clearance filter
                # Only go directly to Goal G if within 1.0m of Goal; otherwise always rejoin initial Cyan path first.
                raw_cands = self.candidate_generator.generate_candidates(
                    self.rover.state, self.global_path, dep_s, current_s=progress_s, env=self.env, dynamic_obstacles=self.dynamic_obstacles, direct_goal_radius=1.0
                )

                feasible_cands = self.feasibility_checker.filter_candidates(
                    raw_cands,
                    (self.rover.state.x, self.rover.state.y),
                    dep_s,
                    self.env,
                    self.dynamic_obstacles,
                    self.tracker,
                    self.reliability_monitor,
                    current_s=progress_s,
                    global_path=self.global_path
                )
                self.all_candidates = raw_cands

                selected_cand = None
                if dist_to_goal <= 1.0:
                    goal_line_clear = True
                    for u_g in np.linspace(0.1, 1.0, 15):
                        chk_x = rx + u_g * (gx - rx)
                        chk_y = ry + u_g * (gy - ry)
                        if self.env.get_min_static_clearance(chk_x, chk_y) - self.rover.radius < 1.0:
                            goal_line_clear = False
                            break
                        tau_chk = (u_g * dist_to_goal) / max(0.5, self.rover.v_max)
                        for obs in self.dynamic_obstacles:
                            pox = obs.x + getattr(obs, 'vx', 0.0) * tau_chk
                            poy = obs.y + getattr(obs, 'vy', 0.0) * tau_chk
                            if np.hypot(chk_x - pox, chk_y - poy) - (self.rover.radius + obs.radius) < 1.2:
                                goal_line_clear = False
                                break
                        if not goal_line_clear:
                            break
                    if goal_line_clear:
                        selected_cand = raw_cands[-1] if raw_cands else None
                if selected_cand is None and feasible_cands:
                    active_pos = self.stability_manager.active_target.position if self.stability_manager.active_target else None
                    scored_cands = self.recovery_selector.score_candidates(
                        feasible_cands,
                        dep_s,
                        self.global_path.total_length,
                        self.dynamic_obstacles,
                        self.tracker,
                        active_target_pos=active_pos
                    )
                    selected_cand, decision_reason = self.stability_manager.select_stable_target(
                        scored_cands, self.sim_time
                    )

                # If no straight-line candidate is feasible, plan A* detour prioritizing rejoin p* on Cyan path
                if selected_cand is None and len(self.env.static_obstacles) > 0:
                    detour_ok = self.plan_static_detour(progress_s)
                    if detour_ok and self.active_detour_path is not None:
                        self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Following A* detour to rejoin initial path")
                        v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed())
                        v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                        self.rover.set_control_command(v_s, w_s)
                        return

                # Fallback: scan forward for p* with >= 2.2m static clearance and 5.0m clear runway
                if selected_cand is None:
                    target_s = min(self.global_path.total_length, max(progress_s, dep_s) + 5.0)
                    for s_chk in np.arange(target_s, self.global_path.total_length + 0.1, 0.5):
                        chk_pt = self.global_path.get_point_at_s(s_chk)
                        d_st = min((o.distance_to_point(chk_pt[0], chk_pt[1]) for o in self.env.static_obstacles), default=float("inf"))
                        if d_st >= 2.2:
                            end_run = min(self.global_path.total_length, s_chk + 5.0)
                            run_ok = True
                            for s_f in np.linspace(s_chk, end_run, 6):
                                p_f = self.global_path.get_point_at_s(s_f)
                                req_c = 1.5 if (self.global_path.total_length - s_f) < 0.5 else 2.2
                                if min((o.distance_to_point(p_f[0], p_f[1]) for o in self.env.static_obstacles), default=float("inf")) < req_c:
                                    run_ok = False
                                    break
                            if run_ok:
                                target_s = s_chk
                                break
                    target_pt = self.global_path.get_point_at_s(target_s)
                    d_cand = float(np.hypot(target_pt[0] - self.rover.state.x, target_pt[1] - self.rover.state.y))
                    req_th = float(np.arctan2(target_pt[1] - self.rover.state.y, target_pt[0] - self.rover.state.x))
                    selected_cand = RecoveryCandidate(
                        index=len(self.global_path.waypoints) - 1,
                        position=target_pt,
                        progress_s=target_s,
                        heading=self.global_path.get_heading_at_s(target_s),
                        dist_to_rover=d_cand,
                        heading_diff=abs(RoverState._wrap_to_pi(req_th - self.rover.state.theta)),
                        est_arrival_time=d_cand / max(0.5, self.rover.v_max)
                    )
                    selected_cand.is_feasible = True

                self.active_recovery_candidate = selected_cand
                self.last_decision_reason = getattr(selected_cand, 'rejection_reason', 'M4 PUA-GPR Target') or "Recovery Target"

                # Recovery Execution toward p*
                self.fsm.transition_to(NavigationState.RECOVERY_EXECUTION, self.sim_time, "Executing recovery toward p*")
                rejoined, verify_msg = self.recovery_executor.check_rejoin_verified(
                    self.rover.state, selected_cand, self.global_path
                )

                pstar_dist = float(np.hypot(selected_cand.x - rx, selected_cand.y - ry))
                is_near_goal = (dist_to_goal <= 2.5 or (self.global_path.total_length - progress_s) <= 2.5)

                if (rejoined or pstar_dist <= 1.2 or (is_near_goal and dist_to_goal <= 2.0)):
                    self.fsm.transition_to(NavigationState.RECOVERY_VERIFICATION, self.sim_time, verify_msg)
                    self.deviation_detector.reset_deviation()
                    self.stability_manager.reset()
                    self.active_recovery_candidate = None
                    self.fsm.transition_to(NavigationState.GLOBAL_PATH_CONTINUATION, self.sim_time, "Resuming global path")
                    v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path, v_desired=self.get_safe_cruise_speed())
                    v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                    self.rover.set_control_command(v_s, w_s)
                else:
                    # Check if line-of-sight to selected_cand is blocked by a static obstacle
                    line_clear = self.env.check_line_clearance(
                        (rx, ry), (selected_cand.x, selected_cand.y),
                        radius=self.rover.radius + 0.25,
                        step_size=0.3
                    ) if hasattr(self.env, "check_line_clearance") else True

                    if not line_clear:
                        # Direct line-of-sight is blocked by a static wall: plan throttled A* detour (Cyan p* first)
                        detour_ok = self.plan_static_detour(progress_s)
                        if detour_ok and self.active_detour_path is not None:
                            v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(
                                self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed()
                            )
                            v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                            self.rover.set_control_command(v_s, w_s)
                            return

                    v_rec, w_rec, dist_c = self.recovery_executor.compute_recovery_command(
                        self.rover, selected_cand, self.global_path, self.rover.w_max
                    )
                    # Smooth forward diagonal rejoin: clamp intercept angle within +/-72 deg of path tangent
                    # when clear of static walls/obstacles so rejoining p* never cuts perpendicular/backward.
                    path_hdg_rec = self.global_path.get_heading_at_s(progress_s)
                    req_th_rec = float(np.arctan2(selected_cand.y - ry, selected_cand.x - rx))
                    merge_off = RoverState._wrap_to_pi(req_th_rec - path_hdg_rec)
                    if abs(merge_off) > 1.25 and min_dyn >= 1.5 and (self.env.get_min_static_clearance(rx, ry) - self.rover.radius) >= 0.80:
                        smooth_th = RoverState._wrap_to_pi(path_hdg_rec + math.copysign(1.25, merge_off))
                        w_rec = float(np.clip(2.0 * RoverState._wrap_to_pi(smooth_th - rtheta), -self.rover.w_max, self.rover.w_max))
                    v_tgt = v_rec if dist_c < 2.5 else max(0.7, v_rec)
                    v_s, w_s = self.apply_safety_barriers(v_tgt, w_rec)
                    if v_s < 0.10 and not self.goal_reached:
                        # Wall ahead is blocking direct recovery: plan throttled A* detour
                        detour_ok = self.plan_static_detour(progress_s)
                        if detour_ok and self.active_detour_path is not None:
                            v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(
                                self.rover.state, self.active_detour_path, v_desired=self.get_safe_cruise_speed()
                            )
                            v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                            self.rover.set_control_command(v_s, w_s)
                            return
                        else:
                            # If detour cannot be planned forward, unfreeze / reverse escape away from the wall
                            v_esc, w_esc = self.compute_emergency_evasion_command()
                            self.rover.set_control_command(v_esc, w_esc)
                            return
                    self.rover.set_control_command(v_s, w_s)

            else:
                # Nominal path following honoring user's rover.v_max
                self.fsm.transition_to(NavigationState.PATH_FOLLOWING, self.sim_time, "Following path")
                v_cmd, w_cmd, _, _, _ = self.path_tracker.compute_control(self.rover.state, self.global_path, v_desired=self.get_safe_cruise_speed())
                v_s, w_s = self.apply_safety_barriers(v_cmd, w_cmd)
                self.rover.set_control_command(v_s, w_s)

    def get_telemetry(self) -> Dict[str, Any]:
        """Assembles comprehensive live simulation telemetry."""
        return {
            "sim_time": round(self.sim_time, 2),
            "step_count": self.step_count,
            "algorithm": self.algorithm_id,
            "state": self.fsm.current_state.value,
            "rover": self.rover.state.to_dict(),
            "min_clearance_observed": round(self.min_clearance_observed, 3),
            "is_deviated": self.deviation_detector.is_deviated,
            "max_deviation": round(self.deviation_detector.max_deviation, 3),
            "current_deviation": round(self.deviation_detector.current_deviation, 3),
            "goal_reached": self.goal_reached,
            "collision_occurred": self.collision_occurred,
            "emergency_stops": self.emergency_stop_count,
            "target_switches": self.stability_manager.target_switch_count,
            "switches_prevented": self.stability_manager.unnecessary_switches_prevented,
            "active_target": self.active_recovery_candidate.to_dict() if self.active_recovery_candidate else None,
            "num_candidates": len(self.all_candidates),
            "decision_reason": self.last_decision_reason,
            "path_blocked_unsolvable": self.path_blocked_unsolvable
        }

    def reset(self) -> None:
        """Resets the simulator."""
        self.sim_time = 0.0
        self.step_count = 0
        self.is_finished = False
        self.goal_reached = False
        self.collision_occurred = False
        self.emergency_stop_count = 0
        self.min_clearance_observed = float("inf")
        self.fsm.reset(NavigationState.INITIALIZATION)
        self.rover.reset()
        for obs in self.dynamic_obstacles:
            obs.reset()
        self.tracker.reset()
        self.reliability_monitor.reset()
        self.deviation_detector.reset_all()
        self.stability_manager.reset()
        self.recovery_executor.reset()
        self.all_candidates.clear()
        self.active_recovery_candidate = None
        self.last_decision_reason = "RESET"
        self.current_episode_id = 0
        self.departure_points.clear()
        self.trail_episodes = [(self.rover.state.x, self.rover.state.y, 0)]
        self.was_deviated = False
        self.in_active_deviation_episode = False
        self.active_detour_path = None
        self.path_blocked_unsolvable = False
        self.stall_pos = (self.rover.state.x, self.rover.state.y)
        self.stall_check_time = 0.0
        self.zero_speed_timer = 0.0
        self.corner_escape_timer = 0.0
        self.corner_escape_w = 0.0
        self.corridor_evasion_active = False
        self.corridor_phase = None
        self.corridor_hold_timer = 0.0
        self.corridor_sidestep_target = None
        self.corridor_threat_obs_id = None
