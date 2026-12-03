"""
Dynamic Window Approach (DWA) for local reactive obstacle avoidance.
"""

from typing import Tuple, List, Optional, Dict, Any
import math
import numpy as np
from ..simulation.rover import RoverState, Rover
from ..simulation.environment import Environment
from ..simulation.obstacles import DynamicObstacle


class DWALocalPlanner:
    """
    Standard Dynamic Window Approach (Fox et al., 1997) with kinematic window
    sampling, obstacle clearance evaluation, target heading, and global path pull.
    """

    def __init__(
        self,
        v_samples: int = 10,
        w_samples: int = 15,
        sim_time: float = 2.0,
        sim_step: float = 0.2,
        w_heading: float = 0.25,
        w_clearance: float = 0.40,
        w_velocity: float = 0.20,
        w_path_pull: float = 0.15
    ):
        self.v_samples = v_samples
        self.w_samples = w_samples
        self.sim_time = sim_time
        self.sim_step = sim_step

        self.w_heading = w_heading
        self.w_clearance = w_clearance
        self.w_velocity = w_velocity
        self.w_path_pull = w_path_pull

    def plan_velocity(
        self,
        rover: Rover,
        target_point: Tuple[float, float],
        env: Environment,
        dynamic_obstacles: List[DynamicObstacle],
        dt: float,
        guide_path_pt: Optional[Tuple[float, float]] = None,
        evasive_flank_dir: float = 0.0,
        allow_reverse: bool = False,
        forward_ref_heading: Optional[float] = None
    ) -> Tuple[float, float, bool]:
        """
        Samples kinematic dynamic window and selects optimal (v, w).
        Enforces forward-only sampling in open terrain (allow_reverse=False) and
        respects forward_ref_heading progress cone to prevent retrograde turning.
        Returns:
            v_opt: best linear speed
            w_opt: best angular speed
            is_safe: False if all sampled trajectories collide (demanding safe stop)
        """
        # 1. Compute Dynamic Window over planning lookahead horizon
        horizon_t = min(self.sim_time, 1.2)
        v_low_bound = rover.v_min if allow_reverse else 0.0
        v_min_window = max(v_low_bound, rover.state.v - rover.a_max * horizon_t)
        v_max_window = min(rover.v_max, rover.state.v + rover.a_max * horizon_t)

        w_min_window = max(-rover.w_max, rover.state.w - rover.alpha_max * horizon_t)
        w_max_window = min(rover.w_max, rover.state.w + rover.alpha_max * horizon_t)

        v_candidates = np.linspace(v_min_window, v_max_window, self.v_samples)
        w_candidates = np.linspace(w_min_window, w_max_window, self.w_samples)

        best_score = -float("inf")
        best_v = 0.0
        best_w = 0.0
        found_safe = False

        tx, ty = target_point
        gx, gy = guide_path_pt if guide_path_pt else target_point

        # Terminal Goal-Capture Override (within 3.5m with clear straight line)
        dist_to_target = float(np.hypot(tx - rover.state.x, ty - rover.state.y))
        if dist_to_target <= 3.5 and forward_ref_heading is None:
            target_line_clear = True
            for u in np.linspace(0.1, 1.0, 12):
                chk_x = rover.state.x + u * (tx - rover.state.x)
                chk_y = rover.state.y + u * (ty - rover.state.y)
                if env.get_min_static_clearance(chk_x, chk_y) - rover.radius < 0.65:
                    target_line_clear = False
                    break
                for obs in dynamic_obstacles:
                    if float(np.hypot(chk_x - obs.x, chk_y - obs.y)) - (rover.radius + obs.radius) < 0.90:
                        target_line_clear = False
                        break
                    pox = obs.x + getattr(obs, 'vx', 0.0) * 0.5
                    poy = obs.y + getattr(obs, 'vy', 0.0) * 0.5
                    if float(np.hypot(chk_x - pox, chk_y - poy)) - (rover.radius + obs.radius) < 0.90:
                        target_line_clear = False
                        break
                if not target_line_clear:
                    break

            if target_line_clear:
                target_ang = float(np.arctan2(ty - rover.state.y, tx - rover.state.x))
                yaw_e = RoverState._wrap_to_pi(target_ang - rover.state.theta)
                w_opt = float(np.clip(2.5 * yaw_e, -rover.w_max, rover.w_max))
                v_opt = min(rover.v_max, max(0.6, dist_to_target))
                if abs(yaw_e) > 0.35:
                    v_opt *= max(0.35, float(np.cos(yaw_e)))
                return v_opt, w_opt, True

        curr_ref_err = abs(RoverState._wrap_to_pi(rover.state.theta - forward_ref_heading)) if forward_ref_heading is not None else 0.0

        for v in v_candidates:
            if not allow_reverse and v < 0.0:
                continue
            for w in w_candidates:
                if v < 0:
                    # Check immediate proximity behind/beside rover (< 1.6m)
                    rear_blocked = False
                    for obs in dynamic_obstacles:
                        dx = obs.x - rover.state.x
                        dy = obs.y - rover.state.y
                        dist_o = float(np.hypot(dx, dy)) - (rover.radius + obs.radius)
                        cos_b = (dx * math.cos(rover.state.theta) + dy * math.sin(rover.state.theta)) / max(0.01, float(np.hypot(dx, dy)))
                        if cos_b <= 0.25 and dist_o < 1.6:
                            rear_blocked = True
                            break
                    if rear_blocked:
                        continue

                # Rollout trajectory
                traj = self._predict_trajectory(rover.state, v, w)
                end_x, end_y, end_theta = traj[-1]
                end_ref_err = abs(RoverState._wrap_to_pi(end_theta - forward_ref_heading)) if forward_ref_heading is not None else 0.0

                # Check static and dynamic collisions
                min_clearance = self._eval_clearance(traj, rover.radius, env, dynamic_obstacles, is_reversing=(v < 0))
                if min_clearance < 0.0:
                    continue  # Collision detected

                found_safe = True

                # Heading score (alignment with target at end of trajectory)
                target_angle = float(np.arctan2(ty - end_y, tx - end_x))
                angle_diff = abs(RoverState._wrap_to_pi(target_angle - end_theta))
                score_heading = float(np.pi - angle_diff) / np.pi  # [0, 1]

                # Clearance score (capped at 4.0 meters)
                score_clearance = min(1.0, min_clearance / 4.0)

                # Velocity score (favor forward speed when safe)
                score_vel = (v - v_low_bound) / max(0.1, rover.v_max - v_low_bound)

                # Path pull score (suspended during active evasive flank dodging)
                dist_to_path = float(np.hypot(end_x - gx, end_y - gy))
                score_path_pull = float(np.exp(-dist_to_path / 5.0)) if evasive_flank_dir == 0.0 else 0.0

                # Forward Progress Heading Cone Enforcement (prevents retrograde 180-deg turning)
                score_forward_cone = 0.0
                if forward_ref_heading is not None:
                    if end_ref_err > 1.31 and end_ref_err > curr_ref_err + 0.05:
                        score_forward_cone = -4.0 - (end_ref_err - 1.31) * 2.0
                    elif end_ref_err <= 1.25:
                        score_forward_cone = 0.45 * float(np.cos(end_ref_err))

                # Evasive flank score: steers gently toward open flank without over-spinning past forward cone
                flank_yaw_diff = RoverState._wrap_to_pi(target_angle - rover.state.theta)
                flank_needed = 1.0 if (evasive_flank_dir * flank_yaw_diff > 0.05) else 0.0
                if forward_ref_heading is not None and end_ref_err > 1.15:
                    flank_needed = 0.0
                score_flank = evasive_flank_dir * (w / max(0.1, rover.w_max)) * 0.40 * flank_needed if evasive_flank_dir != 0.0 else 0.0

                total_score = (
                    self.w_heading * score_heading +
                    self.w_clearance * score_clearance +
                    self.w_velocity * score_vel +
                    self.w_path_pull * score_path_pull +
                    score_flank +
                    score_forward_cone
                )

                if total_score > best_score:
                    best_score = total_score
                    best_v = float(v)
                    best_w = float(w)

        if not found_safe:
            # Emergency braking
            return 0.0, 0.0, False

        return best_v, best_w, True

    def _predict_trajectory(
        self,
        initial_state: RoverState,
        v: float,
        w: float
    ) -> List[Tuple[float, float, float]]:
        """Simulates arc trajectory over horizon."""
        traj = []
        x = initial_state.x
        y = initial_state.y
        theta = initial_state.theta
        steps = int(np.ceil(self.sim_time / self.sim_step))

        for _ in range(steps):
            theta = RoverState._wrap_to_pi(theta + w * self.sim_step)
            x += v * np.cos(theta) * self.sim_step
            y += v * np.sin(theta) * self.sim_step
            traj.append((x, y, theta))

        return traj

    def _eval_clearance(
        self,
        traj: List[Tuple[float, float, float]],
        rover_radius: float,
        env: Environment,
        dynamic_obstacles: List[DynamicObstacle],
        is_reversing: bool = False
    ) -> float:
        """
        Returns minimum clearance across trajectory points.
        Returns -1.0 if any collision occurs. Enforces >= 0.60m static clearance
        and expanded dynamic safety margin when reversing.
        """
        min_dist = float("inf")

        for step_idx, (x, y, _) in enumerate(traj):
            sim_tau = (step_idx + 1) * self.sim_step

            # Static boundary/obstacle check
            static_clearance = env.get_min_static_clearance(x, y) - rover_radius
            min_static_req = 0.60 if is_reversing else 0.0
            if static_clearance < min_static_req:
                return -1.0
            min_dist = min(min_dist, static_clearance)

            # Dynamic obstacle check
            for obs in dynamic_obstacles:
                is_unpred = (
                    getattr(obs, 'pattern', '') in ('random', 'unpredictable') or
                    getattr(obs, 'is_unpredictable', False)
                )
                safe_pad = 0.45 if is_unpred else 0.25
                if is_reversing:
                    safe_pad = max(safe_pad, 0.75 if is_unpred else 0.45)
                # Linear extrapolation of obstacle position at sim_tau
                pred_ox = obs.x + getattr(obs, 'vx', 0.0) * sim_tau
                pred_oy = obs.y + getattr(obs, 'vy', 0.0) * sim_tau
                d_obs = float(np.hypot(x - pred_ox, y - pred_oy)) - (rover_radius + obs.radius + safe_pad)
                if d_obs < 0.0:
                    return -1.0
                min_dist = min(min_dist, d_obs)

        return min_dist
