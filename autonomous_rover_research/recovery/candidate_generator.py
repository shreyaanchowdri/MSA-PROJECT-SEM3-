"""
Candidate recovery point generation along the remaining global path.
"""

from typing import List, Tuple, Dict, Any, Optional
import numpy as np
from ..planning.global_planner import GlobalPath
from ..simulation.rover import RoverState


class RecoveryCandidate:
    """Represents a candidate rejoining waypoint along the global path."""

    def __init__(
        self,
        index: int,
        position: Tuple[float, float],
        progress_s: float,
        heading: float,
        dist_to_rover: float,
        heading_diff: float,
        est_arrival_time: float
    ):
        self.index = int(index)
        self.position = position
        self.x = position[0]
        self.y = position[1]
        self.progress_s = float(progress_s)
        self.heading = float(heading)
        self.dist_to_rover = float(dist_to_rover)
        self.heading_diff = float(heading_diff)
        self.est_arrival_time = float(est_arrival_time)

        # Evaluation results
        self.is_feasible = False
        self.rejection_reason = ""

        # Cost components
        self.cost_distance = 0.0
        self.cost_risk = 0.0
        self.cost_uncertainty = 0.0
        self.cost_progress = 0.0
        self.cost_switching = 0.0
        self.total_cost = float("inf")

    def to_dict(self) -> Dict[str, Any]:
        return {
            "index": self.index,
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "progress_s": round(self.progress_s, 2),
            "dist_to_rover": round(self.dist_to_rover, 2),
            "heading_diff_deg": round(np.degrees(self.heading_diff), 1),
            "est_arrival_tau": round(self.est_arrival_time, 2),
            "is_feasible": self.is_feasible,
            "rejection_reason": self.rejection_reason,
            "cost_distance": round(self.cost_distance, 3),
            "cost_risk": round(self.cost_risk, 3),
            "cost_uncertainty": round(self.cost_uncertainty, 3),
            "cost_progress": round(self.cost_progress, 3),
            "cost_switching": round(self.cost_switching, 3),
            "total_cost": round(self.total_cost, 3) if self.is_feasible else None
        }


class RecoveryCandidateGenerator:
    """
    Samples discrete forward recovery candidates along the remaining global route.
    """

    def __init__(
        self,
        search_distance: float = 12.0,
        min_progress_delta: float = 5.0,
        candidate_spacing: float = 1.0,
        nominal_recovery_speed: float = 1.0
    ):
        self.search_distance = float(search_distance)
        self.min_progress_delta = float(min_progress_delta)
        self.candidate_spacing = float(candidate_spacing)
        self.nominal_speed = max(0.2, float(nominal_recovery_speed))

    def generate_candidates(
        self,
        rover_state: RoverState,
        path: GlobalPath,
        departure_s: float,
        current_s: Optional[float] = None,
        env: Optional[Any] = None,
        dynamic_obstacles: Optional[List[Any]] = None,
        direct_goal_radius: float = 7.5
    ) -> List[RecoveryCandidate]:
        """
        Samples candidate waypoints along path starting at least min_progress_delta (>= 5.0m default) ahead,
        enforcing strictly monotonic forward progress past the rover's current path projection.
        Rejects any candidate that:
          - Has static wall/pillar edge clearance < 2.2m.
          - Lacks a 5.0m clear runway immediately ahead of p* along the Cyan path.
          - Has dynamic obstacles within 3.5m currently or at arrival time tau_arr, or blocking the 4.0m Cyan segment ahead.
        Directly selects Goal G if within 6.0m of the goal or if the intermediate path is obstructed.
        """
        candidates: List[RecoveryCandidate] = []
        goal_pt = path.waypoints[-1]
        dist_to_goal = float(np.hypot(goal_pt[0] - rover_state.x, goal_pt[1] - rover_state.y))

        # Enforce strictly monotonic forward progress beyond both departure_s and current_s
        base_s = float(departure_s)
        if current_s is not None:
            base_s = max(base_s, float(current_s))

        rem_path = path.total_length - base_s

        # Helper to check static obstacle clearance >= 2.2m (exact signed edge distance)
        def is_static_clear(px: float, py: float, min_clearance: float = 2.2) -> bool:
            if env is None or not hasattr(env, 'static_obstacles') or len(env.static_obstacles) == 0:
                return True
            d_obs = min((obs.distance_to_point(px, py) for obs in env.static_obstacles), default=float("inf"))
            return d_obs >= min_clearance

        # Helper to verify >= 5.0m clear runway immediately ahead of candidate along Cyan route
        def has_clear_runway(cand_s: float, runway_len: float = 5.0) -> bool:
            if env is None or not hasattr(env, 'static_obstacles') or len(env.static_obstacles) == 0:
                return True
            end_runway = min(path.total_length, cand_s + runway_len)
            if end_runway <= cand_s:
                return is_static_clear(*path.get_point_at_s(cand_s), min_clearance=1.5)
            s_samples = np.linspace(cand_s, end_runway, max(5, int((end_runway - cand_s) / 0.5) + 1))
            for s_val in s_samples:
                pt_chk = path.get_point_at_s(s_val)
                req_clr = 1.5 if (path.total_length - s_val) < 0.5 else 2.2
                if not is_static_clear(pt_chk[0], pt_chk[1], min_clearance=req_clr):
                    return False
            return True

        # Helper to check dynamic obstacle separation (>= 3.5m, >= 4.5m if Unpredictable)
        def is_dynamic_clear(px: float, py: float, tau: float, cand_s: float) -> bool:
            if not dynamic_obstacles:
                return True
            for obs in dynamic_obstacles:
                is_unpred = (
                    getattr(obs, 'pattern', '') in ('random', 'unpredictable') or
                    getattr(obs, 'is_unpredictable', False)
                )
                min_cand_sep = 4.5 if is_unpred else 3.5

                # Current proximity
                d_curr = float(np.hypot(px - obs.x, py - obs.y))
                if d_curr < min_cand_sep:
                    return False
                # Predicted proximity at tau
                pred_ox = obs.x + getattr(obs, 'vx', 0.0) * tau
                pred_oy = obs.y + getattr(obs, 'vy', 0.0) * tau
                d_arr = float(np.hypot(px - pred_ox, py - pred_oy))
                if d_arr < min_cand_sep:
                    return False
                # 4.0m Cyan segment following candidate
                s_seg_end = min(path.total_length, cand_s + 4.0)
                for s_fwd in np.linspace(cand_s, s_seg_end, 5):
                    pt_fwd = path.get_point_at_s(s_fwd)
                    d_fwd = float(np.hypot(pt_fwd[0] - pred_ox, pt_fwd[1] - pred_oy))
                    if d_fwd < 2.0:
                        return False
            return True

        # Directly select Goal G only within direct_goal_radius (1.0m in M4 simulation, 7.5m standalone default)
        if dist_to_goal <= direct_goal_radius or (rem_path <= direct_goal_radius and dist_to_goal <= direct_goal_radius + 0.5):
            if is_static_clear(goal_pt[0], goal_pt[1], min_clearance=1.5):
                tau = dist_to_goal / self.nominal_speed
                if is_dynamic_clear(goal_pt[0], goal_pt[1], tau, path.total_length):
                    req_th = float(np.arctan2(goal_pt[1] - rover_state.y, goal_pt[0] - rover_state.x))
                    th_diff = abs(RoverState._wrap_to_pi(req_th - rover_state.theta))
                    cand = RecoveryCandidate(
                        index=len(path.waypoints) - 1,
                        position=goal_pt,
                        progress_s=path.total_length,
                        heading=path.get_heading_at_s(path.total_length),
                        dist_to_rover=dist_to_goal,
                        heading_diff=th_diff,
                        est_arrival_time=tau
                    )
                    cand.is_feasible = True
                    return [cand]

        start_s = base_s + self.min_progress_delta
        if start_s > path.total_length - 1.2 and dist_to_goal > direct_goal_radius and rem_path > 1.2:
            # Within last 5m of path yet >1m from Goal: still rejoin initial Cyan path before Goal G
            start_s = min(path.total_length - 1.0, base_s + 1.2)
        end_s = min(path.total_length, base_s + self.search_distance)

        sample_s = np.arange(start_s, end_s + 1e-4, self.candidate_spacing)
        for idx, s in enumerate(sample_s):
            if s > end_s:
                break
            pt = path.get_point_at_s(s)

            # Skip candidates within 2.2m of any static obstacle or lacking 5.0m runway
            if not is_static_clear(pt[0], pt[1], min_clearance=2.2):
                continue
            if not has_clear_runway(float(s), runway_len=5.0):
                continue

            dist = float(np.hypot(pt[0] - rover_state.x, pt[1] - rover_state.y))
            tau = dist / self.nominal_speed

            # Skip candidates failing dynamic obstacle clearance
            if not is_dynamic_clear(pt[0], pt[1], tau, float(s)):
                continue

            req_th = float(np.arctan2(pt[1] - rover_state.y, pt[0] - rover_state.x))
            th_diff = abs(RoverState._wrap_to_pi(req_th - rover_state.theta))

            cand = RecoveryCandidate(
                index=len(candidates),
                position=pt,
                progress_s=float(s),
                heading=path.get_heading_at_s(s),
                dist_to_rover=dist,
                heading_diff=th_diff,
                est_arrival_time=tau
            )
            candidates.append(cand)
            if len(candidates) >= 12:
                break

        # If obstacles blocked all candidates in nominal window, scan forward past obstacle
        if not candidates:
            forward_scan = np.arange(end_s + self.candidate_spacing, path.total_length + 1e-4, self.candidate_spacing)
            for s in forward_scan:
                pt = path.get_point_at_s(s)
                req_clr = 1.5 if (path.total_length - s) < 0.5 else 2.2
                if is_static_clear(pt[0], pt[1], min_clearance=req_clr) and has_clear_runway(float(s), runway_len=3.0):
                    dist = float(np.hypot(pt[0] - rover_state.x, pt[1] - rover_state.y))
                    tau = dist / self.nominal_speed
                    if not is_dynamic_clear(pt[0], pt[1], tau, float(s)):
                        continue
                    req_th = float(np.arctan2(pt[1] - rover_state.y, pt[0] - rover_state.x))
                    th_diff = abs(RoverState._wrap_to_pi(req_th - rover_state.theta))
                    cand = RecoveryCandidate(
                        index=len(candidates),
                        position=pt,
                        progress_s=float(s),
                        heading=path.get_heading_at_s(s),
                        dist_to_rover=dist,
                        heading_diff=th_diff,
                        est_arrival_time=tau
                    )
                    candidates.append(cand)
                    if len(candidates) >= 6:
                        break

        # Fallback to Goal G if all intermediate candidates were blocked by obstacles
        if not candidates and is_static_clear(goal_pt[0], goal_pt[1], min_clearance=1.5):
            tau = dist_to_goal / self.nominal_speed
            if is_dynamic_clear(goal_pt[0], goal_pt[1], tau, path.total_length):
                req_th = float(np.arctan2(goal_pt[1] - rover_state.y, goal_pt[0] - rover_state.x))
                th_diff = abs(RoverState._wrap_to_pi(req_th - rover_state.theta))
                cand = RecoveryCandidate(
                    index=len(path.waypoints) - 1,
                    position=goal_pt,
                    progress_s=path.total_length,
                    heading=path.get_heading_at_s(path.total_length),
                    dist_to_rover=dist_to_goal,
                    heading_diff=th_diff,
                    est_arrival_time=tau
                )
                cand.is_feasible = True
                candidates.append(cand)

        return candidates
