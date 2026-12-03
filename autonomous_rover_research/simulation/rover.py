"""
Rover kinematic state, actuation constraints, and numerical integration.
"""

from typing import Tuple, List, Dict, Any, Optional
import numpy as np


class RoverState:
    """Encapsulates the instantaneous pose, velocities, and acceleration of the rover."""

    def __init__(
        self,
        x: float = 0.0,
        y: float = 0.0,
        theta: float = 0.0,
        v: float = 0.0,
        w: float = 0.0,
        time: float = 0.0
    ):
        self.x = float(x)
        self.y = float(y)
        self.theta = float(self._wrap_to_pi(theta))
        self.v = float(v)
        self.w = float(w)
        self.time = float(time)

    @staticmethod
    def _wrap_to_pi(angle: float) -> float:
        """Wraps angle to [-pi, pi)."""
        return (angle + np.pi) % (2.0 * np.pi) - np.pi

    def to_dict(self) -> Dict[str, float]:
        return {
            "x": self.x,
            "y": self.y,
            "theta": self.theta,
            "v": self.v,
            "w": self.w,
            "time": self.time
        }


class Rover:
    """
    Unicycle kinematic mobile robot with realistic acceleration limits,
    velocity clipping, and trajectory history tracking.
    """

    def __init__(
        self,
        radius: float = 0.45,
        v_max: float = 1.5,
        v_min: float = -1.5,
        w_max: float = 1.2,
        a_max: float = 0.8,
        alpha_max: float = 1.5,
        x0: float = 5.0,
        y0: float = 5.0,
        theta0: float = 0.0
    ):
        self.radius = float(radius)
        self.v_max = float(v_max)
        self.v_min = float(v_min)
        self.w_max = float(w_max)
        self.a_max = float(a_max)
        self.alpha_max = float(alpha_max)

        # Initial values for reset
        self._init_x = float(x0)
        self._init_y = float(y0)
        self._init_theta = float(theta0)

        # Active state
        self.state = RoverState(x=x0, y=y0, theta=theta0, v=0.0, w=0.0, time=0.0)

        # Control target commands
        self.target_v = 0.0
        self.target_w = 0.0

        # Trajectory recording
        self.history: List[RoverState] = [RoverState(x0, y0, theta0, 0.0, 0.0, 0.0)]
        self.total_distance = 0.0

    def reset(
        self,
        x: Optional[float] = None,
        y: Optional[float] = None,
        theta: Optional[float] = None
    ) -> None:
        """Resets the rover state to specified pose or initial default."""
        rx = self._init_x if x is None else float(x)
        ry = self._init_y if y is None else float(y)
        rtheta = self._init_theta if theta is None else float(theta)

        self.state = RoverState(x=rx, y=ry, theta=rtheta, v=0.0, w=0.0, time=0.0)
        self.target_v = 0.0
        self.target_w = 0.0
        self.history = [RoverState(rx, ry, rtheta, 0.0, 0.0, 0.0)]
        self.total_distance = 0.0

    def set_control_command(self, v_cmd: float, w_cmd: float) -> None:
        """Sets desired target velocities, clamped to maximum operational limits."""
        self.target_v = float(np.clip(v_cmd, self.v_min, self.v_max))
        self.target_w = float(np.clip(w_cmd, -self.w_max, self.w_max))

    def step(self, dt: float) -> RoverState:
        """
        Advances rover kinematics by dt using acceleration limits and
        predictor-corrector Runge-Kutta numerical integration.
        """
        # Linear acceleration limiting
        dv = self.target_v - self.state.v
        max_dv = self.a_max * dt
        actual_dv = float(np.clip(dv, -max_dv, max_dv))
        new_v = float(np.clip(self.state.v + actual_dv, self.v_min, self.v_max))

        # Angular acceleration limiting
        dw = self.target_w - self.state.w
        max_dw = self.alpha_max * dt
        actual_dw = float(np.clip(dw, -max_dw, max_dw))
        new_w = float(np.clip(self.state.w + actual_dw, -self.w_max, self.w_max))

        # RK2 (Midpoint / Predictor-Corrector) kinematic integration
        # State: x, y, theta
        # dx/dt = v*cos(theta), dy/dt = v*sin(theta), dtheta/dt = w
        v_avg = 0.5 * (self.state.v + new_v)
        w_avg = 0.5 * (self.state.w + new_w)

        mid_theta = self.state.theta + 0.5 * w_avg * dt
        dx = v_avg * np.cos(mid_theta) * dt
        dy = v_avg * np.sin(mid_theta) * dt
        dtheta = w_avg * dt

        # Keep rover physically bounded inside the 50x50m environment
        new_x = float(np.clip(self.state.x + dx, self.radius + 0.05, 50.0 - (self.radius + 0.05)))
        new_y = float(np.clip(self.state.y + dy, self.radius + 0.05, 50.0 - (self.radius + 0.05)))
        new_theta = RoverState._wrap_to_pi(self.state.theta + dtheta)
        new_time = self.state.time + dt

        self.total_distance += float(np.hypot(dx, dy))

        self.state = RoverState(
            x=new_x,
            y=new_y,
            theta=new_theta,
            v=new_v,
            w=new_w,
            time=new_time
        )
        self.history.append(self.state)
        if len(self.history) > 10000:
            self.history = self.history[::2]
        return self.state

    def get_forward_projection(self, horizon: float, dt_sub: float = 0.1) -> List[Tuple[float, float]]:
        """Projects future positions assuming current velocities maintained."""
        pts = []
        curr_x = self.state.x
        curr_y = self.state.y
        curr_th = self.state.theta
        steps = int(np.ceil(horizon / dt_sub))
        for _ in range(steps):
            curr_th = RoverState._wrap_to_pi(curr_th + self.state.w * dt_sub)
            curr_x += self.state.v * np.cos(curr_th) * dt_sub
            curr_y += self.state.v * np.sin(curr_th) * dt_sub
            pts.append((curr_x, curr_y))
        return pts
