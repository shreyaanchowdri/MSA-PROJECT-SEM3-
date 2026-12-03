"""
Dynamic obstacle models, trajectory generators, and kinematics.
"""

from typing import List, Tuple, Dict, Any, Optional
import numpy as np


class DynamicObstacle:
    """
    Represents a moving obstacle with configurable trajectory patterns:
    - straight_line (arbitrary heading)
    - horizontal
    - vertical
    - circular
    - sinusoidal
    - crossing
    - waypoints
    - random (Brownian)
    """

    def __init__(
        self,
        obstacle_id: int,
        x: float,
        y: float,
        radius: float = 0.6,
        pattern: str = "straight_line",
        speed: float = 0.8,
        direction_rad: float = 0.0,
        params: Optional[Dict[str, Any]] = None
    ):
        self.id = obstacle_id
        self.radius = float(radius)
        self.pattern = pattern
        self.speed = float(speed)
        self.direction = float(direction_rad)
        self.params = params or {}

        # Initial baseline coordinates
        self.initial_x = float(x)
        self.initial_y = float(y)
        self.initial_speed = float(speed)
        self.initial_direction = float(direction_rad)

        # Current state
        self.x = float(x)
        self.y = float(y)
        self.vx = float(speed * np.cos(direction_rad))
        self.vy = float(speed * np.sin(direction_rad))
        self.time = 0.0

        # Pattern-specific attributes
        self._setup_pattern_defaults()

        # History tracking
        self.history: List[Tuple[float, float, float]] = [(self.time, self.x, self.y)]

    def _setup_pattern_defaults(self) -> None:
        if self.pattern == "horizontal":
            self.direction = 0.0 if self.params.get("go_right", True) else np.pi
            self.vx = self.speed if self.params.get("go_right", True) else -self.speed
            self.vy = 0.0
        elif self.pattern == "vertical":
            self.direction = np.pi / 2.0 if self.params.get("go_up", True) else -np.pi / 2.0
            self.vx = 0.0
            self.vy = self.speed if self.params.get("go_up", True) else -self.speed
        elif self.pattern == "circular":
            self.center_x = self.params.get("center_x", self.initial_x)
            self.center_y = self.params.get("center_y", self.initial_y)
            self.orbit_radius = self.params.get("orbit_radius", 4.0)
            self.angular_speed = self.speed / max(0.1, self.orbit_radius)
            self.current_angle = self.params.get("start_angle", 0.0)
            self.x = self.center_x + self.orbit_radius * np.cos(self.current_angle)
            self.y = self.center_y + self.orbit_radius * np.sin(self.current_angle)
        elif self.pattern == "sinusoidal":
            self.amplitude = self.params.get("amplitude", 3.0)
            self.wavelength = self.params.get("wavelength", 10.0)
            self.freq = (2.0 * np.pi * self.speed) / max(0.1, self.wavelength)
            self.base_axis = self.params.get("axis", "x")  # moves along x, oscillates along y
            self.phase = self.params.get("phase", 0.0)
        elif self.pattern == "waypoints":
            self.waypoints = self.params.get("waypoints", [(self.initial_x, self.initial_y)])
            self.current_wp_idx = 0
        elif self.pattern == "random":
            self.turn_rate = self.params.get("turn_rate", 0.3)
            self.rng = np.random.default_rng(self.params.get("seed", 42 + self.id))
        elif self.pattern == "gradual_change":
            self.turn_rate = float(self.params.get("turn_rate", 0.12))
            self.accel = float(self.params.get("accel", 0.04))
            self.min_speed = float(self.params.get("min_speed", 0.4))
            self.max_speed = float(self.params.get("max_speed", 1.5))
        elif self.pattern == "sudden_change":
            self.event_time = float(self.params.get("event_time", 3.0))
            self.change_type = self.params.get("change_type", "reverse_and_accel")
            self.speed_multiplier = float(self.params.get("speed_multiplier", 1.5))
            self.triggered = False

    def reset(self) -> None:
        """Resets obstacle state to original initial conditions."""
        self.x = self.initial_x
        self.y = self.initial_y
        self.time = 0.0
        self.speed = float(self.initial_speed)
        self.direction = float(self.initial_direction)
        self.triggered = False
        self._setup_pattern_defaults()
        self.vx = float(self.speed * np.cos(self.direction))
        self.vy = float(self.speed * np.sin(self.direction))
        self.history = [(self.time, self.x, self.y)]

    def step(self, dt: float, env_bounds: Optional[Tuple[float, float]] = None) -> Tuple[float, float]:
        """Advances obstacle position by dt according to its motion model."""
        self.time += dt

        if self.pattern == "straight_line" or self.pattern == "crossing":
            self.x += self.vx * dt
            self.y += self.vy * dt

        elif self.pattern == "horizontal":
            self.x += self.vx * dt
            if env_bounds:
                max_x = env_bounds[0]
                if self.x > max_x - self.radius and self.vx > 0:
                    self.vx = -self.vx
                    self.direction = np.pi
                elif self.x < self.radius and self.vx < 0:
                    self.vx = -self.vx
                    self.direction = 0.0

        elif self.pattern == "vertical":
            self.y += self.vy * dt
            if env_bounds:
                max_y = env_bounds[1]
                if self.y > max_y - self.radius and self.vy > 0:
                    self.vy = -self.vy
                    self.direction = -np.pi / 2.0
                elif self.y < self.radius and self.vy < 0:
                    self.vy = -self.vy
                    self.direction = np.pi / 2.0

        elif self.pattern == "circular":
            self.current_angle += self.angular_speed * dt
            self.x = self.center_x + self.orbit_radius * np.cos(self.current_angle)
            self.y = self.center_y + self.orbit_radius * np.sin(self.current_angle)
            self.vx = -self.orbit_radius * self.angular_speed * np.sin(self.current_angle)
            self.vy = self.orbit_radius * self.angular_speed * np.cos(self.current_angle)

        elif self.pattern == "sinusoidal":
            if self.base_axis == "x":
                self.x += self.speed * dt
                self.y = self.initial_y + self.amplitude * np.sin(self.freq * self.time + self.phase)
                self.vx = self.speed
                self.vy = self.amplitude * self.freq * np.cos(self.freq * self.time + self.phase)
            else:
                self.y += self.speed * dt
                self.x = self.initial_x + self.amplitude * np.sin(self.freq * self.time + self.phase)
                self.vy = self.speed
                self.vx = self.amplitude * self.freq * np.cos(self.freq * self.time + self.phase)

        elif self.pattern == "waypoints":
            if len(self.waypoints) > 1:
                target_wp = self.waypoints[self.current_wp_idx]
                dx = target_wp[0] - self.x
                dy = target_wp[1] - self.y
                dist = np.hypot(dx, dy)
                if dist < 0.3:
                    self.current_wp_idx = (self.current_wp_idx + 1) % len(self.waypoints)
                    target_wp = self.waypoints[self.current_wp_idx]
                    dx = target_wp[0] - self.x
                    dy = target_wp[1] - self.y
                    dist = np.hypot(dx, dy)

                if dist > 0.01:
                    self.vx = self.speed * (dx / dist)
                    self.vy = self.speed * (dy / dist)
                    self.x += self.vx * dt
                    self.y += self.vy * dt

        elif self.pattern == "random":
            # Brownian angular drift
            angle_jitter = float(self.rng.normal(0.0, self.turn_rate * dt))
            self.direction += angle_jitter
            self.vx = self.speed * np.cos(self.direction)
            self.vy = self.speed * np.sin(self.direction)
            self.x += self.vx * dt
            self.y += self.vy * dt

            # Soft boundary avoidance
            if env_bounds:
                w, h = env_bounds
                margin = self.radius + 1.0
                if self.x < margin and self.vx < 0:
                    self.direction = float(np.pi - self.direction)
                elif self.x > w - margin and self.vx > 0:
                    self.direction = float(np.pi - self.direction)
                if self.y < margin and self.vy < 0:
                    self.direction = float(-self.direction)
                elif self.y > h - margin and self.vy > 0:
                    self.direction = float(-self.direction)

        elif self.pattern == "gradual_change":
            self.direction += self.turn_rate * dt
            self.speed = float(np.clip(self.speed + self.accel * dt, self.min_speed, self.max_speed))
            self.vx = float(self.speed * np.cos(self.direction))
            self.vy = float(self.speed * np.sin(self.direction))
            self.x += self.vx * dt
            self.y += self.vy * dt

        elif self.pattern == "sudden_change":
            if self.time >= self.event_time and not getattr(self, "triggered", False):
                self.triggered = True
                if "reverse" in self.change_type:
                    self.direction = float((self.direction + np.pi) % (2.0 * np.pi))
                if "accel" in self.change_type:
                    self.speed = min(2.0, self.speed * self.speed_multiplier)
                self.vx = float(self.speed * np.cos(self.direction))
                self.vy = float(self.speed * np.sin(self.direction))
            self.x += self.vx * dt
            self.y += self.vy * dt

        # Boundary bounce check if not handled
        if env_bounds and self.pattern in ("straight_line", "crossing", "gradual_change", "sudden_change"):
            w, h = env_bounds
            if (self.x <= self.radius and self.vx < 0) or (self.x >= w - self.radius and self.vx > 0):
                self.vx = -self.vx
            if (self.y <= self.radius and self.vy < 0) or (self.y >= h - self.radius and self.vy > 0):
                self.vy = -self.vy

        self.history.append((self.time, self.x, self.y))
        if len(self.history) > 2000:
            self.history = self.history[-1000:]
        return (self.x, self.y)

    def get_ground_truth_future(self, horizon: float, dt_sub: float = 0.2) -> List[Tuple[float, float]]:
        """Computes true future trajectory (for evaluation against Kalman filter predictions)."""
        future = []
        steps = int(np.ceil(horizon / dt_sub))
        sim_t = self.time
        sim_x = self.x
        sim_y = self.y
        sim_angle = self.current_angle if self.pattern == "circular" else 0.0

        for _ in range(steps):
            sim_t += dt_sub
            if self.pattern == "circular":
                sim_angle += self.angular_speed * dt_sub
                fx = self.center_x + self.orbit_radius * np.cos(sim_angle)
                fy = self.center_y + self.orbit_radius * np.sin(sim_angle)
            elif self.pattern == "sinusoidal":
                if self.base_axis == "x":
                    fx = sim_x + self.speed * dt_sub
                    fy = self.initial_y + self.amplitude * np.sin(self.freq * sim_t + self.phase)
                    sim_x = fx
                else:
                    fy = sim_y + self.speed * dt_sub
                    fx = self.initial_x + self.amplitude * np.sin(self.freq * sim_t + self.phase)
                    sim_y = fy
            elif self.pattern == "gradual_change":
                sim_dir = self.direction + getattr(self, "turn_rate", 0.12) * (sim_t - self.time)
                sim_spd = float(np.clip(self.speed + getattr(self, "accel", 0.04) * (sim_t - self.time), getattr(self, "min_speed", 0.4), getattr(self, "max_speed", 1.5)))
                fx = sim_x + sim_spd * np.cos(sim_dir) * dt_sub
                fy = sim_y + sim_spd * np.sin(sim_dir) * dt_sub
                sim_x = fx
                sim_y = fy
            else:
                # Linear approximation for other modes
                fx = sim_x + self.vx * dt_sub
                fy = sim_y + self.vy * dt_sub
                sim_x = fx
                sim_y = fy
            future.append((fx, fy))
        return future
