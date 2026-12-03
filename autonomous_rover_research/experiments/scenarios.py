"""
Standardized benchmark scenarios for autonomous rover navigation experiments.
Covers the 18 experimental conditions required by Part 10.
"""

from typing import Dict, List, Tuple, Any, Optional
import numpy as np

from ..simulation.environment import Environment
from ..simulation.rover import Rover
from ..simulation.obstacles import DynamicObstacle
from ..planning.global_planner import GlobalPath, AStarPlanner


class ScenarioDefinition:
    """Encapsulates all components defining an experiment scenario."""

    def __init__(
        self,
        scenario_id: str,
        name: str,
        description: str,
        source: Tuple[float, float],
        destination: Tuple[float, float],
        rover_params: Optional[Dict[str, float]] = None
    ):
        self.id = scenario_id
        self.name = name
        self.description = description
        self.source = source
        self.destination = destination
        self.rover_params = rover_params or {}

    def build(self, env_dim: Tuple[float, float] = (50.0, 50.0)) -> Tuple[Environment, Rover, List[DynamicObstacle], GlobalPath]:
        """Constructs concrete simulation objects."""
        env = Environment(width=env_dim[0], height=env_dim[1], resolution=0.5)
        r_params = {
            "radius": 0.45,
            "v_max": 1.5,
            "v_min": 0.0,
            "w_max": 1.2,
            "a_max": 0.8,
            "alpha_max": 1.5,
            "x0": self.source[0],
            "y0": self.source[1],
            "theta0": float(np.arctan2(self.destination[1] - self.source[1], self.destination[0] - self.source[0]))
        }
        r_params.update(self.rover_params)
        rover = Rover(**r_params)

        dynamic_obstacles: List[DynamicObstacle] = []

        # Populate environment specific elements based on scenario ID
        if self.id == "empty":
            pass

        elif self.id == "scenario_a":
            # Scenario A — Predictable motion: Obstacle moves in a straight line at near-constant speed
            obs = DynamicObstacle(
                obstacle_id=1,
                x=14.0,
                y=36.0,
                radius=0.75,
                pattern="straight_line",
                speed=0.85,
                direction_rad=-np.pi / 4.0
            )
            dynamic_obstacles.append(obs)

        elif self.id == "scenario_b":
            # Scenario B — Gradual change: Obstacle slowly turns or changes speed
            obs = DynamicObstacle(
                obstacle_id=1,
                x=20.0,
                y=30.0,
                radius=0.75,
                pattern="gradual_change",
                speed=0.80,
                direction_rad=-np.pi / 4.0,
                params={"turn_rate": -0.08, "accel": 0.02, "min_speed": 0.5, "max_speed": 1.4}
            )
            dynamic_obstacles.append(obs)

        elif self.id == "scenario_c":
            # Scenario C — Sudden change: Obstacle reverses direction or accelerates unexpectedly
            obs = DynamicObstacle(
                obstacle_id=1,
                x=13.7,
                y=36.3,
                radius=0.75,
                pattern="sudden_change",
                speed=0.85,
                direction_rad=-np.pi / 4.0,
                params={"event_time": 15.0, "change_type": "accel", "speed_multiplier": 1.7}
            )
            dynamic_obstacles.append(obs)

        elif self.id == "scenario_d":
            # Scenario D — Multiple obstacles: Two or more moving obstacles share the rover's route
            obs1 = DynamicObstacle(
                obstacle_id=1,
                x=18.0,
                y=26.0,
                radius=0.70,
                pattern="straight_line",
                speed=0.70,
                direction_rad=-np.pi / 4.0
            )
            obs2 = DynamicObstacle(
                obstacle_id=2,
                x=36.0,
                y=36.0,
                radius=0.70,
                pattern="straight_line",
                speed=0.65,
                direction_rad=-3.0 * np.pi / 4.0  # oncoming along the diagonal route
            )
            dynamic_obstacles.extend([obs1, obs2])

        elif self.id == "static_obstacle":
            env.add_static_rectangle(20.0, 18.0, 8.0, 8.0)
            env.add_static_circle(35.0, 30.0, 3.5)

        elif self.id == "single_crossing":
            # Moving obstacle crossing global path diagonally to actively intercept rover near mid-path
            obs = DynamicObstacle(
                obstacle_id=1,
                x=15.0,
                y=35.0,
                radius=0.75,
                pattern="straight_line",
                speed=0.75,
                direction_rad=-np.pi / 4.0  # moving southeast to intercept path at (25, 25)
            )
            dynamic_obstacles.append(obs)

        elif self.id == "multiple_dynamic":
            # 3 dynamic obstacles sweeping across corridor at staggered intervals
            obs1 = DynamicObstacle(1, 12.0, 26.0, 0.65, "straight_line", 0.75, -np.pi / 4.0)
            obs2 = DynamicObstacle(2, 35.0, 15.0, 0.70, "straight_line", 0.75, 3.0 * np.pi / 4.0)
            obs3 = DynamicObstacle(3, 24.0, 44.0, 0.65, "straight_line", 0.75, -np.pi / 4.0)
            dynamic_obstacles.extend([obs1, obs2, obs3])

        elif self.id == "sudden_turn":
            # Obstacle that makes sharp angular turn midway
            obs = DynamicObstacle(1, 18.0, 32.0, 0.7, "random", 0.8, -np.pi / 3.0, {"turn_rate": 0.8, "seed": 101})
            dynamic_obstacles.append(obs)

        elif self.id == "sudden_accel":
            # High speed crossing obstacle
            obs = DynamicObstacle(1, 10.0, 35.0, 0.8, "straight_line", 1.4, -np.pi / 4.0)
            dynamic_obstacles.append(obs)

        elif self.id == "nearest_unsafe":
            # Moving obstacle lingering right behind the deviation point
            obs1 = DynamicObstacle(1, 20.0, 22.0, 1.2, "circular", 0.5, 0.0, {"center_x": 20.0, "center_y": 20.0, "orbit_radius": 2.5})
            dynamic_obstacles.append(obs1)

        elif self.id == "multi_candidate_feasible":
            # Moderate obstacles leaving multiple clear forward candidates
            obs = DynamicObstacle(1, 18.0, 26.0, 0.6, "vertical", 0.6, 0.0, {"go_up": False})
            dynamic_obstacles.append(obs)

        elif self.id == "high_uncertainty":
            # Fast drifting random obstacle
            obs = DynamicObstacle(1, 20.0, 28.0, 0.8, "random", 1.0, 0.0, {"turn_rate": 1.2, "seed": 404})
            dynamic_obstacles.append(obs)

        elif self.id == "narrow_passage":
            # Two static walls forming a narrow corridor with dynamic obstacle inside
            env.add_static_rectangle(15.0, 0.0, 14.0, 19.5)
            env.add_static_rectangle(15.0, 26.5, 14.0, 23.5)  # corridor width = 7m between y=19.5 and y=26.5
            obs = DynamicObstacle(1, 30.0, 23.0, 0.65, "horizontal", 0.60, 0.0, {"go_right": False})
            dynamic_obstacles.append(obs)

        elif self.id == "repeated_interference":
            # Obstacle 1 causes initial deviation; Obstacle 2 intercepts the recovery path
            obs1 = DynamicObstacle(1, 14.0, 26.0, 0.70, "straight_line", 0.75, -np.pi / 4.0)
            obs2 = DynamicObstacle(2, 22.0, 34.0, 0.70, "straight_line", 0.75, -np.pi / 4.0)
            dynamic_obstacles.extend([obs1, obs2])

        elif self.id == "multi_interference_dense":
            obs1 = DynamicObstacle(1, 14.0, 22.0, 0.6, "straight_line", 0.8, -np.pi / 4.0)
            obs2 = DynamicObstacle(2, 24.0, 32.0, 0.6, "vertical", 0.7, 0.0)
            obs3 = DynamicObstacle(3, 32.0, 38.0, 0.6, "horizontal", 0.8, 0.0)
            dynamic_obstacles.extend([obs1, obs2, obs3])

        elif self.id == "all_candidates_unsafe":
            # Wide obstacle covering forward route
            obs1 = DynamicObstacle(1, 22.0, 25.0, 2.0, "circular", 0.4, 0.0, {"center_x": 22.0, "center_y": 25.0, "orbit_radius": 3.0})
            dynamic_obstacles.append(obs1)

        elif self.id == "destination_blocked":
            # Moving obstacle orbiting goal
            obs = DynamicObstacle(1, 44.0, 44.0, 0.8, "circular", 0.6, 0.0, {"center_x": 45.0, "center_y": 45.0, "orbit_radius": 3.0})
            dynamic_obstacles.append(obs)

        elif self.id == "close_to_route":
            # Rover starts displaced 2m away from the direct line
            pass

        elif self.id == "drawn_path_scenario":
            env.add_static_circle(25.0, 25.0, 3.0)
            obs = DynamicObstacle(1, 20.0, 32.0, 0.6, "sinusoidal", 0.8, 0.0, {"amplitude": 3.0, "wavelength": 12.0})
            dynamic_obstacles.append(obs)

        elif self.id == "high_speed_rover":
            rover.v_max = 2.5
            rover.a_max = 1.5
            obs = DynamicObstacle(1, 18.0, 30.0, 0.8, "crossing", 1.2, -np.pi / 4.0)
            dynamic_obstacles.append(obs)

        elif self.id == "dense_obstacle_clutter":
            env.add_static_circle(12.0, 18.0, 2.0)
            env.add_static_circle(28.0, 22.0, 2.5)
            env.add_static_circle(36.0, 36.0, 2.0)
            obs1 = DynamicObstacle(1, 15.0, 25.0, 0.6, "horizontal", 0.7, 0.0)
            obs2 = DynamicObstacle(2, 25.0, 35.0, 0.6, "vertical", 0.7, 0.0)
            obs3 = DynamicObstacle(3, 30.0, 20.0, 0.6, "random", 0.6, 0.0, {"seed": 999})
            dynamic_obstacles.extend([obs1, obs2, obs3])

        # Generate initial global path using A*
        planner = AStarPlanner(env, rover_radius=rover.radius)
        path = planner.plan(self.source, self.destination)
        if path is None:
            # Fallback to direct line if empty
            path = GlobalPath([self.source, self.destination])

        return env, rover, dynamic_obstacles, path


class ScenarioRegistry:
    """Catalog of all 18 standard benchmark scenarios."""

    SCENARIOS = {
        "scenario_a": ScenarioDefinition(
            "scenario_a", "Scenario A — Predictable motion", "Obstacle moves in a straight line at near-constant speed.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "scenario_b": ScenarioDefinition(
            "scenario_b", "Scenario B — Gradual change", "Obstacle slowly turns or changes speed.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "scenario_c": ScenarioDefinition(
            "scenario_c", "Scenario C — Sudden change", "Obstacle reverses direction or accelerates unexpectedly.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "scenario_d": ScenarioDefinition(
            "scenario_d", "Scenario D — Multiple obstacles", "Two or more moving obstacles share the rover's route.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "empty": ScenarioDefinition(
            "empty", "Empty Environment", "Open 50x50m map with no obstacles.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "static_obstacle": ScenarioDefinition(
            "static_obstacle", "Static Obstacle Blockage", "Static rectangle and circle blocking direct route.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "single_crossing": ScenarioDefinition(
            "single_crossing", "Single Dynamic Crossing", "One obstacle crossing diagonal path.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "multiple_dynamic": ScenarioDefinition(
            "multiple_dynamic", "Multiple Dynamic Obstacles", "Three moving obstacles with diverse trajectories.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "sudden_turn": ScenarioDefinition(
            "sudden_turn", "Sudden Obstacle Heading Shift", "Moving obstacle abruptly altering direction.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "sudden_accel": ScenarioDefinition(
            "sudden_accel", "Sudden Obstacle Acceleration", "High-speed dynamic obstacle traversing path.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "nearest_unsafe": ScenarioDefinition(
            "nearest_unsafe", "Nearest Recovery Unsafe", "Obstacle hovers directly near departure point.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "multi_candidate_feasible": ScenarioDefinition(
            "multi_candidate_feasible", "Multiple Feasible Candidates", "Several forward candidates available.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "high_uncertainty": ScenarioDefinition(
            "high_uncertainty", "High Uncertainty & Jitter", "Brownian drifting obstacle inducing high prediction variance.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "narrow_passage": ScenarioDefinition(
            "narrow_passage", "Narrow Corridor with Obstacle", "Restricted 6m corridor with moving obstacle.",
            (5.0, 23.0), (45.0, 23.0)
        ),
        "repeated_interference": ScenarioDefinition(
            "repeated_interference", "Repeated Obstacle Interference", "Secondary obstacle interrupts path recovery.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "multi_interference_dense": ScenarioDefinition(
            "multi_interference_dense", "Dense Repeated Interference", "Multiple successive dynamic obstacle encounters.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "all_candidates_unsafe": ScenarioDefinition(
            "all_candidates_unsafe", "All Recovery Candidates Unsafe", "Temporary blockage requiring safe stop / wait.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "destination_blocked": ScenarioDefinition(
            "destination_blocked", "Destination Temporarily Blocked", "Obstacle orbiting around destination target.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "close_to_route": ScenarioDefinition(
            "close_to_route", "Displaced Start Off-Route", "Rover starts displaced 2m away from path.",
            (5.0, 7.0), (45.0, 45.0)
        ),
        "drawn_path_scenario": ScenarioDefinition(
            "drawn_path_scenario", "Custom Drawn Path Scenario", "Sinusoidal obstacle crossing curved mission path.",
            (5.0, 5.0), (45.0, 45.0)
        ),
        "high_speed_rover": ScenarioDefinition(
            "high_speed_rover", "High Speed Navigation", "Fast rover (2.5 m/s) with tight kinematic limits.",
            (5.0, 5.0), (45.0, 45.0), {"v_max": 2.5, "a_max": 1.5}
        ),
        "dense_obstacle_clutter": ScenarioDefinition(
            "dense_obstacle_clutter", "Dense Static & Dynamic Clutter", "Multiple static blocks and 3 dynamic obstacles.",
            (5.0, 5.0), (45.0, 45.0)
        )
    }

    @classmethod
    def get_scenario(cls, scenario_id: str) -> Optional[ScenarioDefinition]:
        return cls.SCENARIOS.get(scenario_id)

    @classmethod
    def list_all(cls) -> List[str]:
        return list(cls.SCENARIOS.keys())
