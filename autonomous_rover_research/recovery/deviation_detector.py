"""
Deviation detection, departure telemetry, and rejoining trigger monitoring.
"""

from typing import Tuple, Optional, Dict, Any
import numpy as np
from ..planning.global_planner import GlobalPath
from ..simulation.rover import RoverState


class DeviationDetector:
    """
    Detects when rover departs from the global path during avoidance,
    records departure state, tracks deviation metrics, and maintains
    monotonic forward along-path progress.
    """

    def __init__(self, deviation_threshold: float = 0.8):
        self.deviation_threshold = float(deviation_threshold)

        # Deviation state
        self.is_deviated = False
        self.departure_point: Optional[Tuple[float, float]] = None
        self.departure_progress_s: float = 0.0
        self.current_progress_s: float = 0.0
        self.departure_time: float = 0.0

        # Metrics
        self.max_deviation: float = 0.0
        self.deviation_count: int = 0
        self.current_deviation: float = 0.0

    def update(
        self,
        rover_state: RoverState,
        path: GlobalPath,
        sim_time: float
    ) -> Tuple[bool, float, float]:
        """
        Updates deviation status against path.
        Monotonically advances current_progress_s along reference path.
        Returns:
            is_deviated: bool
            cross_track_err: current perpendicular distance
            progress_s: current arc-length progress
        """
        progress_s, cross_track_err, seg_idx, proj_pt = path.project_pose(rover_state.x, rover_state.y)
        self.current_deviation = float(cross_track_err)

        # Update monotonic forward path progress
        self.current_progress_s = max(self.current_progress_s, float(progress_s))

        if cross_track_err > self.max_deviation:
            self.max_deviation = float(cross_track_err)

        if not self.is_deviated and cross_track_err > self.deviation_threshold:
            # Transition to deviated
            self.is_deviated = True
            self.departure_point = (float(proj_pt[0]), float(proj_pt[1]))
            self.departure_progress_s = float(progress_s)
            self.departure_time = float(sim_time)
            self.deviation_count += 1

        return self.is_deviated, float(cross_track_err), float(progress_s)

    def reset(self) -> None:
        """Full reset contract for deviation detector."""
        self.reset_all()

    def reset_deviation(self) -> None:
        """Called when rover successfully rejoins the global path."""
        self.is_deviated = False
        self.departure_point = None
        self.departure_progress_s = 0.0

    def reset_all(self) -> None:
        """Resets all metrics and monotonic progress."""
        self.reset_deviation()
        self.current_progress_s = 0.0
        self.max_deviation = 0.0
        self.deviation_count = 0
        self.current_deviation = 0.0
