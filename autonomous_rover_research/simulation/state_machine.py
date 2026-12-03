"""
17-State Finite State Machine for Autonomous Rover Navigation.
"""

from enum import Enum, auto
from typing import List, Dict, Any, Optional
import time


class NavigationState(Enum):
    INITIALIZATION = "INITIALIZATION"
    GLOBAL_PLANNING = "GLOBAL_PLANNING"
    PATH_FOLLOWING = "PATH_FOLLOWING"
    OBSTACLE_DETECTION = "OBSTACLE_DETECTION"
    OBSTACLE_PREDICTION = "OBSTACLE_PREDICTION"
    RISK_EVALUATION = "RISK_EVALUATION"
    TEMPORARY_AVOIDANCE = "TEMPORARY_AVOIDANCE"
    DEVIATION_TRACKING = "DEVIATION_TRACKING"
    RECOVERY_CANDIDATE_GENERATION = "RECOVERY_CANDIDATE_GENERATION"
    RECOVERY_FEASIBILITY_CHECK = "RECOVERY_FEASIBILITY_CHECK"
    RECOVERY_TARGET_SELECTION = "RECOVERY_TARGET_SELECTION"
    RECOVERY_EXECUTION = "RECOVERY_EXECUTION"
    RECOVERY_VERIFICATION = "RECOVERY_VERIFICATION"
    GLOBAL_PATH_CONTINUATION = "GLOBAL_PATH_CONTINUATION"
    GOAL_REACHED = "GOAL_REACHED"
    SAFE_STOP = "SAFE_STOP"
    FAILURE_OR_REPLANNING = "FAILURE_OR_REPLANNING"


class StateTransitionEvent:
    """Encapsulates a logged state transition."""

    def __init__(
        self,
        sim_time: float,
        from_state: NavigationState,
        to_state: NavigationState,
        reason: str,
        metadata: Optional[Dict[str, Any]] = None
    ):
        self.sim_time = float(sim_time)
        self.from_state = from_state
        self.to_state = to_state
        self.reason = reason
        self.metadata = metadata or {}
        self.wall_time = time.time()

    def to_dict(self) -> Dict[str, Any]:
        return {
            "sim_time": round(self.sim_time, 3),
            "from_state": self.from_state.value,
            "to_state": self.to_state.value,
            "reason": self.reason,
            "metadata": self.metadata
        }


class NavigationStateMachine:
    """Manages rover navigation states, transitions, validation, and historical logging."""

    def __init__(self, initial_state: NavigationState = NavigationState.INITIALIZATION):
        self.current_state = initial_state
        self.history: List[StateTransitionEvent] = []
        self._state_start_time = 0.0

    def transition_to(
        self,
        new_state: NavigationState,
        sim_time: float,
        reason: str = "",
        metadata: Optional[Dict[str, Any]] = None
    ) -> bool:
        """Executes a transition from current state to new_state and records the event."""
        if self.current_state == new_state:
            return False  # No transition needed

        event = StateTransitionEvent(
            sim_time=sim_time,
            from_state=self.current_state,
            to_state=new_state,
            reason=reason,
            metadata=metadata
        )
        self.history.append(event)
        self.current_state = new_state
        self._state_start_time = sim_time
        return True

    def get_time_in_current_state(self, current_sim_time: float) -> float:
        """Returns elapsed simulation seconds in the current state."""
        return max(0.0, current_sim_time - self._state_start_time)

    def is_avoiding_or_recovering(self) -> bool:
        """Checks if rover is currently deviated, avoiding, or executing recovery."""
        return self.current_state in (
            NavigationState.TEMPORARY_AVOIDANCE,
            NavigationState.DEVIATION_TRACKING,
            NavigationState.RECOVERY_CANDIDATE_GENERATION,
            NavigationState.RECOVERY_FEASIBILITY_CHECK,
            NavigationState.RECOVERY_TARGET_SELECTION,
            NavigationState.RECOVERY_EXECUTION,
            NavigationState.RECOVERY_VERIFICATION
        )

    def is_terminal(self) -> bool:
        """Checks if current state is terminal (Goal reached or unrecoverable failure)."""
        return self.current_state in (NavigationState.GOAL_REACHED, NavigationState.FAILURE_OR_REPLANNING)

    def reset(self, initial_state: NavigationState = NavigationState.INITIALIZATION) -> None:
        """Resets the state machine."""
        self.current_state = initial_state
        self.history.clear()
        self._state_start_time = 0.0
