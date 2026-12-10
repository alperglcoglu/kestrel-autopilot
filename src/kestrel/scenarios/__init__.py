"""Flight scenarios: setpoint profile, disturbances, duration and the checks to report."""

from kestrel.scenarios import basic_steps, hover_hold, position_steps, square_route
from kestrel.scenarios.scenario import (
    HoldCheck,
    MissionCheck,
    Scenario,
    SetpointChange,
    StepCheck,
)

SCENARIOS: dict[str, Scenario] = {
    s.name: s for s in [basic_steps.SCENARIO, hover_hold.SCENARIO, position_steps.SCENARIO,
                        square_route.SCENARIO]
}

__all__ = ["SCENARIOS", "HoldCheck", "MissionCheck", "Scenario", "SetpointChange", "StepCheck"]
