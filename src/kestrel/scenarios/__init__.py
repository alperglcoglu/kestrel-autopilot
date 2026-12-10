"""Flight scenarios: setpoint profile, disturbances, duration and the checks to report."""

from kestrel.scenarios import basic_steps, hover_hold, position_steps
from kestrel.scenarios.scenario import HoldCheck, Scenario, SetpointChange, StepCheck

SCENARIOS: dict[str, Scenario] = {
    s.name: s for s in [basic_steps.SCENARIO, hover_hold.SCENARIO, position_steps.SCENARIO]
}

__all__ = ["SCENARIOS", "HoldCheck", "Scenario", "SetpointChange", "StepCheck"]
