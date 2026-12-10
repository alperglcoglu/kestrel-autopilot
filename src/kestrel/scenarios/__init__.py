"""Flight scenarios: setpoint profile, disturbances, duration and the checks to report."""

from kestrel.scenarios import basic_steps
from kestrel.scenarios.scenario import Scenario, SetpointChange, StepCheck

SCENARIOS: dict[str, Scenario] = {
    s.name: s for s in [basic_steps.SCENARIO]
}

__all__ = ["SCENARIOS", "Scenario", "SetpointChange", "StepCheck"]
