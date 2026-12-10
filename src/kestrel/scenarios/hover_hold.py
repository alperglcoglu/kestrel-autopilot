"""Hold a 1 m hover in POSITION mode through a torque kick and a sideways gust."""

from kestrel.fc.interfaces import Mode
from kestrel.scenarios.scenario import HoldCheck, Scenario, SetpointChange, StepCheck
from kestrel.sim.environment import ForcePulse, TorquePulse

SCENARIO = Scenario(
    name="hover_hold",
    description="Position-hold at (0, 0, 1 m): roll torque kick at 5 s, 2 N gust along +y at 10 s.",
    duration=16.0,
    profile=(
        SetpointChange(0.0, mode=Mode.POSITION),
        SetpointChange(0.5, altitude=1.0, label="Take-off to 1 m"),
    ),
    disturbances=(
        TorquePulse(5.0, 5.1, (0.15, 0.0, 0.0), label="Torque kick (roll)"),
        ForcePulse(10.0, 10.5, (0.0, 2.0, 0.0), label="Gust 2 N (+y)"),
    ),
    checks=(
        StepCheck("Take-off 1 m", "altitude", 0.5, 5.0),
        HoldCheck("Torque kick", 5.0, 10.0),
        HoldCheck("Gust", 10.0, 16.0),
    ),
)
