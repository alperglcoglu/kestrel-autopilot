"""Position steps in x, y and z, then a yaw turn while holding position."""

from kestrel.fc.interfaces import Mode
from kestrel.scenarios.scenario import HoldCheck, Scenario, SetpointChange, StepCheck

SCENARIO = Scenario(
    name="position_steps",
    description="POSITION mode: take-off, x +1 m, y +1 m, z +1 m, yaw 90° while holding position.",
    duration=24.0,
    profile=(
        SetpointChange(0.0, mode=Mode.POSITION),
        SetpointChange(0.5, altitude=1.0, label="Take-off to 1 m"),
        SetpointChange(4.0, x=1.0),
        SetpointChange(9.0, y=1.0),
        SetpointChange(14.0, altitude=2.0),
        SetpointChange(19.0, yaw_deg=90.0),
    ),
    checks=(
        StepCheck("x +1 m", "x", 4.0, 9.0),
        StepCheck("y +1 m", "y", 9.0, 14.0),
        StepCheck("z +1 m", "altitude", 14.0, 19.0),
        StepCheck("Yaw 90°", "yaw", 19.0, 24.0),
        HoldCheck("Hold during yaw", 19.0, 24.0),
    ),
)
