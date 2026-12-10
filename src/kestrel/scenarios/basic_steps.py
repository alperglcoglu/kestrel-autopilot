"""Basic step scenario: take-off to 1 m, then roll, pitch and yaw steps and a torque kick."""

from kestrel.scenarios.scenario import Scenario, SetpointChange, StepCheck
from kestrel.sim.environment import TorquePulse

SCENARIO = Scenario(
    name="basic_steps",
    description="Take-off to 1 m, roll 15°, pitch −10°, yaw 45°, roll torque kick at 9 s.",
    duration=11.0,
    profile=(
        SetpointChange(0.5, altitude=1.0, label="Take-off to 1 m"),
        SetpointChange(3.0, roll_deg=15.0),
        SetpointChange(4.0, roll_deg=0.0),
        SetpointChange(5.0, pitch_deg=-10.0),
        SetpointChange(6.0, pitch_deg=0.0),
        SetpointChange(7.0, yaw_deg=45.0),
    ),
    disturbances=(
        TorquePulse(9.0, 9.1, (0.15, 0.0, 0.0), label="Disturbance (roll torque)"),
    ),
    checks=(
        StepCheck("Altitude 1 m", "altitude", 0.5, 3.0),
        StepCheck("Roll 15°", "roll", 3.0, 4.0),
        StepCheck("Pitch −10°", "pitch", 5.0, 6.0),
        StepCheck("Yaw 45°", "yaw", 7.0, 11.0),
    ),
)
