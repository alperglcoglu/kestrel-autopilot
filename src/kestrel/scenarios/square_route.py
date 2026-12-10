"""Fly a 2 m x 2 m square at 1.5 m altitude from an uploaded waypoint mission."""

from kestrel.fc.interfaces import Mode
from kestrel.scenarios.scenario import HoldCheck, MissionCheck, Scenario, SetpointChange

SCENARIO = Scenario(
    name="square_route",
    description="Take-off to 1.5 m, then a 2 m square mission (4 waypoints) and hold.",
    duration=20.0,
    profile=(
        SetpointChange(0.0, mode=Mode.POSITION),
        SetpointChange(0.5, altitude=1.5, label="Take-off to 1.5 m"),
        SetpointChange(4.0, mode=Mode.MISSION, label="Start mission"),
    ),
    mission=((2.0, 0.0, 1.5), (2.0, 2.0, 1.5), (0.0, 2.0, 1.5), (0.0, 0.0, 1.5)),
    checks=(
        MissionCheck("Square 2 m"),
        HoldCheck("Hold at the end", 17.0, 20.0),
    ),
)
