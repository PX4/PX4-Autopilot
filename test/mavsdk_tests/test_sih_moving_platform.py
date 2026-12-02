import math
from typing import Tuple

import pytest

from autopilot_tester_moving_platform import AutopilotTesterMovingPlatform
from takeoff_checks import check_takeoff

MISSION_TAKEOFF_ALTITUDE_M = 5.0
# Relative to the position at mission upload. Navigator climbs where the mission starts and then
# treats the takeoff item as a waypoint to reach. The platform carries the vehicle about 25 m north
# until it reaches the takeoff altitude, so put the takeoff item there to not fly back to it.
MISSION_TAKEOFF_NE_M = (10.0, 10.0)
MISSION_WAYPOINT_NE_M = (30.0, 30.0)


def wait_until_ready_on_platform(tester: AutopilotTesterMovingPlatform) -> Tuple[float, float]:
    """Wait until the vehicle can take off from the platform and return the platform velocity."""
    platform_ne = tester.platform_velocity_ne()
    assert math.hypot(*platform_ne) > 0.5, "Configure a moving platform with SIH_PLAT_VN"

    tester.wait_until_ready()
    tester.wait_until_estimate_tracks_platform(tolerance_m_s=0.3, timeout_s=10)
    return platform_ne


@pytest.mark.moving_platform
def test_takeoff_from_moving_platform(
        tester_moving_platform: AutopilotTesterMovingPlatform) -> None:
    """Take off from the SIH platform moving with SIH_PLAT_VN through air at rest."""
    tester = tester_moving_platform
    platform_ne = wait_until_ready_on_platform(tester)

    # The default takeoff altitude, low enough to compress the takeoff phases
    takeoff_altitude_m = tester.get_param_float("MIS_TAKEOFF_ALT")
    tester.arm()
    tester.start_recording_takeoff()
    tester.takeoff()
    tester.wait_until_altitude(takeoff_altitude_m, 15)
    tester.wait_until_speed_lower_than(0.5, 15)
    recording = tester.stop_recording_takeoff(platform_ne)

    # No landing: the land detector checks the velocity over ground and never detects a landing
    # on the moving platform.

    failures = check_takeoff(recording, platform_ne, tester.drag_per_kg(), tester.takeoff_speed(),
                             takeoff_height_m=takeoff_altitude_m)
    assert not failures, "; ".join(failures)


@pytest.mark.moving_platform
def test_mission_takeoff_from_moving_platform(
        tester_moving_platform: AutopilotTesterMovingPlatform) -> None:
    """Take off with a mission takeoff item from the moving SIH platform, then fly to a waypoint."""
    tester = tester_moving_platform
    platform_ne = wait_until_ready_on_platform(tester)

    tester.upload_takeoff_mission_here(MISSION_TAKEOFF_ALTITUDE_M, MISSION_TAKEOFF_NE_M,
                                       MISSION_WAYPOINT_NE_M)
    tester.arm()
    tester.start_recording_takeoff()
    # Navigator continues to the waypoint once the takeoff altitude is reached
    tester.start_mission_raw_and_wait_for_sequence(1, timeout_s=30)
    recording = tester.stop_recording_takeoff(platform_ne)
    tester.wait_for_mission_raw_finished(60)

    failures = check_takeoff(recording, platform_ne, tester.drag_per_kg(), tester.takeoff_speed())
    assert not failures, "; ".join(failures)
