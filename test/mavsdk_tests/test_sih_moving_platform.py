import math
from typing import Tuple

import pytest
from mavsdk.plugins.telemetry import FlightMode  # type: ignore

from autopilot_tester_moving_platform import AutopilotTesterMovingPlatform
from takeoff_checks import check_takeoff

# Relative to the position at mission upload, like an operator plans it: the takeoff item to the
# side of the platform's path, so the vehicle flies clear of it after the vertical climb.
MISSION_TAKEOFF_ALTITUDE_M = 15.0
MISSION_TAKEOFF_NE_M = (0.0, 60.0)
MISSION_WAYPOINT_NE_M = (60.0, 60.0)
# How close the vehicle has to get to the takeoff item, NAV_ACC_RAD with margin
TAKEOFF_ITEM_REACHED_M = 12.0
# How much closer the vehicle may get to where the takeoff started once it's in the air
MAX_APPROACH_M = 2.0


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
    commanded_ne = tester.position_ne()
    tester.takeoff()
    tester.wait_until_altitude(takeoff_altitude_m, 15)

    # Without a commanded position, Hold stays where the takeoff ended
    tester.wait_for_flight_mode(FlightMode.HOLD, 10)
    approach_m = tester.approach_m(commanded_ne, timeout_s=10)
    tester.wait_until_speed_lower_than(0.5, 15)
    recording = tester.stop_recording_takeoff(platform_ne)

    # No landing: the land detector checks the velocity over ground and never detects a landing
    # on the moving platform.

    failures = check_takeoff(recording, platform_ne, tester.drag_per_kg(), tester.takeoff_speed(),
                             takeoff_height_m=takeoff_altitude_m)
    if approach_m > MAX_APPROACH_M:
        failures.append("Flew {:.1f} m back to where the takeoff was commanded".format(approach_m))
    assert not failures, "; ".join(failures)


@pytest.mark.moving_platform
def test_mission_takeoff_from_moving_platform(
        tester_moving_platform: AutopilotTesterMovingPlatform) -> None:
    """Take off with a mission takeoff item from the moving SIH platform, then fly to a waypoint."""
    tester = tester_moving_platform
    platform_ne = wait_until_ready_on_platform(tester)

    upload_ne = tester.position_ne()
    tester.upload_takeoff_mission(MISSION_TAKEOFF_ALTITUDE_M, MISSION_TAKEOFF_NE_M,
                                  MISSION_WAYPOINT_NE_M)
    takeoff_item_ne = (upload_ne[0] + MISSION_TAKEOFF_NE_M[0],
                       upload_ne[1] + MISSION_TAKEOFF_NE_M[1])
    tester.arm()
    tester.start_recording_takeoff()
    tester.start_mission_raw_and_wait_for_sequence(0)
    tester.wait_until_altitude(MISSION_TAKEOFF_ALTITUDE_M, 30, delta=1.0)

    # After the vertical climb the takeoff item is flown to like a waypoint
    _, closest_m = tester.track_distance_m(takeoff_item_ne, timeout_s=60,
                                           until=tester.is_mission_raw_finished)
    recording = tester.stop_recording_takeoff(platform_ne)

    failures = check_takeoff(recording, platform_ne, tester.drag_per_kg(), tester.takeoff_speed(),
                             takeoff_height_m=MISSION_TAKEOFF_ALTITUDE_M)
    if closest_m > TAKEOFF_ITEM_REACHED_M:
        failures.append("Passed the takeoff item {:.1f} m away".format(closest_m))
    assert not failures, "; ".join(failures)
