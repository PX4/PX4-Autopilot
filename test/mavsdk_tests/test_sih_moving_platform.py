import math

import pytest

from autopilot_tester_moving_platform import AutopilotTesterMovingPlatform
from takeoff_checks import check_takeoff

# TODO: remove once the takeoff handles a moving platform. Until then the takeoff from a moving
# platform must fail the takeoff checks, so the fix has to remove this.
EXPECTED_TO_FAIL = True


@pytest.mark.moving_platform
def test_takeoff_from_moving_platform(
        tester_moving_platform: AutopilotTesterMovingPlatform) -> None:
    """Take off from the SIH platform moving with SIH_PLAT_VN through air at rest."""
    tester = tester_moving_platform
    platform_ne = tester.platform_velocity_ne()
    assert math.hypot(*platform_ne) > 0.5, "Configure a moving platform with SIH_PLAT_VN"

    tester.wait_until_ready()
    tester.wait_until_estimate_tracks_platform(tolerance_m_s=0.3, timeout_s=10)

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

    if EXPECTED_TO_FAIL:
        if not failures:
            pytest.fail("The takeoff from a moving platform passes now, remove EXPECTED_TO_FAIL")
        pytest.xfail("Known takeoff problems on a moving platform: " + "; ".join(failures))

    assert not failures, "; ".join(failures)
