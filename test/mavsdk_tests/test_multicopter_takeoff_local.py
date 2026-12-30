"""Local-frame takeoff on a Non-GPS and partial GPS multicopter (sihsim_quadx_flow):
MAV_CMD_NAV_TAKEOFF sent as a COMMAND_INT with frame = MAV_FRAME_LOCAL_NED

test_takeoff_local_home_from_raw_gps_without_fusion
    Home valid via the raw GPS fix, fused global position never valid. Climbs and stays
    in Takeoff (no Hold) for the whole flight.

test_takeoff_global_frame_falls_back_to_local_with_no_global_position
    Same SITL config as above, but sends the plain global-frame command real clients
    send. Navigator's fallback discards it and substitutes MIS_TAKEOFF_ALT instead.

test_takeoff_local_fuses_gps_after_climb_with_home_already_valid
    Same start, but GNSS_REQ_EPH is restored only after the climb finishes. Proves the
    one-shot Takeoff -> Hold attempt is never retried once it has already failed.

test_takeoff_local_no_gps_sim
    No GPS fix published at all. Unlike the raw-fix case above, home has nothing to
    fall back to either, so it stays invalid along with the global position.

test_takeoff_local_reaches_hold_when_gps_already_fused
    Control case: GPS fusion is already active before the takeoff is even sent, so the
    one-shot attempt succeeds immediately, with minimal handover drift.

test_takeoff_local_reaches_hold_when_gps_fused_mid_climb
    GNSS_REQ_EPH is restored mid-climb, early enough to settle before it finishes. The
    one-shot attempt still succeeds -- unlike the "after climb" case above, where the
    same restoration happens just too late.

test_takeoff_local_reaches_commanded_xy_in_hold
    Same start as test_takeoff_local_reaches_hold_when_gps_already_fused, but the
    commanded x/y is nonzero. The drift checks above only prove Hold's handover didn't
    move the vehicle far from wherever it already was -- indistinguishable from "reached
    the target" when that target is (0, 0). This checks the vehicle actually arrives at
    the commanded, nonzero local x/y once in Hold.
"""

import math

import pytest
from mavsdk.plugins.telemetry import FlightMode  # type: ignore

from autopilot_tester_flow import AutopilotTesterFlow

MAV_CMD_NAV_TAKEOFF = 22
FRAME_LOCAL_NED = 1

# mavlink_receiver.cpp scales a COMMAND_INT's int32 x/y by 1e4 in a local frame (1e7 is for
# global lat/lon).
LOCAL_FRAME_INT_SCALE = 1e4

# GNSS_REQ_EPH's default (module.yaml): comfortably above the simulated receiver's fixed 0.9 m
# EPH, so restoring it lets GnssChecks -- and so EKF2 -- accept the same fix again.
GNSS_REQ_EPH_DEFAULT_M = 3.0

TAKEOFF_ALTITUDE_M = 10.0

# Where the vehicle would loiter after the climb, were Hold ever able to run on this vehicle.
LOITER_NORTH_M = 0.0
LOITER_EAST_M = 0.0

# Time for Commander's post-takeoff mode-change attempt to run and settle once the takeoff
# altitude is reached.
MODE_SETTLE_S = 5

# Generous bound on acceleration while GPS fusion starts: ordinary flight (even climbing) keeps
# this small, so a real jump (e.g. an unhandled estimator reset) is a clear outlier. Acceleration
# rather than absolute speed, since speed alone is already non-zero during a climb for reasons
# unrelated to GPS fusion.
MAX_ACCEL_DURING_FUSION_START_M_S2 = 2.0

# Tight bound on horizontal displacement switching into Hold: Hold's freshly computed loiter
# target (Loiter::on_activation()) should coincide almost exactly with wherever the vehicle
# already was, since the switch happens before Takeoff's quasi-loiter has any time to move it.
MAX_HOLD_HANDOVER_DRIFT_M = 1.5

# Takeoff altitude for the mid-climb GPS-fusion test: much higher than TAKEOFF_ALTITUDE_M, to leave
# time for fusion to start and settle before the climb -- the "waypoint" completion looks at --
# finishes.
MIDCLIMB_TAKEOFF_ALTITUDE_M = 30.0

# Target for the commanded-xy-in-hold test below: nonzero, unlike LOITER_NORTH_M/EAST_M, so
# reaching it demands actual horizontal flight once in Hold, not just handover-drift tolerance.
COMMANDED_NORTH_M = 10.0
COMMANDED_EAST_M = 5.0

# How close to COMMANDED_NORTH_M/EAST_M counts as "reached".
COMMANDED_XY_ACCEPTANCE_RADIUS_M = 1.0

# Generous bound on the time to fly to COMMANDED_NORTH_M/EAST_M once in Hold, at MPC_XY_CRUISE.
COMMANDED_XY_TIMEOUT_S = 30


def _send_local_takeoff_command(tester: AutopilotTesterFlow) -> None:
    """Send the local-frame takeoff command before arming: makes Takeoff (local position only)
    the mode arming is checked against,
    z is NED (down-positive), so the target altitude is negative."""
    tester.send_command_int(
        MAV_CMD_NAV_TAKEOFF, frame=FRAME_LOCAL_NED,
        x=round(LOITER_NORTH_M * LOCAL_FRAME_INT_SCALE),
        y=round(LOITER_EAST_M * LOCAL_FRAME_INT_SCALE),
        z=-TAKEOFF_ALTITUDE_M)


def _send_plain_global_frame_takeoff_command(tester: AutopilotTesterFlow) -> None:
    """Send a plain MAV_CMD_NAV_TAKEOFF as a COMMAND_LONG, altitude unset (NaN). COMMAND_LONG has
    no frame field, so this is implicitly MAV_FRAME_GLOBAL -- the same command QGC's Takeoff
    button, RC takeoff, and client libraries that default to a plain command (e.g. px4-ros2's
    takeoff()) send."""
    tester.send_command_long(MAV_CMD_NAV_TAKEOFF, param7=float("nan"))


@pytest.mark.takeoff_local
def test_takeoff_local_home_from_raw_gps_without_fusion(tester_flow: AutopilotTesterFlow) -> None:
    """This test's SITL config runs the simulated GPS with EKF2_SENS_EN's GNSS bits left set (GPS
    fusion is "intended"), but GNSS_REQ_EPH tightened below the simulated receiver's fixed EPH, so
    GnssChecks never passes and EKF2 never actually fuses a sample. Commander's HomePosition falls
    back to the raw fix instead (its own EPH threshold is looser), so home ends up valid while the
    fused global position stays invalid for the whole flight."""
    tester = tester_flow

    _send_local_takeoff_command(tester)
    tester.wait_until_armable()

    # Home only latches once, while disarmed and landed, so it's already valid here
    tester.wait_until_home_position_valid(10)
    tester.check_global_position_invalid()

    tester.arm()
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    tester.sleep_for(MODE_SETTLE_S)
    tester.wait_for_flight_mode(FlightMode.TAKEOFF, 1)
    tester.check_global_position_invalid()

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local
def test_takeoff_global_frame_falls_back_to_local_with_no_global_position(
        tester_flow: AutopilotTesterFlow) -> None:
    """Same SITL config as test_takeoff_local_home_from_raw_gps_without_fusion (home valid from
    the raw GPS fix via GNSS_REQ_EPH, fused global position never valid), but the command sent is
    the plain global-frame one real clients default to, not the explicit local-frame command used
    everywhere else in this file.

    Navigator's no_global_position_fallback (navigator_main.cpp) is what makes this behave the
    same as an explicit local-frame takeoff instead of waiting on get_global_position()->alt to
    become valid, which it never does here: param5-7 are discarded, and the vehicle takes off
    from its current position to MIS_TAKEOFF_ALT instead."""
    tester = tester_flow

    # Discarded by the fallback regardless of what the command sends, so set the altitude the
    # vehicle actually takes off to here instead.
    tester.set_param_float("MIS_TAKEOFF_ALT", TAKEOFF_ALTITUDE_M)

    _send_plain_global_frame_takeoff_command(tester)
    tester.wait_until_armable()

    # Home only latches once, while disarmed and landed, so it's already valid here
    tester.wait_until_home_position_valid(10)
    tester.check_global_position_invalid()

    tester.arm()
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    tester.sleep_for(MODE_SETTLE_S)
    tester.wait_for_flight_mode(FlightMode.TAKEOFF, 1)
    tester.check_global_position_invalid()

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local
def test_takeoff_local_fuses_gps_after_climb_with_home_already_valid(
        tester_flow: AutopilotTesterFlow) -> None:
    """Same starting point as test_takeoff_local_home_from_raw_gps_without_fusion (home valid from
    the raw fix via GNSS_REQ_EPH, fused global position not), but GNSS_REQ_EPH is restored to its
    default in flight, so GnssChecks starts passing and EKF2 starts fusing the same raw fix. Home
    must stay exactly as valid as it already was -- fusion starting must not move or invalidate
    it -- and the vehicle must stay in Takeoff regardless: Commander's one-shot attempt to leave
    Takeoff for Hold already ran and failed when the climb finished. Fusion starting must also not
    physically move the vehicle."""
    tester = tester_flow

    _send_local_takeoff_command(tester)
    tester.wait_until_armable()

    # Home only latches once, while disarmed and landed, so it's already valid here
    tester.wait_until_home_position_valid(10)
    tester.check_global_position_invalid()

    tester.arm()
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    # Let GPS fusion succeed in flight by restoring GNSS_REQ_EPH (EKF2_SENS_EN would only apply
    # once disarmed).
    tester.set_param_float("GNSS_REQ_EPH", GNSS_REQ_EPH_DEFAULT_M)
    tester.wait_until_global_position_valid(15, max_accel_m_s2=MAX_ACCEL_DURING_FUSION_START_M_S2)

    # Home must still be exactly as valid as it already was -- fusion starting must not touch it.
    tester.wait_until_home_position_valid(1)

    # No retry: Commander's one-shot attempt to leave Takeoff for Hold already ran (and failed)
    # before fusion started, so the vehicle must stay in Takeoff for the rest of the flight.
    tester.sleep_for(MODE_SETTLE_S)
    tester.wait_for_flight_mode(FlightMode.TAKEOFF, 1)

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local_no_gps
def test_takeoff_local_no_gps_sim(tester_flow: AutopilotTesterFlow) -> None:
    """SENS_EN_GPSSIM 0 (this test's SITL config) means no publishing of a GPS fix: unlike
    test_takeoff_local_home_from_raw_gps_without_fusion, Commander's raw-GPS fallback has nothing
    to fall back to, so home stays invalid for the whole flight too, not just the fused global
    position."""
    tester = tester_flow

    _send_local_takeoff_command(tester)
    tester.wait_until_armable()
    tester.arm()
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    tester.check_global_position_invalid()
    tester.check_home_position_invalid()

    tester.sleep_for(MODE_SETTLE_S)
    tester.wait_for_flight_mode(FlightMode.TAKEOFF, 1)
    tester.check_global_position_invalid()
    tester.check_home_position_invalid()

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local_gps_already_fused
def test_takeoff_local_reaches_hold_when_gps_already_fused(
        tester_flow: AutopilotTesterFlow) -> None:
    """EKF2_SENS_EN is restored to its default here, so GPS fusion is already active well before
    the takeoff is even sent -- a local-frame takeoff still makes sense to request regardless of
    whether a global position happens to be available, and climbs exactly like every other test
    here.

    The difference is at the top of the climb: canRun(AUTO_LOITER) is already true, so Commander's
    one-shot attempt to leave Takeoff for Hold succeeds immediately instead of leaving the vehicle
    stuck."""
    tester = tester_flow

    _send_local_takeoff_command(tester)
    tester.wait_until_armable()
    tester.arm()
    tester.wait_until_global_position_valid(10)
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    north_m, east_m, _down_m = tester.get_current_position_ned()

    # Hold must actually be reached here, quickly: the one-shot attempt succeeds immediately since
    # global_position_invalid was never true.
    tester.wait_for_flight_mode(FlightMode.HOLD, MODE_SETTLE_S)

    new_north_m, new_east_m, _new_down_m = tester.get_current_position_ned()
    drift_m = math.hypot(new_north_m - north_m, new_east_m - east_m)
    assert drift_m < MAX_HOLD_HANDOVER_DRIFT_M, \
        "Horizontal drift {:.2f} m switching into Hold, expected < {} m".format(
            drift_m, MAX_HOLD_HANDOVER_DRIFT_M)

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local_gps_already_fused
def test_takeoff_local_reaches_commanded_xy_in_hold(tester_flow: AutopilotTesterFlow) -> None:
    """Same SITL config as test_takeoff_local_reaches_hold_when_gps_already_fused (GPS fusion
    already active before the takeoff is sent), but the takeoff commands a nonzero local x/y
    instead of (0, 0).

    Commander's one-shot Takeoff -> Hold switch still succeeds immediately, same as the (0, 0)
    case. The difference is what Hold does next: Loiter::set_loiter_position() recognises the
    handed-off setpoint as a local-frame LOITER (Takeoff's own triplet, not yet overwritten) and
    takes its target from that via setLoiterItemFromCurrentPositionSetpoint() instead of braking
    to wherever the vehicle already was, so FlightTaskAuto flies to the commanded x/y."""
    tester = tester_flow

    tester.send_command_int(
        MAV_CMD_NAV_TAKEOFF, frame=FRAME_LOCAL_NED,
        x=round(COMMANDED_NORTH_M * LOCAL_FRAME_INT_SCALE),
        y=round(COMMANDED_EAST_M * LOCAL_FRAME_INT_SCALE),
        z=-TAKEOFF_ALTITUDE_M)
    tester.wait_until_armable()
    tester.arm()
    tester.wait_until_global_position_valid(10)
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 20)

    tester.wait_for_flight_mode(FlightMode.HOLD, MODE_SETTLE_S)

    tester.wait_until_local_xy(
        COMMANDED_NORTH_M, COMMANDED_EAST_M, COMMANDED_XY_ACCEPTANCE_RADIUS_M,
        COMMANDED_XY_TIMEOUT_S)

    tester.land()
    tester.wait_until_disarmed()


@pytest.mark.takeoff_local
def test_takeoff_local_reaches_hold_when_gps_fused_mid_climb(
        tester_flow: AutopilotTesterFlow) -> None:
    """Same starting point as test_takeoff_local_home_from_raw_gps_without_fusion, but GNSS_REQ_EPH
    is restored to its default mid-climb -- not after it finishes -- letting GPS fusion succeed.
    The climb goes to MIDCLIMB_TAKEOFF_ALTITUDE_M, much higher than elsewhere, to leave enough
    time for the fix to settle before reaching the altitude

    By the time the climb finishes, canRun(AUTO_LOITER) has already been true for a while, so
    Commander's one-shot attempt succeeds, same as the already-fused control case, but this time
    the global position only became available mid-flight."""

    tester = tester_flow

    tester.send_command_int(
        MAV_CMD_NAV_TAKEOFF, frame=FRAME_LOCAL_NED,
        x=0, y=0, z=-MIDCLIMB_TAKEOFF_ALTITUDE_M)
    tester.wait_until_armable()

    # Home only latches once, while disarmed and landed, so it's already valid here -- not
    # because of anything after arming.
    tester.wait_until_home_position_valid(10)
    tester.check_global_position_invalid()

    tester.arm()

    # Partway through the climb: neither right at liftoff nor anywhere near the top.
    tester.sleep_for(10)

    # Let GPS fusion succeed in flight by restoring GNSS_REQ_EPH (EKF2_SENS_EN would only apply
    # once disarmed).
    tester.set_param_float("GNSS_REQ_EPH", GNSS_REQ_EPH_DEFAULT_M)
    tester.wait_until_global_position_valid(15, max_accel_m_s2=MAX_ACCEL_DURING_FUSION_START_M_S2)

    # Confirm this happened mid-climb, not coincidentally at the top; also the "before" snapshot
    # for the drift check below (north = east = 0 the whole flight, so position shouldn't move
    # either way).
    north_m, east_m, mid_down_m = tester.get_current_position_ned()
    mid_climb_altitude_m = -mid_down_m
    assert mid_climb_altitude_m < MIDCLIMB_TAKEOFF_ALTITUDE_M - 10.0, \
        "Already at {:.1f} m of {} m when the global position became valid, too close to the " \
        "top to show this happening mid-climb".format(
            mid_climb_altitude_m, MIDCLIMB_TAKEOFF_ALTITUDE_M)

    # Hold activates once Navigator's own looser altitude check passes, not necessarily within
    # this test's tighter wait_until_altitude tolerance, and then holds at whatever altitude that
    # was -- so wait for the mode switch itself, generously, rather than an exact altitude match.
    tester.wait_for_flight_mode(FlightMode.HOLD, 90)

    new_north_m, new_east_m, _new_down_m = tester.get_current_position_ned()
    drift_m = math.hypot(new_north_m - north_m, new_east_m - east_m)
    assert drift_m < MAX_HOLD_HANDOVER_DRIFT_M, \
        "Horizontal drift {:.2f} m switching into Hold, expected < {} m".format(
            drift_m, MAX_HOLD_HANDOVER_DRIFT_M)

    tester.land()
    tester.wait_until_disarmed()
