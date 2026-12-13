"""Multicopter Goto mode (NAVIGATION_STATE_GOTO): repositions flown through goto_setpoint and
GotoControl instead of position_setpoint_triplet."""

import math
from typing import Iterator

import pytest

from autopilot_tester_goto import AutopilotTesterGoto

TAKEOFF_ALTITUDE_M = 10.0


def arm_takeoff_hold(tester: AutopilotTesterGoto) -> None:
    tester.wait_until_ready()
    tester.store_home()
    tester.set_takeoff_altitude(TAKEOFF_ALTITUDE_M)
    tester.sleep_for(1)
    tester.arm()
    tester.takeoff()
    tester.wait_until_hovering()
    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 15)
    # Let the takeoff overshoot settle.
    tester.sleep_for(2)


@pytest.fixture
def geofence_reset(tester_goto: AutopilotTesterGoto) -> Iterator[None]:
    yield
    # Restore the default, also when the test failed.
    tester_goto.set_param_float("GF_MAX_HOR_DIST", 0.0)


@pytest.mark.multicopter
def test_goto_flies_to_and_holds_at_target(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    target = (50.0, 0.0)
    tester.command_goto(target, TAKEOFF_ALTITUDE_M)

    tester.wait_until_goto()
    tester.wait_until_reaches(target, 2.0, 60)
    tester.check_stays_within(target, 2.0, 10)


@pytest.mark.multicopter
def test_goto_pause_switches_to_hold_near_pause_point(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    hold_position = tester.current_local_position()

    # Far enough that the vehicle is still well short of it when paused.
    tester.command_goto((200.0, 0.0), TAKEOFF_ALTITUDE_M)
    tester.wait_until_goto()
    tester.sleep_for(3)

    pause_position = tester.current_local_position()
    tester.command_hold_here()
    tester.wait_until_hold()

    # Brakes and holds near the pause point, never flies back toward the Hold point it left.
    distance_at_pause = math.hypot(pause_position[0] - hold_position[0],
                                   pause_position[1] - hold_position[1])
    tester.check_never_reaches(hold_position, distance_at_pause - 2.0, 10)
    tester.check_stays_within(pause_position, 15.0, 5)


@pytest.mark.multicopter
def test_goto_in_place_reposition_in_hold_stays_in_hold(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)
    tester.wait_until_hold()

    target = (30.0, 0.0)
    tester.command_goto(target, TAKEOFF_ALTITUDE_M, change_mode=False)

    tester.wait_until_reaches(target, 2.0, 60)
    tester.wait_until_hold(1)


@pytest.mark.multicopter
def test_goto_speed_change_is_applied(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    tester.command_goto((200.0, 0.0), TAKEOFF_ALTITUDE_M)
    tester.wait_until_goto()
    # Accelerate to the default cruise speed.
    tester.sleep_for(5)

    # DO_CHANGE_SPEED: stays in Goto and slows down to the new limit.
    slow_speed_m_s = 2.0
    tester.change_speed(slow_speed_m_s)
    tester.sleep_for(4)
    tester.check_max_horizontal_speed(slow_speed_m_s + 0.5, 5)
    tester.wait_until_goto(1)


@pytest.mark.multicopter
def test_goto_altitude_only_update_keeps_target(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    target = (80.0, 0.0)
    tester.command_goto(target, TAKEOFF_ALTITUDE_M)
    tester.wait_until_goto()
    tester.sleep_for(2)

    new_altitude_m = 20.0
    tester.command_reposition_altitude(new_altitude_m)
    tester.sleep_for(1)
    tester.wait_until_goto(1)

    tester.wait_until_reaches(target, 2.0, 60)
    tester.wait_until_altitude(new_altitude_m, 30, delta=1.0)


@pytest.mark.multicopter
def test_goto_heading_only_update_turns_in_place(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    target = (20.0, 0.0)
    tester.command_goto(target, TAKEOFF_ALTITUDE_M)
    tester.wait_until_goto()
    tester.wait_until_reaches(target, 2.0, 60)

    heading_deg = 90.0
    tester.command_reposition_heading(heading_deg)
    tester.wait_until_heading(heading_deg, 5.0, 20)
    tester.wait_until_goto(1)
    tester.check_stays_within(target, 2.0, 5)


@pytest.mark.multicopter
def test_goto_target_outside_geofence_is_rejected(
        tester_goto: AutopilotTesterGoto, geofence_reset: None) -> None:
    tester = tester_goto
    arm_takeoff_hold(tester)

    # Hold action: the geofence rejects positions outside of it.
    tester.set_param_int("GF_ACTION", 2)
    tester.set_param_float("GF_MAX_HOR_DIST", 100.0)

    hold_position = tester.current_local_position()
    tester.command_goto((200.0, 0.0), TAKEOFF_ALTITUDE_M)

    # Commander switches to Goto, navigator rejects the target: Goto holds at its stop point.
    tester.wait_until_goto()
    tester.check_stays_within(hold_position, 3.0, 10)


@pytest.mark.multicopter
def test_goto_while_armed_on_ground_takes_off(tester_goto: AutopilotTesterGoto) -> None:
    tester = tester_goto
    tester.wait_until_ready()
    tester.store_home()
    tester.sleep_for(1)
    tester.arm()

    target = (20.0, 0.0)
    tester.command_goto(target, TAKEOFF_ALTITUDE_M)
    tester.wait_until_goto()

    tester.wait_until_altitude(TAKEOFF_ALTITUDE_M, 30, delta=1.0)
    tester.wait_until_reaches(target, 2.0, 60)
