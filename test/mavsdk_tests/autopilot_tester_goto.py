"""AutopilotTester for the multicopter Goto mode (NAVIGATION_STATE_GOTO).

Goto is reported to MAVSDK as an unknown flight mode, so the mode checks decode the PX4 custom
mode from HEARTBEAT instead. Positions are home-relative local (north, east) coordinates.
"""

from contextlib import contextmanager
import json
import math
import threading
from typing import Any, Iterator, List, Optional

from autopilot_tester import log
from autopilot_tester_loiter import (COORDINATE_NOT_SET, MAV_CMD_DO_REPOSITION,
                                     REPOSITION_FLAG_CHANGE_MODE, AutopilotTesterLoiter, Local2,
                                     horizontal_distance)

# src/modules/commander/px4_custom_mode.h
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3
PX4_CUSTOM_SUB_MODE_GOTO = 21

MAV_COMP_ID_AUTOPILOT1 = 1


class AutopilotTesterGoto(AutopilotTesterLoiter):

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._custom_mode: Optional[int] = None
        self._custom_mode_lock = threading.Lock()
        self._heartbeat_handle: Any = None

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------

    def command_goto(self, target: Local2, rel_alt_m: float, change_mode: bool = True) -> None:
        """DO_REPOSITION to target. With change_mode, Commander switches to Goto."""
        x, y = self._global_int(target)
        self.send_command_int(MAV_CMD_DO_REPOSITION, param1=-1.0,
                              param2=REPOSITION_FLAG_CHANGE_MODE if change_mode else 0.0,
                              param3=0.0, param4=float("nan"), x=x, y=y,
                              z=self.home_absolute_altitude_m() + rel_alt_m)

    def command_reposition_heading(self, heading_deg: float) -> None:
        """Reposition that only changes the heading. PX4 reads param4 in radians."""
        self.send_command_int(MAV_CMD_DO_REPOSITION, param1=-1.0,
                              param2=REPOSITION_FLAG_CHANGE_MODE, param3=0.0,
                              param4=math.radians(heading_deg), x=COORDINATE_NOT_SET,
                              y=COORDINATE_NOT_SET, z=float("nan"))

    def change_speed(self, speed_m_s: float) -> None:
        self._action.set_current_speed(speed_m_s)

    # ------------------------------------------------------------------
    # Waits
    # ------------------------------------------------------------------

    def _ensure_heartbeat_subscribed(self) -> None:
        if self._heartbeat_handle is not None:
            return

        def on_heartbeat(message: Any, _user_data: Any) -> None:
            if getattr(message, "component_id", MAV_COMP_ID_AUTOPILOT1) != MAV_COMP_ID_AUTOPILOT1:
                return
            fields = json.loads(message.fields_json)
            with self._custom_mode_lock:
                self._custom_mode = int(fields["custom_mode"])

        self._heartbeat_handle = self._mavlink_direct.subscribe_message("HEARTBEAT", on_heartbeat)

    def _nav_state_is(self, main_mode: int, sub_mode: int) -> bool:
        with self._custom_mode_lock:
            custom_mode = self._custom_mode
        if custom_mode is None:
            return False
        return (((custom_mode >> 16) & 0xFF) == main_mode
                and ((custom_mode >> 24) & 0xFF) == sub_mode)

    def wait_until_nav_state(self, main_mode: int, sub_mode: int, timeout_s: float) -> None:
        self._ensure_heartbeat_subscribed()
        assert self.poll_condition_with_timeout(
            lambda: self._nav_state_is(main_mode, sub_mode), timeout_s), \
            "PX4 mode {}/{} not reached within {} s".format(main_mode, sub_mode, timeout_s)

    def wait_until_goto(self, timeout_s: float = 5) -> None:
        self.wait_until_nav_state(PX4_CUSTOM_MAIN_MODE_AUTO, PX4_CUSTOM_SUB_MODE_GOTO, timeout_s)

    def wait_until_hold(self, timeout_s: float = 5) -> None:
        self.wait_until_nav_state(PX4_CUSTOM_MAIN_MODE_AUTO, PX4_CUSTOM_SUB_MODE_AUTO_LOITER,
                                  timeout_s)

    def wait_until_reaches(self, target: Local2, acceptance_radius_m: float,
                           timeout_s: float) -> None:
        self.wait_for_position_ned(
            lambda s: horizontal_distance(s, target) <= acceptance_radius_m, timeout_s)
        log("Reached Goto target")

    def wait_until_heading(self, heading_deg: float, tolerance_deg: float,
                           timeout_s: float) -> None:
        def error_deg() -> float:
            heading = float(self._telemetry.heading().heading_deg)
            return abs((heading - heading_deg + 540.0) % 360.0 - 180.0)

        assert self.poll_condition_with_timeout(lambda: error_deg() <= tolerance_deg, timeout_s), \
            "Heading {} deg (+-{} deg) not reached within {} s".format(
                heading_deg, tolerance_deg, timeout_s)

    @contextmanager
    def monitor_goto(self) -> Iterator[None]:
        """Require Goto throughout the block."""
        self.wait_until_goto()

        def on_heartbeat(message: Any, _user_data: Any) -> None:
            if getattr(message, "component_id", MAV_COMP_ID_AUTOPILOT1) != MAV_COMP_ID_AUTOPILOT1:
                return
            custom_mode = int(json.loads(message.fields_json)["custom_mode"])
            self.check_in_callback(
                ((custom_mode >> 16) & 0xFF) == PX4_CUSTOM_MAIN_MODE_AUTO
                and ((custom_mode >> 24) & 0xFF) == PX4_CUSTOM_SUB_MODE_GOTO,
                "PX4 custom mode {:#x}, expected Goto".format(custom_mode))

        handle = self._mavlink_direct.subscribe_message("HEARTBEAT", on_heartbeat)
        try:
            yield
        finally:
            self._mavlink_direct.unsubscribe_message(handle)
        self._assert_no_callback_failures()

    # ------------------------------------------------------------------
    # Trajectory checks
    # ------------------------------------------------------------------

    def check_max_horizontal_speed(self, max_speed_m_s: float, duration_s: float) -> None:
        def check(sample: Any) -> Optional[str]:
            speed = math.hypot(sample.velocity.north_m_s, sample.velocity.east_m_s)
            if speed > max_speed_m_s:
                return "Horizontal speed {:.1f} m/s, expected <= {} m/s".format(
                    speed, max_speed_m_s)
            return None

        self.check_position_ned_for(check, duration_s)

    def close(self) -> List[str]:
        if self._heartbeat_handle is not None and self._mavlink_direct is not None:
            self._mavlink_direct.unsubscribe_message(self._heartbeat_handle)
            self._heartbeat_handle = None
        return super().close()
