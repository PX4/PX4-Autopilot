#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#

import json
import math
from contextlib import ExitStack
from queue import Empty, SimpleQueue
from typing import Any, Dict, NamedTuple, Optional, Tuple

import pytest
from mavsdk.plugins.telemetry import FlightMode  # type: ignore

from autopilot_tester import (
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT, MAV_CMD_REQUEST_MESSAGE,
    MAV_FRAME_GLOBAL_RELATIVE_ALT, MAVLINK_MSG_ID_HOME_POSITION, AutopilotTester, log,
    raw_mission_item)
from geometry import CoordinateTransformation

MAV_CMD_DO_SET_HOME = 179
ALTITUDE_M = 20
HOME_DROP_M = 5
RADIUS_M = 2.0
ALT_RADIUS_M = 0.8
POSITION_RATE_HZ = 50


class _Sample(NamedTuple):
    position: Dict[str, int]
    home: Dict[str, int]
    sequence: int
    in_mission: bool


def _check_recovery(tester: AutopilotTester, target: CoordinateTransformation,
                    samples: SimpleQueue[_Sample]) -> None:
    new_home_mm: Optional[int] = None
    missed = returned = False
    outward_start: Optional[Tuple[int, float]] = None
    start_ms: Optional[int] = None
    last_ms = -1

    while True:
        try:
            pos, home, sequence, in_mission = samples.get(timeout=5)
        except Empty:
            pytest.fail("No GLOBAL_POSITION_INT for 5 seconds")

        now_ms = pos["time_boot_ms"]
        if now_ms <= last_ms:
            continue
        gap_ms = now_ms - last_ms
        last_ms = now_ms
        if start_ms is None:
            start_ms = now_ms
        assert now_ms - start_ms < 180_000, \
            f"WP2 recovery timed out ({new_home_mm=}, {missed=}, {returned=}, {sequence=})"
        if sequence > 2:
            assert missed, "Mission advanced without a confirmed WP2 miss"

        north, east = target.local_from_global(pos["lat"] / 1e7, pos["lon"] / 1e7)
        pending = sequence == 2 and in_mission
        error_mm = pos["alt"] - home["altitude"] - ALTITUDE_M * 1000
        if new_home_mm is None:
            # Move the relative-altitude target down late enough to miss it at 10 m/s.
            if (pending and -12 <= north <= -6 and abs(east) < 1 and pos["vx"] > 500
                    and abs(error_mm) < ALT_RADIUS_M * 1000):
                new_home_mm = home["altitude"] - HOME_DROP_M * 1000
                tester.send_command_int(MAV_CMD_DO_SET_HOME, x=home["latitude"],
                                        y=home["longitude"], z=new_home_mm / 1000)
                tester.send_command_long(MAV_CMD_REQUEST_MESSAGE,
                                         param1=MAVLINK_MSG_ID_HOME_POSITION)
            continue

        # Require the new home as well as the command ACK. Its report may lag the crossing.
        home_confirmed = abs(home["altitude"] - new_home_mm) < 150
        altitude_ok = abs(error_mm) <= ALT_RADIUS_M * 1000
        if not missed:
            if pending and home_confirmed and north > 2.1 and not altitude_ok:
                missed = True
                log(f"Missed WP2 by {north:.2f} m north, altitude error {error_mm / 1000:.2f} m")
            continue

        distance = math.hypot(north, east)
        if not returned:
            assert in_mission, "Left Mission mode before recovering WP2"
            # MISSION_CURRENT can advance between GLOBAL_POSITION_INT samples.
            # Check the first WP3 sample too, but never bridge a telemetry gap.
            transition = sequence == 3 and gap_ms <= 5 * 1000 / POSITION_RATE_HZ
            if (pending or transition) and home_confirmed and altitude_ok and distance <= RADIUS_M:
                returned = True
                log(f"Re-entered WP2 at {distance:.2f} m, altitude error {error_mm / 1000:.2f} m"
                    f" (seq={sequence}, gap={gap_ms} ms)")

        if sequence > 2:
            assert returned, "Mission advanced before re-entering WP2"
            return

        # Allow the initial overshoot. Fail on sustained outward motion at the correct altitude.
        if pending and home_confirmed and altitude_ok and distance > 2.1:
            radial_speed = (north * pos["vx"] + east * pos["vy"]) / (100 * distance)
            if radial_speed > 0.3:
                if outward_start is None:
                    outward_start = now_ms, distance
                since_ms, start_distance = outward_start
                if now_ms - since_ms >= 10_000 and distance - start_distance >= 10:
                    pytest.fail(f"Diverging from pending WP2 at {distance:.2f} m")
                continue
        outward_start = None


@pytest.mark.multicopter
def test_missed_waypoint_recovery(tester: AutopilotTester) -> None:
    """A missed waypoint must be recaptured before the mission advances (#27730, #28374)."""
    tester.wait_until_ready()
    for name, value in (("NAV_ACC_RAD", RADIUS_M), ("NAV_MC_ALT_RAD", ALT_RADIUS_M),
                        ("MPC_XY_VEL_MAX", 12.0), ("MPC_XY_CRUISE", 10.0),
                        ("MPC_Z_V_AUTO_DN", 1.0)):
        tester.set_param_float(name, value)
        assert abs(tester.get_param_float(name) - value) < 0.01
    tester._telemetry.set_rate_position(POSITION_RATE_HZ)
    origin = tester.get_coordinate_transformation()

    def item(seq: int, command: int, north_m: float, altitude_m: float = ALTITUDE_M) -> Any:
        lat, lon = origin.global_from_local(north_m, 0.0)
        return raw_mission_item(seq, command, MAV_FRAME_GLOBAL_RELATIVE_ALT,
                                x=round(lat * 1e7), y=round(lon * 1e7), z=altitude_m,
                                param2=RADIUS_M if command == MAV_CMD_NAV_WAYPOINT else 0.0,
                                current=int(seq == 0))

    mission = [
        item(0, MAV_CMD_NAV_TAKEOFF, 0),
        item(1, MAV_CMD_NAV_WAYPOINT, 60),
        item(2, MAV_CMD_NAV_WAYPOINT, 100),
        item(3, MAV_CMD_NAV_WAYPOINT, 140),
        # After lowering home, the original ground is 5 m above the new home.
        item(4, MAV_CMD_NAV_LAND, 140, HOME_DROP_M),
    ]
    tester.upload_mission_raw(mission)
    target = CoordinateTransformation(mission[2].x / 1e7, mission[2].y / 1e7)
    home = tester.get_home_position()
    sequence = -1
    in_mission = False
    samples: SimpleQueue[_Sample] = SimpleQueue()
    system_id = tester._target_system_id()
    observer = tester._mavlink_direct

    def on_mode(mode: FlightMode, _user_data: Any) -> None:
        nonlocal in_mission
        in_mission = mode == FlightMode.MISSION

    def on_message(message: Any, _user_data: Any) -> None:
        nonlocal home, sequence
        if message.system_id != system_id:
            return
        fields = json.loads(message.fields_json)
        if message.message_name == "HOME_POSITION":
            home = fields
        elif message.message_name == "MISSION_CURRENT":
            # This mission has no jumps. A stale report must not undo advancement past WP2.
            sequence = max(sequence, fields["seq"])
        else:
            # Snapshot the state at receipt, including samples arriving during command ACKs.
            samples.put(_Sample(fields, home, sequence, in_mission))

    with ExitStack() as subscriptions:
        handle = tester._telemetry.subscribe_flight_mode(on_mode)
        subscriptions.callback(tester._telemetry.unsubscribe_flight_mode, handle)
        for name in ("HOME_POSITION", "MISSION_CURRENT", "GLOBAL_POSITION_INT"):
            handle = observer.subscribe_message(name, on_message)
            subscriptions.callback(observer.unsubscribe_message, handle)

        tester.arm()
        tester.start_mission_raw_and_wait_for_sequence(2)
        _check_recovery(tester, target, samples)

    tester.wait_for_mission_raw_finished(60)
    tester.wait_until_disarmed(60)
