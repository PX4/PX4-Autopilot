"""Simulated time has to run on when a topic that the logger waits for stops, or never starts.

In lockstep the simulator waits for PX4 in every step, and the logger waits for vehicle_attitude
(without EKF2) or ekf2_timestamps (with EKF2). They must not wait for each other.
"""

import json
import time
from typing import Any, List

import pytest
from mavsdk.plugins.failure import FailureType, FailureUnit  # type: ignore

from autopilot_tester import AutopilotTester

# How far simulated time has to get, and how long that may take on a busy host.
SIMULATED_TIME_S = 5.0
HOST_TIMEOUT_S = 60.0


def check_time_runs(tester: AutopilotTester) -> None:
    """Read the time from SYSTEM_TIME. The clock of the tester is the time of the last attitude,
    and no estimator publishes one in these tests."""
    times_s: List[float] = []

    def on_message(message: Any, _user_data: Any) -> None:
        times_s.append(json.loads(message.fields_json)["time_boot_ms"] / 1000.0)

    handle = tester._mavlink_direct.subscribe_message("SYSTEM_TIME", on_message)
    try:
        deadline = time.monotonic() + HOST_TIMEOUT_S
        while not times_s or times_s[-1] - times_s[0] < SIMULATED_TIME_S:
            assert time.monotonic() < deadline, \
                "Simulated time stands still, last SYSTEM_TIME: {}".format(times_s[-1:])
            time.sleep(0.01)
    finally:
        tester._mavlink_direct.unsubscribe_message(handle)


@pytest.mark.no_estimator
def test_time_runs_without_estimator(tester: AutopilotTester) -> None:
    # GIVEN: EKF2 is off, and nothing else publishes vehicle_attitude
    # WHEN: PX4 has booted
    # THEN: simulated time runs
    check_time_runs(tester)


@pytest.mark.imu_failure_injection
def test_time_runs_without_accelerometer(tester: AutopilotTester) -> None:
    # GIVEN: a vehicle on the ground, with EKF2 running
    tester.wait_until_ready()
    tester.set_param_int("SYS_FAILURE_EN", 1)

    # WHEN: the only accelerometer stops, and EKF2 with it
    tester.inject_failure(FailureUnit.SENSOR_ACCEL, FailureType.OFF)

    # THEN: simulated time runs
    check_time_runs(tester)
