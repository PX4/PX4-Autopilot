import math

import pytest

from autopilot_tester import (
    MAV_CMD_EXTERNAL_WIND_ESTIMATE, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
    MAV_RESULT_TEMPORARILY_REJECTED, AutopilotTester)

WIND_SPEED_M_S = 5.0
WIND_SPEED_ACCURACY_M_S = 1.5
# Azimuth the wind blows from.
WIND_DIRECTION_DEG = 90.0
WIND_DIRECTION_ACCURACY_DEG = 5.0
TAKEOFF_ALTITUDE_M = 5.0


def send_wind_estimate(tester: AutopilotTester, expected_result: int,
                       speed: float = WIND_SPEED_M_S,
                       speed_accuracy: float = WIND_SPEED_ACCURACY_M_S,
                       direction: float = WIND_DIRECTION_DEG,
                       direction_accuracy: float = WIND_DIRECTION_ACCURACY_DEG) -> None:
    tester.send_command_long(MAV_CMD_EXTERNAL_WIND_ESTIMATE, param1=speed,
                             param2=speed_accuracy, param3=direction,
                             param4=direction_accuracy, param5=math.nan, param6=math.nan,
                             param7=math.nan, expected_result=expected_result,
                             check_single_ack=True)


@pytest.mark.multicopter
def test_external_wind_estimate_on_ground(tester: AutopilotTester) -> None:
    """On the ground a valid wind estimate is accepted with one ACK, and an invalid one denied.

    Commander used to ACK UNSUPPORTED alongside EKF2's ACK, and invalid values were accepted.
    """
    tester.wait_until_ready()

    send_wind_estimate(tester, MAV_RESULT_ACCEPTED)
    # NaN accuracy means unknown.
    send_wind_estimate(tester, MAV_RESULT_ACCEPTED, speed_accuracy=math.nan,
                       direction_accuracy=math.nan)

    send_wind_estimate(tester, MAV_RESULT_DENIED, speed=math.nan)
    send_wind_estimate(tester, MAV_RESULT_DENIED, speed=-1.0)
    send_wind_estimate(tester, MAV_RESULT_DENIED, direction=math.nan)
    send_wind_estimate(tester, MAV_RESULT_DENIED, direction=-10.0)
    send_wind_estimate(tester, MAV_RESULT_DENIED, direction=370.0)
    send_wind_estimate(tester, MAV_RESULT_DENIED, speed_accuracy=-1.0)
    send_wind_estimate(tester, MAV_RESULT_DENIED, direction_accuracy=-5.0)


@pytest.mark.multicopter
def test_external_wind_estimate_in_air(tester: AutopilotTester) -> None:
    """In the air a wind estimate is temporarily rejected with one ACK, as it is only applied
    on the ground.

    It used to be ACKed ACCEPTED without being applied.
    """
    tester.wait_until_ready()
    tester.arm_and_take_off(TAKEOFF_ALTITUDE_M)

    send_wind_estimate(tester, MAV_RESULT_TEMPORARILY_REJECTED)

    tester.land()
    tester.wait_until_disarmed()
