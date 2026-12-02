"""AutopilotTester for taking off from a moving platform.

SIH simulates the platform as a ground plane moving north with SIH_PLAT_VN, so a vehicle on
the ground moves with it.
"""

import math
from typing import Any, Tuple

from autopilot_tester import (AutopilotTester, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT,
                              MAV_FRAME_GLOBAL_RELATIVE_ALT, raw_mission_item)
from geometry import CoordinateTransformation


class AutopilotTesterMovingPlatform(AutopilotTester):

    def platform_velocity_ne(self) -> Tuple[float, float]:
        return self.get_param_float("SIH_PLAT_VN"), 0.0

    def drag_per_kg(self) -> float:
        """SIH's first order drag deceleration per airspeed [1/s]."""
        return self.get_param_float("SIH_KDV") / self.get_param_float("SIH_MASS")

    def takeoff_speed(self) -> Tuple[float, float]:
        """The takeoff climb rate [m/s] and the height above ground it applies below [m], where
        the takeoff has left the ground and eased into the climb."""
        return self.get_param_float("MPC_TKO_SPEED"), 1.5

    def estimated_velocity_ne(self) -> Tuple[float, float]:
        velocity = self._telemetry.position_velocity_ned().velocity
        return float(velocity.north_m_s), float(velocity.east_m_s)

    def wait_until_estimate_tracks_platform(self, tolerance_m_s: float, timeout_s: float) -> None:
        """Wait until the platform reached its velocity and the estimate follows it."""
        platform_ne = self.platform_velocity_ne()

        def tracking() -> bool:
            estimate_ne = self.estimated_velocity_ne()
            return math.dist(estimate_ne, platform_ne) < tolerance_m_s

        assert self.poll_condition_with_timeout(tracking, timeout_s), \
            "Estimated velocity {} doesn't follow the platform velocity {}".format(
                self.estimated_velocity_ne(), platform_ne)

    def upload_takeoff_mission_here(self, altitude_m: float, takeoff_ne_m: Tuple[float, float],
                                    waypoint_ne_m: Tuple[float, float]) -> None:
        """Upload a takeoff and one waypoint, both relative to the current position."""
        position = self._telemetry.position()
        assert math.isfinite(position.latitude_deg) and math.isfinite(position.longitude_deg), \
            "No global position"
        ct = CoordinateTransformation(position.latitude_deg, position.longitude_deg)

        def item(seq: int, command: int, north_m: float, east_m: float, current: int = 0) -> Any:
            latitude_deg, longitude_deg = ct.global_from_local(north_m, east_m)
            return raw_mission_item(seq, command, MAV_FRAME_GLOBAL_RELATIVE_ALT,
                                    x=round(latitude_deg * 1e7), y=round(longitude_deg * 1e7),
                                    z=altitude_m, current=current)

        self.upload_mission_raw([
            item(0, MAV_CMD_NAV_TAKEOFF, *takeoff_ne_m, current=1),
            item(1, MAV_CMD_NAV_WAYPOINT, *waypoint_ne_m),
        ])
