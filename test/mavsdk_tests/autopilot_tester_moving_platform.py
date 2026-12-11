"""AutopilotTester for taking off from a moving platform.

SIH simulates the platform as a ground plane moving north with SIH_PLAT_VN, so a vehicle on
the ground moves with it.
"""

import math
from typing import Any, Callable, Optional, Tuple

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

    def position_ne(self) -> Tuple[float, float]:
        north_m, east_m, _ = self.get_current_position_ned()
        return north_m, east_m

    def track_distance_m(self, point_ne: Tuple[float, float], timeout_s: float,
                         until: Optional[Callable[[], bool]] = None) -> Tuple[float, float]:
        """Track the horizontal distance to point_ne and return (now, closest) [m].

        Tracks until until() is true, which has to happen within timeout_s, or for timeout_s
        without until.
        """
        start_m = math.dist(self.position_ne(), point_ne)
        closest_m = [start_m]

        def track() -> bool:
            closest_m[0] = min(closest_m[0], math.dist(self.position_ne(), point_ne))
            return until is not None and until()

        done = self.poll_condition_with_timeout(track, timeout_s)
        assert done or until is None, "Not done within {} s".format(timeout_s)
        return start_m, closest_m[0]

    def approach_m(self, point_ne: Tuple[float, float], timeout_s: float) -> float:
        """How much closer the vehicle gets to point_ne within timeout_s than it is now [m]."""
        start_m, closest_m = self.track_distance_m(point_ne, timeout_s)
        return start_m - closest_m

    def upload_takeoff_mission(self, altitude_m: float, takeoff_ne_m: Tuple[float, float],
                               waypoint_ne_m: Tuple[float, float]) -> None:
        """Upload a takeoff item and a waypoint relative to the current position."""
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
