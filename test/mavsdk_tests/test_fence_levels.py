"""Fence action items in the upload and download of a geofence plan."""

import math
from dataclasses import dataclass, field, replace
from typing import Any, List

import pytest
from mavsdk.plugins.mission_raw import MissionRawResult  # type: ignore

from autopilot_tester import MAV_FRAME_GLOBAL_INT, MAV_FRAME_MISSION, raw_mission_item
from autopilot_tester_geofence import MAV_MISSION_TYPE_FENCE, AutopilotTesterGeofence
from geofence_geometry import (
    MAV_FENCE_ACTION_CONTINGENCY, MAV_FENCE_ACTION_DEFAULT, MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
    MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
    MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, MAV_CMD_NAV_SET_FENCE_ACTION)

MAV_CMD_NAV_FENCE_RETURN_POINT = 5000
MAV_FRAME_GLOBAL = 0

# Fence items stored by a default build (CONFIG_NUM_FENCE_ITEMS_SUPPORTED).
STORED_ITEMS = 64

# MAVSDK reports MAV_MISSION_INVALID and MAV_MISSION_INVALID_PARAM1 to 7 as the same result.
INVALID = MissionRawResult.INVALID_ARGUMENT
NO_SPACE = MissionRawResult.TOO_MANY_MISSION_ITEMS
# MAVSDK's result for MAV_MISSION_ERROR.
MISPLACED = MissionRawResult.PROTOCOL_ERROR


@dataclass(frozen=True)
class FenceItem:
    command: int
    param1: float
    latitude: int = 0
    longitude: int = 0
    frame: int = MAV_FRAME_GLOBAL_INT
    # The fallback action of an action item. Only uploaded: PX4 returns MAV_FENCE_ACTION_DEFAULT.
    param2: float = field(default=0.0, compare=False)


def action_item(action: float) -> FenceItem:
    return FenceItem(MAV_CMD_NAV_SET_FENCE_ACTION, action, frame=MAV_FRAME_MISSION)


@pytest.mark.multicopter
def test_fence_levels_upload_and_download(tester_geofence: AutopilotTesterGeofence) -> None:
    """Action items are stored and returned with the areas. Other actions, fallback actions, an
    action item that is not directly followed by its area and a plan that does not fit the storage
    are rejected, and the active plan stays as it was. Which areas an action item applies to is
    unit tested in Navigator."""
    tester = tester_geofence
    tester.wait_until_ready()
    ct = tester.get_coordinate_transformation()

    def area(command: int, action: float = MAV_FENCE_ACTION_DEFAULT,
             vertices: int = 3) -> List[FenceItem]:
        """One area with Home on its allowed side, behind an action item if it is in the
        contingency geofence: a regular polygon, or a circle."""
        if command == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
            param1, center, radius_m = float(vertices), (0.0, 0.0), 3000.0
        elif command == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
            param1, center, radius_m = float(vertices), (500.0, 0.0), 100.0
        elif command == MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
            param1, center, radius_m, vertices = 20000.0, (0.0, 0.0), 0.0, 1
        else:
            param1, center, radius_m, vertices = 50.0, (500.0, -500.0), 0.0, 1

        items = [action_item(action)] if action != MAV_FENCE_ACTION_DEFAULT else []
        for i in range(vertices):
            angle = 2.0 * math.pi * i / vertices
            latitude_deg, longitude_deg = ct.global_from_local(
                center[0] + radius_m * math.cos(angle), center[1] + radius_m * math.sin(angle))
            items.append(FenceItem(command, param1, round(latitude_deg * 1e7),
                                   round(longitude_deg * 1e7)))
        return items

    def upload(items: List[FenceItem]) -> Any:
        return tester.upload_fence_items([
            raw_mission_item(seq, item.command, item.frame, x=item.latitude, y=item.longitude,
                             param1=item.param1, param2=item.param2,
                             # MAVSDK requires a current item.
                             current=1 if seq == 0 else 0, autocontinue=0,
                             mission_type=MAV_MISSION_TYPE_FENCE)
            for seq, item in enumerate(items)])

    def stored() -> List[FenceItem]:
        items = tester.download_fence_items()
        # Action items come back without fallback actions.
        assert all(item.param2 == item.param3 == MAV_FENCE_ACTION_DEFAULT
                   for item in items if item.command == MAV_CMD_NAV_SET_FENCE_ACTION)
        return [FenceItem(item.command, item.param1, item.x, item.y, item.frame) for item in items]

    def round_trip(label: str, items: List[FenceItem]) -> None:
        assert upload(items) == MissionRawResult.SUCCESS, label
        assert stored() == items, label

    def reject(label: str, items: List[FenceItem], result: Any, active: List[FenceItem]) -> None:
        assert upload(items) == result, label
        assert stored() == active, label + ": the active plan changed"

    polygons = (MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)
    polygon, circle = polygons[0], MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION

    # MAV_FENCE_ACTION_DEFAULT can also be sent as NaN, and is returned as 0.
    assert upload([action_item(math.nan)] + area(circle)) == MissionRawResult.SUCCESS
    assert stored() == [action_item(MAV_FENCE_ACTION_DEFAULT)] + area(circle)

    # Any frame is accepted (QGroundControl sends MAV_FRAME_GLOBAL), read back as MAV_FRAME_MISSION.
    global_frame = replace(action_item(MAV_FENCE_ACTION_CONTINGENCY), frame=MAV_FRAME_GLOBAL)
    assert upload([global_frame] + area(circle)) == MissionRawResult.SUCCESS
    assert stored() == [action_item(MAV_FENCE_ACTION_CONTINGENCY)] + area(circle)

    mixed: List[FenceItem] = []
    for command in polygons + (MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, circle):
        for action in (MAV_FENCE_ACTION_DEFAULT, MAV_FENCE_ACTION_CONTINGENCY):
            round_trip("command {}, action {}".format(command, action), area(command, action))
            mixed += area(command, action)
    # An area without an action item is in the emergency geofence, but an action item may say so.
    mixed += [action_item(MAV_FENCE_ACTION_DEFAULT)] + area(circle)
    round_trip("areas of both levels", mixed)

    # PX4 supports only the two actions configured on the vehicle, and no fallback actions.
    for action in [float(value) for value in range(1, 9)] + [math.inf, -math.inf, -1.0, 0.5, 10.0]:
        reject("action {}".format(action), [action_item(action)] + area(circle), INVALID, mixed)
    contingency = action_item(MAV_FENCE_ACTION_CONTINGENCY)
    for fallback in (MAV_FENCE_ACTION_CONTINGENCY, 5.0):
        items = [replace(contingency, param2=fallback)] + area(circle)
        reject("fallback {}".format(fallback), items, INVALID, mixed)

    # An action item must be directly followed by its polygon or circle.
    return_point = replace(area(circle)[0], command=MAV_CMD_NAV_FENCE_RETURN_POINT, param1=0.0)
    for label, items in (
            ("return point after an action item", [contingency, return_point] + area(circle)),
            ("two action items", [contingency, contingency] + area(circle)),
            ("action item at the end", area(circle) + [contingency])):
        reject(label, items, MISPLACED, mixed)

    # Action items count toward the storage, and one polygon may fill the rest.
    full = area(polygon, MAV_FENCE_ACTION_CONTINGENCY, STORED_ITEMS - 1)
    round_trip("full storage", full)
    reject("one item more than PX4 stores", full + [return_point], NO_SPACE, full)
