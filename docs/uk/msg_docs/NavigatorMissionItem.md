---
pageClass: is-wide-page
---

# NavigatorMissionItem (UORB message)

Navigator mission item.

The mission item that navigator is currently executing, for example while flying a mission or a mission-based RTL.
Published by `navigator` whenever it starts a new item, for logging.
Used by `vision_target_estimator` to get the position of the current landing item.

**TOPICS:** navigator_mission_item

## Fields

| Назва                                                                                               | Тип       | Unit [Frame] | Range/Enum                                                                     | Опис                                                                                                                                     |
| --------------------------------------------------------------------------------------------------- | --------- | ---------------------------------------------------------------- | ------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                                                                 | `uint64`  | us                                                               |                                                                                | Time since system start                                                                                                                  |
| <a id="fld_sequence_current"></a>sequence_current                              | `uint16`  |                                                                  |                                                                                | Sequence number of the current mission item                                                                                              |
| <a id="fld_nav_cmd"></a>nav_cmd                                                | `uint16`  |                                                                  |                                                                                | Navigation command, as defined by MAVLink MAV_CMD                                                                   |
| <a id="fld_latitude"></a>latitude                                                                   | `float32` | deg                                                              |                                                                                | Latitude                                                                                                                                 |
| <a id="fld_longitude"></a>longitude                                                                 | `float32` | deg                                                              |                                                                                | Longitude                                                                                                                                |
| <a id="fld_time_inside"></a>time_inside                                        | `float32` | s                                                                |                                                                                | Time the vehicle has to stay inside the acceptance radius before the item is considered reached                                          |
| <a id="fld_acceptance_radius"></a>acceptance_radius                            | `float32` | m                                                                |                                                                                | Radius around the item position within which the item is considered reached                                                              |
| <a id="fld_loiter_radius"></a>loiter_radius                                    | `float32` | m                                                                |                                                                                | Loiter radius. 0 for a VTOL to hover, negative for counter-clockwise                                                     |
| <a id="fld_yaw"></a>yaw                                                                             | `float32` | rad [NED]    | [-pi : pi] | Yaw setpoint (Invalid: NaN to not change yaw)                                                         |
| <a id="fld_altitude"></a>altitude                                                                   | `float32` | m                                                                |                                                                                | Altitude, referenced as defined by `frame`                                                                                               |
| <a id="fld_frame"></a>frame                                                                         | `uint8`   |                                                                  | [FRAME](#FRAME)                                                                | Frame of the item, a subset of MAVLink MAV_FRAME. Defines how `altitude` is referenced              |
| <a id="fld_origin"></a>origin                                                                       | `uint8`   |                                                                  | [ORIGIN](#ORIGIN)                                                              | Where the mission item was generated                                                                                                     |
| <a id="fld_loiter_exit_xtrack"></a>loiter_exit_xtrack     | `bool`    |                                                                  |                                                                                | Loiter exit location. False: from the center of the loiter, true: from the exit location |
| <a id="fld_force_heading"></a>force_heading                                    | `bool`    |                                                                  |                                                                                | True if the heading needs to be reached before the item is considered reached                                                            |
| <a id="fld_autocontinue"></a>autocontinue                                                           | `bool`    |                                                                  |                                                                                | True if the next mission item should follow after this one                                                                               |
| <a id="fld_vtol_back_transition"></a>vtol_back_transition | `bool`    |                                                                  |                                                                                | True if the item is part of a VTOL back transition sequence                                                                              |

## Enums

### FRAME {#FRAME}

Used in field(s): [frame](#fld_frame)

| Назва                                                                                                                                                         | Тип     | Значення | Опис                                                                                                                   |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------- | -------- | ---------------------------------------------------------------------------------------------------------------------- |
| <a id="#FRAME_GLOBAL"></a> FRAME_GLOBAL                                                                                                  | `uint8` | 0        | Altitude above mean sea level (AMSL)                                                                |
| <a id="#FRAME_MISSION"></a> FRAME_MISSION                                                                                                | `uint8` | 2        | Item without a position, such as a DO command. `latitude`, `longitude` and `altitude` are unused       |
| <a id="#FRAME_GLOBAL_RELATIVE_ALT"></a> FRAME_GLOBAL_RELATIVE_ALT                              | `uint8` | 3        | Altitude relative to the home position                                                                                 |
| <a id="#FRAME_GLOBAL_INT"></a> FRAME_GLOBAL_INT                                                                     | `uint8` | 5        | Deprecated MAVLink synonym of FRAME_GLOBAL                                                        |
| <a id="#FRAME_GLOBAL_RELATIVE_ALT_INT"></a> FRAME_GLOBAL_RELATIVE_ALT_INT | `uint8` | 6        | Deprecated MAVLink synonym of FRAME_GLOBAL_RELATIVE_ALT |
| <a id="#FRAME_GLOBAL_TERRAIN_ALT"></a> FRAME_GLOBAL_TERRAIN_ALT                                | `uint8` | 10       | Altitude above the terrain below the item                                                                              |
| <a id="#FRAME_GLOBAL_TERRAIN_ALT_INT"></a> FRAME_GLOBAL_TERRAIN_ALT_INT   | `uint8` | 11       | Deprecated MAVLink synonym of FRAME_GLOBAL_TERRAIN_ALT  |

### ORIGIN {#ORIGIN}

Used in field(s): [origin](#fld_origin)

| Назва                                                            | Тип     | Значення | Опис                           |
| ---------------------------------------------------------------- | ------- | -------- | ------------------------------ |
| <a id="#ORIGIN_MAVLINK"></a> ORIGIN_MAVLINK | `uint8` | 0        | Uploaded through MAVLink       |
| <a id="#ORIGIN_ONBOARD"></a> ORIGIN_ONBOARD | `uint8` | 1        | Generated onboard by navigator |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/NavigatorMissionItem.msg)

:::details
Click here to see original file

```c
# Navigator mission item
#
# The mission item that navigator is currently executing, for example while flying a mission or a mission-based RTL.
# Published by `navigator` whenever it starts a new item, for logging.
# Used by `vision_target_estimator` to get the position of the current landing item.

uint64 timestamp # [us] Time since system start

uint16 sequence_current # [-] Sequence number of the current mission item

uint16 nav_cmd # [-] Navigation command, as defined by MAVLink MAV_CMD

float32 latitude # [deg] Latitude
float32 longitude # [deg] Longitude

float32 time_inside # [s] Time the vehicle has to stay inside the acceptance radius before the item is considered reached
float32 acceptance_radius # [m] Radius around the item position within which the item is considered reached
float32 loiter_radius # [m] Loiter radius. 0 for a VTOL to hover, negative for counter-clockwise
float32 yaw # [rad] [@range -pi, pi] [@frame NED] [@invalid NaN to not change yaw] Yaw setpoint
float32 altitude # [m] Altitude, referenced as defined by `frame`

uint8 frame # [@enum FRAME] Frame of the item, a subset of MAVLink MAV_FRAME. Defines how `altitude` is referenced
uint8 FRAME_GLOBAL = 0 # Altitude above mean sea level (AMSL)
uint8 FRAME_MISSION = 2 # Item without a position, such as a DO command. `latitude`, `longitude` and `altitude` are unused
uint8 FRAME_GLOBAL_RELATIVE_ALT = 3 # Altitude relative to the home position
uint8 FRAME_GLOBAL_INT = 5 # Deprecated MAVLink synonym of FRAME_GLOBAL
uint8 FRAME_GLOBAL_RELATIVE_ALT_INT = 6 # Deprecated MAVLink synonym of FRAME_GLOBAL_RELATIVE_ALT
uint8 FRAME_GLOBAL_TERRAIN_ALT = 10 # Altitude above the terrain below the item
uint8 FRAME_GLOBAL_TERRAIN_ALT_INT = 11 # Deprecated MAVLink synonym of FRAME_GLOBAL_TERRAIN_ALT

uint8 origin # [@enum ORIGIN] Where the mission item was generated
uint8 ORIGIN_MAVLINK = 0 # Uploaded through MAVLink
uint8 ORIGIN_ONBOARD = 1 # Generated onboard by navigator

bool loiter_exit_xtrack # Loiter exit location. False: from the center of the loiter, true: from the exit location
bool force_heading # True if the heading needs to be reached before the item is considered reached
bool autocontinue # True if the next mission item should follow after this one
bool vtol_back_transition # True if the item is part of a VTOL back transition sequence
```

:::
