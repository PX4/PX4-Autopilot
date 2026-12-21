---
pageClass: is-wide-page
---

# PositionSetpoint (повідомлення UORB)

Global position setpoint.

A single setpoint of the PositionSetpointTriplet (previous, current, next).
Only used as a nested type of PositionSetpointTriplet: it is not published on its own.
Set by the navigator and consumed by the position controllers and flight tasks.

**TOPICS:** position_setpoint

## Fields

| Назва                                                                                                                                                | Тип       | Unit [Frame] | Range/Enum                                                                     | Опис                                                                                                                                                                                          |
| ---------------------------------------------------------------------------------------------------------------------------------------------------- | --------- | ---------------------------------------------------------------- | ------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                                                                                                                  | `uint64`  | us                                                               |                                                                                | Time since system start                                                                                                                                                                       |
| <a id="fld_valid"></a>valid                                                                                                                          | `bool`    |                                                                  |                                                                                | True if the setpoint is valid                                                                                                                                                                 |
| <a id="fld_type"></a>type                                                                                                                            | `uint8`   |                                                                  | [SETPOINT_TYPE](#SETPOINT_TYPE)                           | Setpoint type, adjusts the behavior of the position controller                                                                                                                                |
| <a id="fld_vx"></a>vx                                                                                                                                | `float32` | m/s [NED]    |                                                                                | Velocity setpoint along the north axis                                                                                                                                                        |
| <a id="fld_vy"></a>vy                                                                                                                                | `float32` | m/s [NED]    |                                                                                | Velocity setpoint along the east axis                                                                                                                                                         |
| <a id="fld_vz"></a>vz                                                                                                                                | `float32` | m/s [NED]    |                                                                                | Velocity setpoint along the down axis                                                                                                                                                         |
| <a id="fld_lat"></a>lat                                                                                                                              | `float64` | deg                                                              |                                                                                | Latitude                                                                                                                                                                                      |
| <a id="fld_lon"></a>lon                                                                                                                              | `float64` | deg                                                              |                                                                                | Longitude                                                                                                                                                                                     |
| <a id="fld_alt"></a>alt                                                                                                                              | `float32` | m                                                                |                                                                                | Altitude setpoint, in the reference given by alt_ref (Invalid: NaN If unused)                                                         |
| <a id="fld_alt_ref"></a>alt_ref                                                                                                 | `uint8`   |                                                                  | [ALT_REF](#ALT_REF)                                       | Reference of alt. An unset reference means the setpoint has no valid altitude                                                                                                 |
| <a id="fld_yaw"></a>yaw                                                                                                                              | `float32` | rad                                                              | [-pi : pi] | Heading setpoint, only used in hover (Invalid: NaN Leave to flight task)                                                                                   |
| <a id="fld_loiter_radius"></a>loiter_radius                                                                                     | `float32` | m                                                                | [0 : INF]  | Loiter major axis radius                                                                                                                                                                      |
| <a id="fld_loiter_minor_radius"></a>loiter_minor_radius                                                    | `float32` | m                                                                | [0 : INF]  | Loiter minor axis radius (used for non-circular loiter shapes)                                                                                                             |
| <a id="fld_loiter_direction_counter_clockwise"></a>loiter_direction_counter_clockwise | `bool`    |                                                                  |                                                                                | Loiter direction is clockwise by default and can be changed using this field                                                                                                                  |
| <a id="fld_loiter_orientation"></a>loiter_orientation                                                                           | `float32` | rad                                                              | [-pi : pi] | Orientation of the loiter major axis with respect to true north                                                                                                                               |
| <a id="fld_loiter_pattern"></a>loiter_pattern                                                                                   | `uint8`   |                                                                  | [LOITER_TYPE](#LOITER_TYPE)                               | Loiter pattern to follow                                                                                                                                                                      |
| <a id="fld_acceptance_radius"></a>acceptance_radius                                                                             | `float32` | m                                                                |                                                                                | Horizontal acceptance radius                                                                                                                                                                  |
| <a id="fld_alt_acceptance_radius"></a>alt_acceptance_radius                                                | `float32` | m                                                                |                                                                                | Vertical acceptance radius (Invalid: NaN Let the navigator and guidance choose)                                                                            |
| <a id="fld_course"></a>course                                                                                                                        | `float32` | rad                                                              | [-pi : pi] | Course setpoint: desired direction of motion over the ground (Invalid: NaN If unused)                                                      |
| <a id="fld_cruising_speed"></a>cruising_speed                                                                                   | `float32` | m/s                                                              |                                                                                | Generally desired cruising speed (not a hard constraint) (Invalid: NaN or non-positive to use the default)                              |
| <a id="fld_gliding_enabled"></a>gliding_enabled                                                                                 | `bool`    |                                                                  |                                                                                | Commands the vehicle to glide if the capability is available (fixed-wing only)                                                                                             |
| <a id="fld_cruising_throttle"></a>cruising_throttle                                                                             | `float32` |                                                                  | [0 : 1]    | Generally desired cruising throttle (not a hard constraint), only has an effect for rover (Invalid: NaN or negative to use the default) |

## Enums

### SETPOINT_TYPE {#SETPOINT_TYPE}

Used in field(s): [type](#fld_type)

| Назва                                                                                                 | Тип     | Значення | Опис                                                                                 |
| ----------------------------------------------------------------------------------------------------- | ------- | -------- | ------------------------------------------------------------------------------------ |
| <a id="#SETPOINT_TYPE_POSITION"></a> SETPOINT_TYPE_POSITION | `uint8` | 0        | Position setpoint                                                                    |
| <a id="#SETPOINT_TYPE_VELOCITY"></a> SETPOINT_TYPE_VELOCITY | `uint8` | 1        | Velocity setpoint                                                                    |
| <a id="#SETPOINT_TYPE_LOITER"></a> SETPOINT_TYPE_LOITER     | `uint8` | 2        | Loiter setpoint                                                                      |
| <a id="#SETPOINT_TYPE_TAKEOFF"></a> SETPOINT_TYPE_TAKEOFF   | `uint8` | 3        | Takeoff setpoint                                                                     |
| <a id="#SETPOINT_TYPE_LAND"></a> SETPOINT_TYPE_LAND         | `uint8` | 4        | Land setpoint, altitude must be ignored, descend until landing                       |
| <a id="#SETPOINT_TYPE_IDLE"></a> SETPOINT_TYPE_IDLE         | `uint8` | 5        | Do nothing, switch off motors or keep at idle speed (multicopter) |

### ALT_REF {#ALT_REF}

Used in field(s): [alt_ref](#fld_alt_ref)

| Назва                                                                                   | Тип     | Значення | Опис                                                                               |
| --------------------------------------------------------------------------------------- | ------- | -------- | ---------------------------------------------------------------------------------- |
| <a id="#ALT_REF_UNSET"></a> ALT_REF_UNSET     | `uint8` | 0        | Not set: alt is not valid                                          |
| <a id="#ALT_REF_AMSL"></a> ALT_REF_AMSL       | `uint8` | 1        | Above mean sea level                                                               |
| <a id="#ALT_REF_TERRAIN"></a> ALT_REF_TERRAIN | `uint8` | 2        | Above the terrain below the vehicle, which follows the terrain along the whole leg |

### LOITER_TYPE {#LOITER_TYPE}

Used in field(s): [loiter_pattern](#fld_loiter_pattern)

| Назва                                                                                                   | Тип     | Значення | Опис                    |
| ------------------------------------------------------------------------------------------------------- | ------- | -------- | ----------------------- |
| <a id="#LOITER_TYPE_ORBIT"></a> LOITER_TYPE_ORBIT             | `uint8` | 0        | Circular pattern        |
| <a id="#LOITER_TYPE_FIGUREEIGHT"></a> LOITER_TYPE_FIGUREEIGHT | `uint8` | 1        | Pattern resembling an 8 |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/PositionSetpoint.msg)

:::details
Click here to see original file

```c
# Global position setpoint
#
# A single setpoint of the PositionSetpointTriplet (previous, current, next).
# Only used as a nested type of PositionSetpointTriplet: it is not published on its own.
# Set by the navigator and consumed by the position controllers and flight tasks.

uint64 timestamp # [us] Time since system start

bool valid # True if the setpoint is valid
uint8 type # [@enum SETPOINT_TYPE] Setpoint type, adjusts the behavior of the position controller
uint8 SETPOINT_TYPE_POSITION = 0 # Position setpoint
uint8 SETPOINT_TYPE_VELOCITY = 1 # Velocity setpoint
uint8 SETPOINT_TYPE_LOITER = 2 # Loiter setpoint
uint8 SETPOINT_TYPE_TAKEOFF = 3 # Takeoff setpoint
uint8 SETPOINT_TYPE_LAND = 4 # Land setpoint, altitude must be ignored, descend until landing
uint8 SETPOINT_TYPE_IDLE = 5 # Do nothing, switch off motors or keep at idle speed (multicopter)

float32 vx # [m/s] [@frame NED] Velocity setpoint along the north axis
float32 vy # [m/s] [@frame NED] Velocity setpoint along the east axis
float32 vz # [m/s] [@frame NED] Velocity setpoint along the down axis

float64 lat # [deg] Latitude
float64 lon # [deg] Longitude
float32 alt # [m] [@invalid NaN If unused] Altitude setpoint, in the reference given by alt_ref
uint8 alt_ref # [@enum ALT_REF] Reference of alt. An unset reference means the setpoint has no valid altitude
uint8 ALT_REF_UNSET = 0 # Not set: alt is not valid
uint8 ALT_REF_AMSL = 1 # Above mean sea level
uint8 ALT_REF_TERRAIN = 2 # Above the terrain below the vehicle, which follows the terrain along the whole leg
float32 yaw # [rad] [@range -pi, pi] [@invalid NaN Leave to flight task] Heading setpoint, only used in hover

float32 loiter_radius # [m] [@range 0, INF] Loiter major axis radius
float32 loiter_minor_radius # [m] [@range 0, INF] Loiter minor axis radius (used for non-circular loiter shapes)
bool loiter_direction_counter_clockwise # Loiter direction is clockwise by default and can be changed using this field
float32 loiter_orientation # [rad] [@range -pi, pi] Orientation of the loiter major axis with respect to true north
uint8 loiter_pattern # [@enum LOITER_TYPE] Loiter pattern to follow
uint8 LOITER_TYPE_ORBIT = 0 # Circular pattern
uint8 LOITER_TYPE_FIGUREEIGHT = 1 # Pattern resembling an 8

float32 acceptance_radius # [m] Horizontal acceptance radius
float32 alt_acceptance_radius # [m] [@invalid NaN Let the navigator and guidance choose] Vertical acceptance radius

float32 course # [rad] [@range -pi, pi] [@invalid NaN If unused] Course setpoint: desired direction of motion over the ground
float32 cruising_speed # [m/s] [@invalid NaN or non-positive to use the default] Generally desired cruising speed (not a hard constraint)
bool gliding_enabled # Commands the vehicle to glide if the capability is available (fixed-wing only)
float32 cruising_throttle # [-] [@range 0, 1] [@invalid NaN or negative to use the default] Generally desired cruising throttle (not a hard constraint), only has an effect for rover
```

:::
