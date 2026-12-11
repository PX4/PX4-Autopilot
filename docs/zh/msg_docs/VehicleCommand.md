---
pageClass: is-wide-page
---

# VehicleCommand (UORB message)

Vehicle Command uORB message. Used for commanding a mission / action / etc. Follows the MAVLink COMMAND_INT / COMMAND_LONG definition.

**TOPICS:** vehicle_command gimbal_v1_command vehicle_command_mode_executor

## Fields

| 参数名                                                                    | 类型        | Unit [Frame] | Range/Enum | 描述                                                                                                                                                                                                                   |
| ---------------------------------------------------------------------- | --------- | ---------------------------------------------------------------- | ---------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                                    | `uint64`  | us                                                               |            | Time since system start.                                                                                                                                                                             |
| <a id="fld_param1"></a>param1                                          | `float32` |                                                                  |            | Parameter 1, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param2"></a>param2                                          | `float32` |                                                                  |            | Parameter 2, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param3"></a>param3                                          | `float32` |                                                                  |            | Parameter 3, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param4"></a>param4                                          | `float32` |                                                                  |            | Parameter 4, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param5"></a>param5                                          | `float64` |                                                                  |            | Parameter 5, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param6"></a>param6                                          | `float64` |                                                                  |            | Parameter 6, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_param7"></a>param7                                          | `float32` |                                                                  |            | Parameter 7, as defined by MAVLink uint16 VEHICLE_CMD enum.                                                                                                                     |
| <a id="fld_command"></a>command                                        | `uint32`  |                                                                  |            | Command ID.                                                                                                                                                                                          |
| <a id="fld_target_system"></a>target_system       | `uint32`  |                                                                  |            | System which should execute the command.                                                                                                                                                             |
| <a id="fld_target_component"></a>target_component | `uint8`   |                                                                  |            | Component which should execute the command, 0 for all components.                                                                                                                                    |
| <a id="fld_source_system"></a>source_system       | `uint32`  |                                                                  |            | System sending the command.                                                                                                                                                                          |
| <a id="fld_source_component"></a>source_component | `uint16`  |                                                                  |            | Component / mode executor sending the command.                                                                                                                                                       |
| <a id="fld_confirmation"></a>confirmation                              | `uint8`   |                                                                  |            | 0: First transmission of this command. 1-255: Confirmation transmissions (e.g. for kill command). |
| <a id="fld_from_external"></a>from_external       | `bool`    |                                                                  |            |                                                                                                                                                                                                                      |

## Commands

### VEHICLE_CMD_CUSTOM_0 (0)

Test command.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_CUSTOM_1 (1)

Test command.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_CUSTOM_2 (2)

Test command.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_NAV_WAYPOINT (16)

Navigate to MISSION.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                                                                                        |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | s                             |            | (decimal) Hold time. (ignored by fixed wing, time to stay at MISSION for rotary wing)                                                                                                                               |
| 2     | m                             |            | Acceptance radius (if the sphere with this radius is hit, the MISSION counts as reached)                                                                                                                                                               |
| 3     |                               |            | 0 to pass through the WP, if > 0 radius [m] to pass by WP. Positive value for clockwise orbit, negative value for counter-clockwise orbit. Allows trajectory control. |
| 4     |                               |            | Desired yaw angle at MISSION (rotary wing)                                                                                                                                                                                                             |
| 5     |                               |            | Latitude                                                                                                                                                                                                                                                                  |
| 6     |                               |            | Longitude                                                                                                                                                                                                                                                                 |
| 7     |                               |            | Altitude                                                                                                                                                                                                                                                                  |

### VEHICLE_CMD_NAV_LOITER_UNLIM (17)

Loiter around this MISSION an unlimited amount of time.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                          |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------- |
| 1     |                               |            | Unused                                                                                      |
| 2     |                               |            | Unused                                                                                      |
| 3     | m                             |            | Radius around MISSION. If positive loiter clockwise, else counter-clockwise |
| 4     |                               |            | Desired yaw angle.                                                          |
| 5     |                               |            | Latitude                                                                                    |
| 6     |                               |            | Longitude                                                                                   |
| 7     |                               |            | Altitude                                                                                    |

### VEHICLE_CMD_NAV_LOITER_TURNS (18)

Loiter around this MISSION for X turns.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                  |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | Turns                                                                                                                                               |
| 2     |                               |            | Unused                                                                                                                                              |
| 3     |                               |            | Radius around MISSION [m]. If positive loiter clockwise, else counter-clockwise |
| 4     |                               |            | Desired yaw angle.                                                                                                                  |
| 5     |                               |            | Latitude                                                                                                                                            |
| 6     |                               |            | Longitude                                                                                                                                           |
| 7     |                               |            | Altitude                                                                                                                                            |

### VEHICLE_CMD_NAV_LOITER_TIME (19)

Loiter around this MISSION for time.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                  |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | s                             |            | Seconds (decimal)                                                                                                                |
| 2     |                               |            | Unused                                                                                                                                              |
| 3     |                               |            | Radius around MISSION [m]. If positive loiter clockwise, else counter-clockwise |
| 4     |                               |            | Desired yaw angle.                                                                                                                  |
| 5     |                               |            | Latitude                                                                                                                                            |
| 6     |                               |            | Longitude                                                                                                                                           |
| 7     |                               |            | Altitude                                                                                                                                            |

### VEHICLE_CMD_NAV_RETURN_TO_LAUNCH (20)

Return to launch location.

| Param | 单位 (Units) | Range/Enum | 描述     |
| ----- | ----------------------------- | ---------- | ------ |
| 1     |                               |            | Unused |
| 2     |                               |            | Unused |
| 3     |                               |            | Unused |
| 4     |                               |            | Unused |
| 5     |                               |            | Unused |
| 6     |                               |            | Unused |
| 7     |                               |            | Unused |

### VEHICLE_CMD_NAV_LAND (21)

Land at location.

| Param | 单位 (Units) | Range/Enum | 描述                                 |
| ----- | ----------------------------- | ---------- | ---------------------------------- |
| 1     |                               |            | Unused                             |
| 2     |                               |            | Unused                             |
| 3     |                               |            | Unused                             |
| 4     |                               |            | Desired yaw angle. |
| 5     |                               |            | Latitude                           |
| 6     |                               |            | Longitude                          |
| 7     |                               |            | Altitude                           |

### VEHICLE_CMD_NAV_TAKEOFF (22)

Takeoff from ground / hand.

| Param | 单位 (Units) | Range/Enum                                                                    | 描述                                                                                                                                                                                                                                                                                          |
| ----- | ----------------------------- | ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |                                                                               | Unused (FW pitch from FW_TKO_PITCH_MIN)                                                                                                                                                                   |
| 2     |                               |                                                                               | Unused                                                                                                                                                                                                                                                                                      |
| 3     |                               |                                                                               | Unused                                                                                                                                                                                                                                                                                      |
| 4     | deg                           | [0 : 360] | Multicopter: yaw angle in NED if yaw source available, ignored otherwise. Fixed-wing: course over ground to continue on in Guided Course mode after the climbout (only if no latitude/longitude is set), NaN = Hold mode |
| 5     |                               |                                                                               | Latitude (WGS-84)                                                                                                                                                                                                                                                        |
| 6     |                               |                                                                               | Longitude (WGS-84)                                                                                                                                                                                                                                                       |
| 7     | m                             |                                                                               | Altitude AMSL                                                                                                                                                                                                                                                                               |

### VEHICLE_CMD_NAV_PRECLAND (23)

Attempt a precision landing.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_ORBIT (34)

Start orbiting on the circumference of a circle defined by the parameters.

| Param | 单位 (Units) | Range/Enum                                                                            | 描述            |
| ----- | ----------------------------- | ------------------------------------------------------------------------------------- | ------------- |
| 1     | m                             |                                                                                       | Radius        |
| 2     | 米/秒                           |                                                                                       | Velocity      |
| 3     |                               | [ORBIT_YAW_BEHAVIOUR](#ORBIT_YAW_BEHAVIOUR) | Yaw behaviour |
| 4     |                               |                                                                                       | Unused        |
| 5     |                               |                                                                                       | Latitude/X    |
| 6     |                               |                                                                                       | Longitude/Y   |
| 7     |                               |                                                                                       | Altitude/Z    |

### VEHICLE_CMD_DO_FIGUREEIGHT (35)

Start flying on the outline of a figure eight defined by the parameters.

| Param | 单位 (Units) | Range/Enum | 描述           |
| ----- | ----------------------------- | ---------- | ------------ |
| 1     | m                             |            | Major radius |
| 2     | m                             |            | Minor radius |
| 3     | 米/秒                           |            | Velocity     |
| 4     |                               |            | 安装方向         |
| 5     |                               |            | Latitude/X   |
| 6     |                               |            | Longitude/Y  |
| 7     |                               |            | Altitude/Z   |

### VEHICLE_CMD_NAV_ROI (80)

Sets the region of interest (ROI) for a sensor set or the vehicle itself. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras.

| Param | 单位 (Units) | Range/Enum                                       | 描述                                                                                      |
| ----- | ----------------------------- | ------------------------------------------------ | --------------------------------------------------------------------------------------- |
| 1     |                               | [VEHICLE_ROI](#VEHICLE_ROI) | Region of interest mode.                                                |
| 2     |                               |                                                  | MISSION index/ target ID.                                               |
| 3     |                               |                                                  | ROI index (allows a vehicle to manage multiple ROI's)                |
| 4     |                               |                                                  | Unused                                                                                  |
| 5     |                               |                                                  | x the location of the fixed ROI (see MAV_FRAME) |
| 6     |                               |                                                  | y                                                                                       |
| 7     |                               |                                                  | z                                                                                       |

### VEHICLE_CMD_NAV_PATHPLANNING (81)

Control autonomous path planning on the MAV.

| Param | 单位 (Units) | Range/Enum                                                                    | 描述                                                                                                                                                                                                                                                     |
| ----- | ----------------------------- | ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 1     |                               |                                                                               | 0: Disable local obstacle avoidance / local path planning (without resetting map), 1: Enable local path planning, 2: Enable and reset local path planning                           |
| 2     |                               |                                                                               | 0: Disable full path planning (without resetting map), 1: Enable, 2: Enable and reset map/occupancy grid, 3: Enable and reset planned route, but not occupancy grid |
| 3     |                               |                                                                               | Unused                                                                                                                                                                                                                                                 |
| 4     | deg                           | [0 : 360] | Yaw angle at goal, in compass degrees                                                                                                                                                                                                                  |
| 5     |                               |                                                                               | Latitude/X of goal                                                                                                                                                                                                                                     |
| 6     |                               |                                                                               | Longitude/Y of goal                                                                                                                                                                                                                                    |
| 7     |                               |                                                                               | Altitude/Z of goal                                                                                                                                                                                                                                     |

### VEHICLE_CMD_NAV_VTOL_TAKEOFF (84)

Takeoff from ground / hand and transition to fixed wing.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                  |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------------------------- |
| 1     |                               |            | Minimum pitch (if airspeed sensor present), desired pitch without sensor         |
| 2     |                               |            | Transition heading, 0: Default, 3: Use specified transition heading |
| 3     |                               |            | Unused                                                                                              |
| 4     |                               |            | Yaw angle (if magnetometer present), ignored without magnetometer                |
| 5     |                               |            | Latitude                                                                                            |
| 6     |                               |            | Longitude                                                                                           |
| 7     |                               |            | Altitude                                                                                            |

### VEHICLE_CMD_NAV_VTOL_LAND (85)

Transition to MC and land at location.

| Param | 单位 (Units) | Range/Enum | 描述                                 |
| ----- | ----------------------------- | ---------- | ---------------------------------- |
| 1     |                               |            | Unused                             |
| 2     |                               |            | Unused                             |
| 3     |                               |            | Unused                             |
| 4     |                               |            | Desired yaw angle. |
| 5     |                               |            | Latitude                           |
| 6     |                               |            | Longitude                          |
| 7     |                               |            | Altitude                           |

### VEHICLE_CMD_NAV_GUIDED_LIMITS (90)

Set limits for external control.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                                                                                    |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | s                             |            | Timeout - maximum time that external controller will be allowed to control vehicle. 0 means no timeout                                                                                                                                                |
| 2     | m                             |            | Absolute altitude min AMSL - if vehicle moves below this alt, the command will be aborted and the mission will continue. 0 means no lower altitude limit                                                                                              |
| 3     | m                             |            | Absolute altitude max - if vehicle moves above this alt, the command will be aborted and the mission will continue. 0 means no upper altitude limit                                                                                                   |
| 4     | m                             |            | Horizontal move limit (AMSL) - if vehicle moves more than this distance from it's location at the moment the command was executed, the command will be aborted and the mission will continue. 0 means no horizontal altitude limit |
| 5     |                               |            | Unused                                                                                                                                                                                                                                                                |
| 6     |                               |            | Unused                                                                                                                                                                                                                                                                |
| 7     |                               |            | Unused                                                                                                                                                                                                                                                                |

### VEHICLE_CMD_NAV_GUIDED_MASTER (91)

Set id of master controller.

| Param | 单位 (Units) | Range/Enum | 描述           |
| ----- | ----------------------------- | ---------- | ------------ |
| 1     |                               |            | System ID    |
| 2     |                               |            | Component ID |
| 3     |                               |            | Unused       |
| 4     |                               |            | Unused       |
| 5     |                               |            | Unused       |
| 6     |                               |            | Unused       |
| 7     |                               |            | Unused       |

### VEHICLE_CMD_NAV_DELAY (93)

Delay the next navigation command a number of seconds or until a specified time.

| Param | 单位 (Units) | Range/Enum | 描述                                                                  |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------- |
| 1     | s                             |            | Delay (decimal, -1 to enable time-of-day fields) |
| 2     | h                             |            | hour (24h format, UTC, -1 to ignore)             |
| 3     |                               |            | minute (24h format, UTC, -1 to ignore)           |
| 4     |                               |            | second (24h format, UTC)                         |
| 5     |                               |            | Unused                                                              |
| 6     |                               |            | Unused                                                              |
| 7     |                               |            | Unused                                                              |

### VEHICLE_CMD_NAV_LAST (95)

NOP - This command is only used to mark the upper limit of the NAV/ACTION commands in the enumeration.

| Param | 单位 (Units) | Range/Enum | 描述     |
| ----- | ----------------------------- | ---------- | ------ |
| 1     |                               |            | Unused |
| 2     |                               |            | Unused |
| 3     |                               |            | Unused |
| 4     |                               |            | Unused |
| 5     |                               |            | Unused |
| 6     |                               |            | Unused |
| 7     |                               |            | Unused |

### VEHICLE_CMD_CONDITION_DELAY (112)

Delay mission state machine.

| Param | 单位 (Units) | Range/Enum | 描述                                         |
| ----- | ----------------------------- | ---------- | ------------------------------------------ |
| 1     | s                             |            | Delay (decimal seconds) |
| 2     |                               |            | Unused                                     |
| 3     |                               |            | Unused                                     |
| 4     |                               |            | Unused                                     |
| 5     |                               |            | Unused                                     |
| 6     |                               |            | Unused                                     |
| 7     |                               |            | Unused                                     |

### VEHICLE_CMD_CONDITION_CHANGE_ALT (113)

Ascend/descend at rate. Delay mission state machine until desired altitude reached.

| Param | 单位 (Units) | Range/Enum | 描述                                             |
| ----- | ----------------------------- | ---------- | ---------------------------------------------- |
| 1     |                               |            | Descent / Ascend rate (m/s) |
| 2     |                               |            | Unused                                         |
| 3     |                               |            | Unused                                         |
| 4     |                               |            | Unused                                         |
| 5     |                               |            | Unused                                         |
| 6     |                               |            | Unused                                         |
| 7     |                               |            | Finish Altitude                                |

### VEHICLE_CMD_CONDITION_DISTANCE (114)

Delay mission state machine until within desired distance of next NAV point.

| Param | 单位 (Units) | Range/Enum | 描述                                                               |
| ----- | ----------------------------- | ---------- | ---------------------------------------------------------------- |
| 1     |                               |            | Distance [m] |
| 2     |                               |            | Unused                                                           |
| 3     |                               |            | Unused                                                           |
| 4     |                               |            | Unused                                                           |
| 5     |                               |            | Unused                                                           |
| 6     |                               |            | Unused                                                           |
| 7     |                               |            | Unused                                                           |

### VEHICLE_CMD_CONDITION_YAW (115)

Reach a certain target angle.

| Param | 单位 (Units) | Range/Enum                                                                    | 描述                                                                                                          |
| ----- | ----------------------------- | ----------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| 1     | deg                           | [0 : 360] | Target angle. 0 is north                                                                    |
| 2     | deg/s                         |                                                                               | Speed during yaw change                                                                                     |
| 3     |                               | [-1 : 1]  | Direction: negative: counter clockwise, positive: clockwise |
| 4     | 1,0                           |                                                                               | Relative offset or absolute angle                                                                           |
| 5     |                               |                                                                               | Unused                                                                                                      |
| 6     |                               |                                                                               | Unused                                                                                                      |
| 7     |                               |                                                                               | Unused                                                                                                      |

### VEHICLE_CMD_CONDITION_LAST (159)

NOP - This command is only used to mark the upper limit of the CONDITION commands in the enumeration.

| Param | 单位 (Units) | Range/Enum | 描述     |
| ----- | ----------------------------- | ---------- | ------ |
| 1     |                               |            | Unused |
| 2     |                               |            | Unused |
| 3     |                               |            | Unused |
| 4     |                               |            | Unused |
| 5     |                               |            | Unused |
| 6     |                               |            | Unused |
| 7     |                               |            | Unused |

### VEHICLE_CMD_CONDITION_GATE (4501)

Wait until passing a threshold.

| Param | 单位 (Units) | Range/Enum | 描述                                                                            |
| ----- | ----------------------------- | ---------- | ----------------------------------------------------------------------------- |
| 1     |                               |            | 2D coord mode: 0: Orthogonal to planned route |
| 2     |                               |            | Altitude mode: 0: Ignore altitude             |
| 3     |                               |            | Unused                                                                        |
| 4     |                               |            | Unused                                                                        |
| 5     |                               |            | Lat                                                                           |
| 6     |                               |            | Lon                                                                           |
| 7     |                               |            | Alt                                                                           |

### VEHICLE_CMD_DO_SET_MODE (176)

Set system mode.

| Param | 单位 (Units) | Range/Enum | 描述                                                     |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------ |
| 1     |                               |            | Mode, as defined by ENUM MAV_MODE |
| 2     |                               |            | Unused                                                 |
| 3     |                               |            | Unused                                                 |
| 4     |                               |            | Unused                                                 |
| 5     |                               |            | Unused                                                 |
| 6     |                               |            | Unused                                                 |
| 7     |                               |            | Unused                                                 |

### VEHICLE_CMD_DO_JUMP (177)

Jump to the desired command in the mission list. Repeat this action only the specified number of times.

| Param | 单位 (Units) | Range/Enum | 描述              |
| ----- | ----------------------------- | ---------- | --------------- |
| 1     |                               |            | Sequence number |
| 2     |                               |            | Repeat count    |
| 3     |                               |            | Unused          |
| 4     |                               |            | Unused          |
| 5     |                               |            | Unused          |
| 6     |                               |            | Unused          |
| 7     |                               |            | Unused          |

### VEHICLE_CMD_DO_CHANGE_SPEED (178)

Change speed and/or throttle set points.

| Param | 单位 (Units) | Range/Enum                                     | 描述                                                             |
| ----- | ----------------------------- | ---------------------------------------------- | -------------------------------------------------------------- |
| 1     |                               | [SPEED_TYPE](#SPEED_TYPE) | Speed type (0=Airspeed, 1=Ground Speed)     |
| 2     |                               |                                                | Speed (m/s, -1 indicates no change)         |
| 3     | %                             |                                                | Throttle ( Percent, -1 indicates no change) |
| 4     |                               |                                                | Unused                                                         |
| 5     |                               |                                                | Unused                                                         |
| 6     |                               |                                                | Unused                                                         |
| 7     |                               |                                                | Unused                                                         |

### VEHICLE_CMD_DO_SET_HOME (179)

Changes the home location either to the current location or a specified location.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------- |
| 1     |                               |            | Use current (1=use current location, 0=use specified location) |
| 2     |                               |            | Unused                                                                            |
| 3     |                               |            | Unused                                                                            |
| 4     |                               |            | Unused                                                                            |
| 5     |                               |            | Latitude                                                                          |
| 6     |                               |            | Longitude                                                                         |
| 7     |                               |            | Altitude                                                                          |

### VEHICLE_CMD_DO_SET_PARAMETER (180)

Set a system parameter. Caution! Use of this command requires knowledge of the numeric enumeration value of the parameter.

| Param | 单位 (Units) | Range/Enum | 描述               |
| ----- | ----------------------------- | ---------- | ---------------- |
| 1     |                               |            | Parameter number |
| 2     |                               |            | Parameter value  |
| 3     |                               |            | Unused           |
| 4     |                               |            | Unused           |
| 5     |                               |            | Unused           |
| 6     |                               |            | Unused           |
| 7     |                               |            | Unused           |

### VEHICLE_CMD_DO_SET_RELAY (181)

Set a relay to a condition.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                     |
| ----- | ----------------------------- | ---------- | -------------------------------------------------------------------------------------- |
| 1     |                               |            | Relay number                                                                           |
| 2     |                               |            | Setting (1=on, 0=off, others possible depending on system hardware) |
| 3     |                               |            | Unused                                                                                 |
| 4     |                               |            | Unused                                                                                 |
| 5     |                               |            | Unused                                                                                 |
| 6     |                               |            | Unused                                                                                 |
| 7     |                               |            | Unused                                                                                 |

### VEHICLE_CMD_DO_REPEAT_RELAY (182)

Cycle a relay on and off for a desired number of cycles with a desired period.

| Param | 单位 (Units) | Range/Enum | 描述                                              |
| ----- | ----------------------------- | ---------- | ----------------------------------------------- |
| 1     |                               |            | Relay number                                    |
| 2     |                               |            | Cycle count                                     |
| 3     | s                             |            | Cycle time (decimal seconds) |
| 4     |                               |            | Unused                                          |
| 5     |                               |            | Unused                                          |
| 6     |                               |            | Unused                                          |
| 7     |                               |            | Unused                                          |

### VEHICLE_CMD_DO_REPEAT_SERVO (184)

Cycle a between its nominal setting and a desired PWM for a desired number of cycles with a desired period.

| Param | 单位 (Units) | Range/Enum | 描述                                                 |
| ----- | ----------------------------- | ---------- | -------------------------------------------------- |
| 1     |                               |            | Servo number                                       |
| 2     | us                            |            | PWM rate (1000 to 2000 typical) |
| 3     |                               |            | Cycle count                                        |
| 4     | s                             |            | Cycle time                                         |
| 5     |                               |            | Unused                                             |
| 6     |                               |            | Unused                                             |
| 7     |                               |            | Unused                                             |

### VEHICLE_CMD_DO_FLIGHTTERMINATION (185)

Terminate flight immediately.

| Param | 单位 (Units) | Range/Enum | 描述                                                    |
| ----- | ----------------------------- | ---------- | ----------------------------------------------------- |
| 1     |                               |            | Flight termination activated if > 0.5 |
| 2     |                               |            | Unused                                                |
| 3     |                               |            | Unused                                                |
| 4     |                               |            | Unused                                                |
| 5     |                               |            | Unused                                                |
| 6     |                               |            | Unused                                                |
| 7     |                               |            | Unused                                                |

### VEHICLE_CMD_DO_CHANGE_ALTITUDE (186)

Set the vehicle to Loiter mode and change the altitude to specified value.

| Param | 单位 (Units) | Range/Enum | 描述                    |
| ----- | ----------------------------- | ---------- | --------------------- |
| 1     |                               |            | Altitude              |
| 2     |                               |            | Frame of new altitude |
| 3     |                               |            | Unused                |
| 4     |                               |            | Unused                |
| 5     |                               |            | Unused                |
| 6     |                               |            | Unused                |
| 7     |                               |            | Unused                |

### VEHICLE_CMD_DO_SET_ACTUATOR (187)

Sets actuators (e.g. servos) to a desired value.

| Param | 单位 (Units) | Range/Enum | 描述         |
| ----- | ----------------------------- | ---------- | ---------- |
| 1     |                               |            | Actuator 1 |
| 2     |                               |            | Actuator 2 |
| 3     |                               |            | Actuator 3 |
| 4     |                               |            | Actuator 4 |
| 5     |                               |            | Actuator 5 |
| 6     |                               |            | Actuator 6 |
| 7     |                               |            | Index      |

### VEHICLE_CMD_DO_LAND_START (189)

Mission command to perform a landing. This is used as a marker in a mission to tell the autopilot where a sequence of mission items that represents a landing starts. It may also be sent via a COMMAND_LONG to trigger a landing, in which case the nearest (geographically) landing sequence in the mission will be used. The Latitude/Longitude is optional, and may be set to 0/0 if not needed. If specified then it will be used to help find the closest landing sequence.

| Param | 单位 (Units) | Range/Enum | 描述        |
| ----- | ----------------------------- | ---------- | --------- |
| 1     |                               |            | Unused    |
| 2     |                               |            | Unused    |
| 3     |                               |            | Unused    |
| 4     |                               |            | Unused    |
| 5     |                               |            | Latitude  |
| 6     |                               |            | Longitude |
| 7     |                               |            | Unused    |

### VEHICLE_CMD_DO_GO_AROUND (191)

Mission command to safely abort an autonomous landing.

| Param | 单位 (Units) | Range/Enum | 描述       |
| ----- | ----------------------------- | ---------- | -------- |
| 1     | m                             |            | Altitude |
| 2     |                               |            | Unused   |
| 3     |                               |            | Unused   |
| 4     |                               |            | Unused   |
| 5     |                               |            | Unused   |
| 6     |                               |            | Unused   |
| 7     |                               |            | Unused   |

### VEHICLE_CMD_DO_REPOSITION (192)

Reposition to specific WGS84 GPS position.

| Param | 单位 (Units) | Range/Enum | 描述                       |
| ----- | ----------------------------- | ---------- | ------------------------ |
| 1     | 米/秒                           |            | Ground speed             |
| 2     |                               |            | Bitmask                  |
| 3     | m                             |            | Loiter radius for planes |
| 4     | deg                           |            | Yaw                      |
| 5     |                               |            | Latitude                 |
| 6     |                               |            | Longitude                |
| 7     |                               |            | Altitude                 |

### VEHICLE_CMD_DO_PAUSE_CONTINUE (193)

None

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_SET_ROI_LOCATION (195)

Sets the region of interest (ROI) to a location. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras.

| Param | 单位 (Units) | Range/Enum | 描述        |
| ----- | ----------------------------- | ---------- | --------- |
| 1     |                               |            | Unused    |
| 2     |                               |            | Unused    |
| 3     |                               |            | Unused    |
| 4     |                               |            | Unused    |
| 5     |                               |            | Latitude  |
| 6     |                               |            | Longitude |
| 7     |                               |            | Altitude  |

### VEHICLE_CMD_DO_SET_ROI_WPNEXT_OFFSET (196)

Sets the region of interest (ROI) to be toward next waypoint, with optional pitch/roll/yaw offset. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras.

| Param | 单位 (Units) | Range/Enum | 描述                              |
| ----- | ----------------------------- | ---------- | ------------------------------- |
| 1     |                               |            | Unused                          |
| 2     |                               |            | Unused                          |
| 3     |                               |            | Unused                          |
| 4     |                               |            | Unused                          |
| 5     |                               |            | Pitch offset from next waypoint |
| 6     |                               |            | Roll offset from next waypoint  |
| 7     |                               |            | Yaw offset from next waypoint   |

### VEHICLE_CMD_DO_SET_ROI_NONE (197)

Cancels any previous ROI command returning the vehicle/sensors to default flight characteristics. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras.

| Param | 单位 (Units) | Range/Enum | 描述     |
| ----- | ----------------------------- | ---------- | ------ |
| 1     |                               |            | Unused |
| 2     |                               |            | Unused |
| 3     |                               |            | Unused |
| 4     |                               |            | Unused |
| 5     |                               |            | Unused |
| 6     |                               |            | Unused |
| 7     |                               |            | Unused |

### VEHICLE_CMD_DO_CONTROL_VIDEO (200)

Control onboard camera system.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                         |
| ----- | ----------------------------- | ---------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | Camera ID (-1 for all)                                                                                                                  |
| 2     |                               |            | Transmission: 0: disabled, 1: enabled compressed, 2: enabled raw                           |
| 3     |                               |            | Transmission mode: 0: video stream, >0: single images every n seconds (decimal seconds) |
| 4     |                               |            | Recording: 0: disabled, 1: enabled compressed, 2: enabled raw                              |
| 5     |                               |            | Unused                                                                                                                                                     |
| 6     |                               |            | Unused                                                                                                                                                     |
| 7     |                               |            | Unused                                                                                                                                                     |

### VEHICLE_CMD_DO_SET_ROI (201)

Sets the region of interest (ROI) for a sensor set or the vehicle itself. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras.

| Param | 单位 (Units) | Range/Enum                                       | 描述                                                                                      |
| ----- | ----------------------------- | ------------------------------------------------ | --------------------------------------------------------------------------------------- |
| 1     |                               | [VEHICLE_ROI](#VEHICLE_ROI) | Region of interest mode.                                                |
| 2     |                               |                                                  | MISSION index/ target ID.                                               |
| 3     |                               |                                                  | ROI index (allows a vehicle to manage multiple ROI's)                |
| 4     |                               |                                                  | Unused                                                                                  |
| 5     |                               |                                                  | x the location of the fixed ROI (see MAV_FRAME) |
| 6     |                               |                                                  | y                                                                                       |
| 7     |                               |                                                  | z                                                                                       |

### VEHICLE_CMD_DO_DIGICAM_CONTROL (203)

None

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_MOUNT_CONFIGURE (204)

Mission command to configure a camera or antenna mount.

| Param | 单位 (Units) | Range/Enum                                                                  | 描述                                                    |
| ----- | ----------------------------- | --------------------------------------------------------------------------- | ----------------------------------------------------- |
| 1     |                               | [MAV_MOUNT_MODE](#MAV_MOUNT_MODE) | Mount operation mode                                  |
| 2     |                               |                                                                             | Stabilize roll? (1 = yes, 0 = no)  |
| 3     |                               |                                                                             | Stabilize pitch? (1 = yes, 0 = no) |
| 4     |                               |                                                                             | stabilize yaw? (1 = yes, 0 = no)   |
| 5     |                               |                                                                             | Unused                                                |
| 6     |                               |                                                                             | Unused                                                |
| 7     |                               |                                                                             | Unused                                                |

### VEHICLE_CMD_DO_MOUNT_CONTROL (205)

Mission command to control a camera or antenna mount.

| Param | 单位 (Units) | Range/Enum                                                                  | 描述                                                                                          |
| ----- | ----------------------------- | --------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| 1     | deg                           |                                                                             | Pitch or lat, depending on mount mode.                                      |
| 2     | deg                           |                                                                             | Roll or lon depending on mount mode                                                         |
| 3     | deg                           |                                                                             | /[m] Yaw or alt depending on mount mode |
| 4     |                               |                                                                             | Unused                                                                                      |
| 5     |                               |                                                                             | Unused                                                                                      |
| 6     |                               |                                                                             | Unused                                                                                      |
| 7     |                               | [MAV_MOUNT_MODE](#MAV_MOUNT_MODE) |                                                                                             |

### VEHICLE_CMD_DO_SET_CAM_TRIGG_DIST (206)

Mission command to set TRIG_DIST for this flight.

| Param | 单位 (Units) | Range/Enum | 描述                       |
| ----- | ----------------------------- | ---------- | ------------------------ |
| 1     | m                             |            | Camera trigger distance  |
| 2     | ms                            |            | Shutter integration time |
| 3     |                               |            | Unused                   |
| 4     |                               |            | Unused                   |
| 5     |                               |            | Unused                   |
| 6     |                               |            | Unused                   |
| 7     |                               |            | Unused                   |

### VEHICLE_CMD_DO_FENCE_ENABLE (207)

Mission command to enable the geofence.

| Param | 单位 (Units) | Range/Enum | 描述                                               |
| ----- | ----------------------------- | ---------- | ------------------------------------------------ |
| 1     |                               |            | enable? (0=disable, 1=enable) |
| 2     |                               |            | Unused                                           |
| 3     |                               |            | Unused                                           |
| 4     |                               |            | Unused                                           |
| 5     |                               |            | Unused                                           |
| 6     |                               |            | Unused                                           |
| 7     |                               |            | Unused                                           |

### VEHICLE_CMD_DO_PARACHUTE (208)

Mission command to trigger a parachute.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                                                                                                                                                                          |
| ----- | ----------------------------- | ---------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | action [@enum PARACHUTE_ACTION] (0=disable, 1=enable, 2=release, for some systems see [@enum PARACHUTE_ACTION], not in general message set.) |
| 2     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |
| 3     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |
| 4     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |
| 5     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |
| 6     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |
| 7     |                               |            | Unused                                                                                                                                                                                                                                                                                                                                                      |

### VEHICLE_CMD_DO_MOTOR_TEST (209)

Motor test command.

| Param | 单位 (Units) | Range/Enum | 描述                                                              |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------- |
| 1     |                               |            | Instance (@range 1, )           |
| 2     |                               |            | throttle type                                                   |
| 3     |                               |            | throttle                                                        |
| 4     |                               |            | timeout [s] |
| 5     |                               |            | Motor count                                                     |
| 6     |                               |            | Test order                                                      |
| 7     |                               |            | Unused                                                          |

### VEHICLE_CMD_DO_INVERTED_FLIGHT (210)

Change to/from inverted flight.

| Param | 单位 (Units) | Range/Enum | 描述                                                 |
| ----- | ----------------------------- | ---------- | -------------------------------------------------- |
| 1     |                               |            | inverted (0=normal, 1=inverted) |
| 2     |                               |            | Unused                                             |
| 3     |                               |            | Unused                                             |
| 4     |                               |            | Unused                                             |
| 5     |                               |            | Unused                                             |
| 6     |                               |            | Unused                                             |
| 7     |                               |            | Unused                                             |

### VEHICLE_CMD_DO_GRIPPER (211)

Command to operate a gripper.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_AUTOTUNE_ENABLE (212)

Enable autotune module.

| Param | 单位 (Units) | Range/Enum | 描述          |
| ----- | ----------------------------- | ---------- | ----------- |
| 1     |                               |            | 1 to enable |
| 2     |                               |            | Unused      |
| 3     |                               |            | Unused      |
| 4     |                               |            | Unused      |
| 5     |                               |            | Unused      |
| 6     |                               |            | Unused      |
| 7     |                               |            | Unused      |

### VEHICLE_CMD_DO_SET_CAM_TRIGG_INTERVAL (214)

Mission command to set TRIG_INTERVAL for this flight.

| Param | 单位 (Units) | Range/Enum | 描述                                               |
| ----- | ----------------------------- | ---------- | ------------------------------------------------ |
| 1     | m                             |            | Camera trigger distance                          |
| 2     |                               |            | Shutter integration time (ms) |
| 3     |                               |            | Unused                                           |
| 4     |                               |            | Unused                                           |
| 5     |                               |            | Unused                                           |
| 6     |                               |            | Unused                                           |
| 7     |                               |            | Unused                                           |

### VEHICLE_CMD_DO_MOUNT_CONTROL_QUAT (220)

Mission command to control a camera or antenna mount, using a quaternion as reference.

| Param | 单位 (Units) | Range/Enum | 描述                                                                  |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------- |
| 1     |                               |            | q1 - quaternion param #1, w (1 in null-rotation) |
| 2     |                               |            | q2 - quaternion param #2, x (0 in null-rotation) |
| 3     |                               |            | q3 - quaternion param #3, y (0 in null-rotation) |
| 4     |                               |            | q4 - quaternion param #4, z (0 in null-rotation) |
| 5     |                               |            | Unused                                                              |
| 6     |                               |            | Unused                                                              |
| 7     |                               |            | Unused                                                              |

### VEHICLE_CMD_DO_GUIDED_MASTER (221)

Set id of master controller.

| Param | 单位 (Units) | Range/Enum | 描述           |
| ----- | ----------------------------- | ---------- | ------------ |
| 1     |                               |            | System ID    |
| 2     |                               |            | Component ID |
| 3     |                               |            | Unused       |
| 4     |                               |            | Unused       |
| 5     |                               |            | Unused       |
| 6     |                               |            | Unused       |
| 7     |                               |            | Unused       |

### VEHICLE_CMD_DO_GUIDED_LIMITS (222)

Set limits for external control.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                                                                                    |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | s                             |            | Timeout - maximum time that external controller will be allowed to control vehicle. 0 means no timeout                                                                                                                                                |
| 2     | m                             |            | Absolute altitude min(AMSL) - if vehicle moves below this alt, the command will be aborted and the mission will continue. 0 means no lower altitude limit                                                                          |
| 3     | m                             |            | Absolute altitude max - if vehicle moves above this alt, the command will be aborted and the mission will continue. 0 means no upper altitude limit                                                                                                   |
| 4     | m                             |            | Horizontal move limit (AMSL) - if vehicle moves more than this distance from it's location at the moment the command was executed, the command will be aborted and the mission will continue. 0 means no horizontal altitude limit |
| 5     |                               |            | Unused                                                                                                                                                                                                                                                                |
| 6     |                               |            | Unused                                                                                                                                                                                                                                                                |
| 7     |                               |            | Unused                                                                                                                                                                                                                                                                |

### VEHICLE_CMD_DO_SET_MISSION_CURRENT (224)

Set the mission item with sequence number seq as current item and emit MISSION_CURRENT (whether or not the mission mode is active). ACKs FAILED if seq is out of range or there is no current mission item.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                               |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| 1     |                               |            | Mission sequence value to set, -1 for the current mission item (use to reset jump counters without changing the current item) |
| 2     |                               |            | Reset repeat/jump counters and clear mission complete flag (1=true,0=false; default:0)                        |
| 3     |                               |            | Unused                                                                                                                                           |
| 4     |                               |            | Unused                                                                                                                                           |
| 5     |                               |            | Unused                                                                                                                                           |
| 6     |                               |            | Unused                                                                                                                                           |
| 7     |                               |            | Unused                                                                                                                                           |

### VEHICLE_CMD_DO_LAST (240)

NOP - This command is only used to mark the upper limit of the DO commands in the enumeration.

| Param | 单位 (Units) | Range/Enum | 描述     |
| ----- | ----------------------------- | ---------- | ------ |
| 1     |                               |            | Unused |
| 2     |                               |            | Unused |
| 3     |                               |            | Unused |
| 4     |                               |            | Unused |
| 5     |                               |            | Unused |
| 6     |                               |            | Unused |
| 7     |                               |            | Unused |

### VEHICLE_CMD_PREFLIGHT_CALIBRATION (241)

Trigger calibration. This command will be only accepted if in pre-flight mode. See MAVLink spec MAV_CMD_PREFLIGHT_CALIBRATION.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_PREFLIGHT_SET_SENSOR_OFFSETS (242)

Set sensor offsets. This command will be only accepted if in pre-flight mode.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                           |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 1     |                               |            | Sensor to adjust the offsets for: 0: gyros, 1: accelerometer, 2: magnetometer, 3: barometer, 4: optical flow |
| 2     |                               |            | X axis offset (or generic dimension 1), in the sensor's raw units                                                                                                                         |
| 3     |                               |            | Y axis offset (or generic dimension 2), in the sensor's raw units                                                                                                                         |
| 4     |                               |            | Z axis offset (or generic dimension 3), in the sensor's raw units                                                                                                                         |
| 5     |                               |            | Generic dimension 4, in the sensor's raw units                                                                                                                                                               |
| 6     |                               |            | Generic dimension 5, in the sensor's raw units                                                                                                                                                               |
| 7     |                               |            | Generic dimension 6, in the sensor's raw units                                                                                                                                                               |

### VEHICLE_CMD_PREFLIGHT_UAVCAN (243)

UAVCAN configuration. If param 1 == 1 actuator mapping and direction assignment should be started.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_PREFLIGHT_STORAGE (245)

Request storage of different parameter values and logs. This command will be only accepted if in pre-flight mode.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                             |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------ |
| 1     |                               |            | Parameter storage: 0: READ FROM FLASH/EEPROM, 1: WRITE CURRENT TO FLASH/EEPROM |
| 2     |                               |            | Mission storage: 0: READ FROM FLASH/EEPROM, 1: WRITE CURRENT TO FLASH/EEPROM   |
| 3     |                               |            | Unused                                                                                                                         |
| 4     |                               |            | Unused                                                                                                                         |
| 5     |                               |            | Unused                                                                                                                         |
| 6     |                               |            | Unused                                                                                                                         |
| 7     |                               |            | Unused                                                                                                                         |

### VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN (246)

Request the reboot or shutdown of system components.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                            |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | 0: Do nothing for autopilot, 1: Reboot autopilot, 2: Shutdown autopilot.                      |
| 2     |                               |            | 0: Do nothing for onboard computer, 1: Reboot onboard computer, 2: Shutdown onboard computer. |
| 3     |                               |            | Unused                                                                                                                                                        |
| 4     |                               |            | Unused                                                                                                                                                        |
| 5     |                               |            | Unused                                                                                                                                                        |
| 6     |                               |            | Unused                                                                                                                                                        |
| 7     |                               |            | Unused                                                                                                                                                        |

### VEHICLE_CMD_OBLIQUE_SURVEY (260)

Mission command to set a Camera Auto Mount Pivoting Oblique Survey for this flight.

| Param | 单位 (Units) | Range/Enum | 描述                              |
| ----- | ----------------------------- | ---------- | ------------------------------- |
| 1     | m                             |            | Camera trigger distance         |
| 2     | ms                            |            | Shutter integration time        |
| 3     |                               |            | Camera minimum trigger interval |
| 4     |                               |            | Number of positions             |
| 5     |                               |            | Roll                            |
| 6     |                               |            | Pitch                           |
| 7     |                               |            | Unused                          |

### VEHICLE_CMD_DO_SET_STANDARD_MODE (262)

Enable the specified standard MAVLink mode.

| Param | 单位 (Units) | Range/Enum | 描述                                                          |
| ----- | ----------------------------- | ---------- | ----------------------------------------------------------- |
| 1     |                               |            | MAV_STANDARD_MODE |
| 2     |                               |            | ?                                                           |
| 3     |                               |            | ?                                                           |
| 4     |                               |            | ?                                                           |
| 5     |                               |            | ?                                                           |
| 6     |                               |            | ?                                                           |
| 7     |                               |            | ?                                                           |

### VEHICLE_CMD_GIMBAL_DEVICE_INFORMATION (283)

Command to ask information about a low level gimbal.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_MISSION_START (300)

Start running a mission.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                         |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------ |
| 1     |                               |            | first_item: the first mission item to run                                                             |
| 2     |                               |            | last_item: the last mission item to run (after this item is run, the mission ends) |
| 3     |                               |            | ?                                                                                                                                          |
| 4     |                               |            | ?                                                                                                                                          |
| 5     |                               |            | ?                                                                                                                                          |
| 6     |                               |            | ?                                                                                                                                          |
| 7     |                               |            | ?                                                                                                                                          |

### VEHICLE_CMD_ACTUATOR_GROUP_TEST (309)

Test groups of related actuators (e.g. all actuators contributing to roll torque).

| Param | 单位 (Units) | Range/Enum                                                                            | 描述     |
| ----- | ----------------------------- | ------------------------------------------------------------------------------------- | ------ |
| 1     |                               | [ACTUATOR_TEST_GROUP](#ACTUATOR_TEST_GROUP) | Group  |
| 2     |                               | [-1 : 1]          | 值      |
| 3     |                               |                                                                                       | Unused |
| 4     |                               |                                                                                       | Unused |
| 5     |                               |                                                                                       | Unused |
| 6     |                               |                                                                                       | Unused |
| 7     |                               |                                                                                       | Unused |

### VEHICLE_CMD_ACTUATOR_TEST (310)

Actuator testing command.

| Param | 单位 (Units) | Range/Enum                                                                   | 描述              |
| ----- | ----------------------------- | ---------------------------------------------------------------------------- | --------------- |
| 1     |                               | [-1 : 1] | value           |
| 2     | s                             |                                                                              | timeout         |
| 3     |                               |                                                                              | Unused          |
| 4     |                               |                                                                              | Unused          |
| 5     |                               |                                                                              | output function |
| 6     |                               |                                                                              | ?               |
| 7     |                               |                                                                              | ?               |

### VEHICLE_CMD_CONFIGURE_ACTUATOR (311)

Actuator configuration command.

| Param | 单位 (Units) | Range/Enum | 描述              |
| ----- | ----------------------------- | ---------- | --------------- |
| 1     |                               |            | configuration   |
| 2     |                               |            | Unused          |
| 3     |                               |            | Unused          |
| 4     |                               |            | Unused          |
| 5     |                               |            | output function |
| 6     |                               |            | ?               |
| 7     |                               |            | ?               |

### VEHICLE_CMD_ESC_REQUEST_EEPROM (312)

Request EEPROM data from an ESC.

| Param | 单位 (Units) | Range/Enum | 描述            |
| ----- | ----------------------------- | ---------- | ------------- |
| 1     |                               |            | ESC Index     |
| 2     |                               |            | Firmware Type |
| 3     |                               |            | Unused        |
| 4     |                               |            | Unused        |
| 5     |                               |            | Unused        |
| 6     |                               |            | ?             |
| 7     |                               |            | ?             |

### VEHICLE_CMD_COMPONENT_ARM_DISARM (400)

Arms / Disarms a component.

| Param | 单位 (Units) | Range/Enum | 描述                                     |
| ----- | ----------------------------- | ---------- | -------------------------------------- |
| 1     |                               |            | 1 to arm, 0 to disarm. |
| 2     |                               |            | ?                                      |
| 3     |                               |            | ?                                      |
| 4     |                               |            | ?                                      |
| 5     |                               |            | ?                                      |
| 6     |                               |            | ?                                      |
| 7     |                               |            | ?                                      |

### VEHICLE_CMD_RUN_PREARM_CHECKS (401)

Instructs a target system to run pre-arm checks.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_INJECT_FAILURE (420)

Inject artificial failure for testing purposes.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_START_RX_PAIR (500)

Starts receiver pairing.

| Param | 单位 (Units) | Range/Enum | 描述                                                               |
| ----- | ----------------------------- | ---------- | ---------------------------------------------------------------- |
| 1     |                               |            | 0:Spektrum                                       |
| 2     |                               |            | 0:Spektrum DSM2, 1:Spektrum DSMX |
| 3     |                               |            | ?                                                                |
| 4     |                               |            | ?                                                                |
| 5     |                               |            | ?                                                                |
| 6     |                               |            | ?                                                                |
| 7     |                               |            | ?                                                                |

### VEHICLE_CMD_REQUEST_MESSAGE (512)

Request to send a single instance of the specified message.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_REQUEST_CAMERA_INFORMATION (521)

Request camera information (CAMERA_INFORMATION).

| Param | 单位 (Units) | Range/Enum | 描述                                                                          |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------------- |
| 1     |                               |            | 0: No action 1: Request camera capabilities |
| 2     |                               |            | Reserved (all remaining params)                          |
| 3     |                               |            | Reserved (default:0)                     |
| 4     |                               |            | Reserved (default:0)                     |
| 5     |                               |            | Reserved (default:0)                     |
| 6     |                               |            | Reserved (default:0)                     |
| 7     |                               |            | Reserved (default:0)                     |

### VEHICLE_CMD_SET_CAMERA_MODE (530)

Set camera capture mode (photo, video, etc.).

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_SET_CAMERA_ZOOM (531)

Set camera zoom.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_SET_CAMERA_FOCUS (532)

None

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_EXTERNAL_ATTITUDE_ESTIMATE (620)

Set an external estimate of vehicle attitude in degrees.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW (1000)

Setpoint to be sent to a gimbal manager to set a gimbal pitch and yaw.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE (1001)

Gimbal configuration to set which sysid/compid is in primary and secondary control.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_IMAGE_START_CAPTURE (2000)

Start image capture sequence.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_TRIGGER_CONTROL (2003)

Enable or disable on-board camera triggering system.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_VIDEO_START_CAPTURE (2500)

Start a video capture.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_VIDEO_STOP_CAPTURE (2501)

Stop the current video capture.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_LOGGING_START (2510)

Start streaming ULog data.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_LOGGING_STOP (2511)

Stop streaming ULog data.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_CONTROL_HIGH_LATENCY (2600)

Control starting/stopping transmitting data over the high latency link.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_VTOL_TRANSITION (3000)

Command VTOL transition.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_SET_SAFETY_SWITCH_STATE (5300)

Command safety on/off.

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                                                                                                                       |
| ----- | ----------------------------- | ---------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | SAFETY_SAFE (0) to activate safety, SAFETY_DANGEROUS (1) to deactivate safety and allow non-throttling actuator movement |
| 2     |                               |            | Unused                                                                                                                                                                                                   |
| 3     |                               |            | Unused                                                                                                                                                                                                   |
| 4     |                               |            | Unused                                                                                                                                                                                                   |
| 5     |                               |            | Unused                                                                                                                                                                                                   |
| 6     |                               |            | Unused                                                                                                                                                                                                   |
| 7     |                               |            | Unused                                                                                                                                                                                                   |

### VEHICLE_CMD_ARM_AUTHORIZATION_REQUEST (3001)

Request arm authorization.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_PAYLOAD_PREPARE_DEPLOY (30001)

Prepare a payload deployment in the flight plan.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_PAYLOAD_CONTROL_DEPLOY (30002)

Control a pre-programmed payload deployment.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_FIXED_MAG_CAL_YAW (42006)

Magnetometer calibration based on provided known yaw. This allows for fast calibration using WMM field tables in the vehicle, given only the known yaw of the vehicle. If Latitude and longitude are both zero then use the current vehicle location.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_DO_WINCH (42600)

Command to operate winch.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_EXTERNAL_POSITION_ESTIMATE (43003)

External reset of estimator global position when dead reckoning.

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_EXTERNAL_WIND_ESTIMATE (43004)

None

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE (43006)

Enable/disable estimator sensor fusion.

| Param | 单位 (Units) | Range/Enum | 描述                                                                    |
| ----- | ----------------------------- | ---------- | --------------------------------------------------------------------- |
| 1     |                               |            | Source (FUSIO&#x4E;_&#x53;OURCE_\*)                |
| 2     |                               |            | Sensor instance (0-based)                          |
| 3     |                               |            | Enable (1) or Disable (0)       |
| 4     |                               |            | Estimator Instance (NaN: not used) |
| 5     |                               |            | 空                                                                     |
| 6     |                               |            | 空                                                                     |
| 7     |                               |            | 空                                                                     |

### VEHICLE_CMD_PX4_INTERNAL_START (65537)

Start of PX4 internal only vehicle commands (> UINT16_MAX).

| Param | 单位 (Units) | Range/Enum | 描述 |
| ----- | ----------------------------- | ---------- | -- |
| 1     |                               |            | ?  |
| 2     |                               |            | ?  |
| 3     |                               |            | ?  |
| 4     |                               |            | ?  |
| 5     |                               |            | ?  |
| 6     |                               |            | ?  |
| 7     |                               |            | ?  |

### VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN (100000)

Sets the GPS coordinates of the vehicle local origin (0,0,0) position.

| Param | 单位 (Units) | Range/Enum | 描述                                                                  |
| ----- | ----------------------------- | ---------- | ------------------------------------------------------------------- |
| 1     |                               |            | Unused                                                              |
| 2     |                               |            | Unused                                                              |
| 3     |                               |            | Unused                                                              |
| 4     |                               |            | Unused                                                              |
| 5     |                               |            | Latitude (WGS-84)                                |
| 6     |                               |            | Longitude (WGS-84)                               |
| 7     | m                             |            | Altitude (AMSL from GNSS, positive above ground) |

### VEHICLE_CMD_SET_NAV_STATE (100001)

Change mode by specifying nav_state directly.

| Param | 单位 (Units) | Range/Enum | 描述                             |
| ----- | ----------------------------- | ---------- | ------------------------------ |
| 1     |                               |            | nav_state |
| 2     |                               |            | Unused                         |
| 3     |                               |            | Unused                         |
| 4     |                               |            | Unused                         |
| 5     |                               |            | Unused                         |
| 6     |                               |            | Unused                         |
| 7     |                               |            | Unused                         |

### VEHICLE_CMD_DO_SET_GLOBAL_ORIGIN (611)

Sets GNSS coordinates of the vehicle local origin (0,0,0) position. Send as COMMAND_INT with MAV_FRAME_GLOBAL_INT.

| Param | 单位 (Units) | Range/Enum | 描述                                    |
| ----- | ----------------------------- | ---------- | ------------------------------------- |
| 1     |                               |            | Unused                                |
| 2     |                               |            | Unused                                |
| 3     |                               |            | Unused                                |
| 4     |                               |            | Unused                                |
| 5     |                               |            | Latitude (WGS-84)  |
| 6     |                               |            | Longitude (WGS-84) |
| 7     | m                             |            | Altitude (AMSL)    |

### VEHICLE_CMD_GUIDED_CHANGE_HEADING (43002)

Change heading/course. param1: heading type (0=course-over-ground, 1=heading). param2: target [deg]. param3: max rate [deg/s].

| Param | 单位 (Units) | Range/Enum | 描述                                                                                                          |
| ----- | ----------------------------- | ---------- | ----------------------------------------------------------------------------------------------------------- |
| 1     |                               |            | Heading type (HEADING_TYPE enum)                                    |
| 2     | deg                           |            | Target bearing [0..360] |
| 3     | deg/s                         |            | Max rate of change                                                                                          |
| 4     |                               |            | Unused                                                                                                      |
| 5     |                               |            | Unused                                                                                                      |
| 6     |                               |            | Unused                                                                                                      |
| 7     |                               |            | Unused                                                                                                      |

## Enums

### ORBIT_YAW_BEHAVIOUR {#ORBIT_YAW_BEHAVIOUR}

| 参数名                                                                                                                                                                                                                                                                | 类型      | 值 | 描述 |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------- | - | -- |
| <a id="#ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER"></a> ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER   | `uint8` | 0 |    |
| <a id="#ORBIT_YAW_BEHAVIOUR_HOLD_INITIAL_HEADING"></a> ORBIT_YAW_BEHAVIOUR_HOLD_INITIAL_HEADING                                                           | `uint8` | 1 |    |
| <a id="#ORBIT_YAW_BEHAVIOUR_UNCONTROLLED"></a> ORBIT_YAW_BEHAVIOUR_UNCONTROLLED                                                                                                                     | `uint8` | 2 |    |
| <a id="#ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE"></a> ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE | `uint8` | 3 |    |
| <a id="#ORBIT_YAW_BEHAVIOUR_RC_CONTROLLED"></a> ORBIT_YAW_BEHAVIOUR_RC_CONTROLLED                                                                                              | `uint8` | 4 |    |
| <a id="#ORBIT_YAW_BEHAVIOUR_UNCHANGED"></a> ORBIT_YAW_BEHAVIOUR_UNCHANGED                                                                                                                           | `uint8` | 5 |    |

### VEHICLE_ROI {#VEHICLE_ROI}

| 参数名                                                                                                                    | 类型      | 值 | 描述                                           |
| ---------------------------------------------------------------------------------------------------------------------- | ------- | - | -------------------------------------------- |
| <a id="#VEHICLE_ROI_NONE"></a> VEHICLE_ROI_NONE                              | `uint8` | 0 | No region of interest.       |
| <a id="#VEHICLE_ROI_WPNEXT"></a> VEHICLE_ROI_WPNEXT                          | `uint8` | 1 | Point toward next MISSION.   |
| <a id="#VEHICLE_ROI_WPINDEX"></a> VEHICLE_ROI_WPINDEX                        | `uint8` | 2 | Point toward given MISSION.  |
| <a id="#VEHICLE_ROI_LOCATION"></a> VEHICLE_ROI_LOCATION                      | `uint8` | 3 | Point toward fixed location. |
| <a id="#VEHICLE_ROI_TARGET"></a> VEHICLE_ROI_TARGET                          | `uint8` | 4 | Point toward target.         |
| <a id="#VEHICLE_ROI_ENUM_END"></a> VEHICLE_ROI_ENUM_END | `uint8` | 5 |                                              |

### SPEED_TYPE {#SPEED_TYPE}

| 参数名                                                                                                                            | 类型      | 值 | 描述 |
| ------------------------------------------------------------------------------------------------------------------------------ | ------- | - | -- |
| <a id="#SPEED_TYPE_AIRSPEED"></a> SPEED_TYPE_AIRSPEED                                | `uint8` | 0 |    |
| <a id="#SPEED_TYPE_GROUNDSPEED"></a> SPEED_TYPE_GROUNDSPEED                          | `uint8` | 1 |    |
| <a id="#SPEED_TYPE_CLIMB_SPEED"></a> SPEED_TYPE_CLIMB_SPEED     | `uint8` | 2 |    |
| <a id="#SPEED_TYPE_DESCEND_SPEED"></a> SPEED_TYPE_DESCEND_SPEED | `uint8` | 3 |    |

### MAV_MOUNT_MODE {#MAV_MOUNT_MODE}

| 参数名 | 类型 | 值 | 描述 |
| --- | -- | - | -- |

### ACTUATOR_TEST_GROUP {#ACTUATOR_TEST_GROUP}

| 参数名                                                                                                                                                                       | 类型      | 值 | 描述 |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------- | - | -- |
| <a id="#ACTUATOR_TEST_GROUP_ROLL_TORQUE"></a> ACTUATOR_TEST_GROUP_ROLL_TORQUE         | `uint8` | 0 |    |
| <a id="#ACTUATOR_TEST_GROUP_PITCH_TORQUE"></a> ACTUATOR_TEST_GROUP_PITCH_TORQUE       | `uint8` | 1 |    |
| <a id="#ACTUATOR_TEST_GROUP_YAW_TORQUE"></a> ACTUATOR_TEST_GROUP_YAW_TORQUE           | `uint8` | 2 |    |
| <a id="#ACTUATOR_TEST_GROUP_COLLECTIVE_TILT"></a> ACTUATOR_TEST_GROUP_COLLECTIVE_TILT | `uint8` | 3 |    |
| <a id="#ACTUATOR_TEST_GROUP_X_THRUST"></a> ACTUATOR_TEST_GROUP_X_THRUST               | `uint8` | 4 |    |
| <a id="#ACTUATOR_TEST_GROUP_Y_THRUST"></a> ACTUATOR_TEST_GROUP_Y_THRUST               | `uint8` | 5 |    |
| <a id="#ACTUATOR_TEST_GROUP_Z_THRUST"></a> ACTUATOR_TEST_GROUP_Z_THRUST               | `uint8` | 6 |    |

## Constants

| 参数名                                                                                                                                                                                                                                         | 类型       | 值    | 描述                                                                                                                                                                 |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------- | ---- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="#MESSAGE_VERSION"></a> MESSAGE_VERSION                                                                                                                                                                          | `uint32` | 1    |                                                                                                                                                                    |
| <a id="#PREFLIGHT_CALIBRATION_TEMPERATURE_CALIBRATION"></a> PREFLIGHT_CALIBRATION_TEMPERATURE_CALIBRATION                                                                    | `uint16` | 3    | Param value for VEHICLE_CMD_PREFLIGHT_CALIBRATION to start temperature calibration. |
| <a id="#FUSION_SOURCE_GPS"></a> FUSION_SOURCE_GPS                                                                                                                                                 | `uint8`  | 0    | GNSS (EKF2_GPS{i}\_CTRL, use instance param)                                                         |
| <a id="#FUSION_SOURCE_OF"></a> FUSION_SOURCE_OF                                                                                                                                                   | `uint8`  | 1    | Optical Flow (toggles all sensors, per-slot config via EKF2_OF{i}\_CTRL)                             |
| <a id="#FUSION_SOURCE_EV"></a> FUSION_SOURCE_EV                                                                                                                                                   | `uint8`  | 2    | External Vision (EKF2_EV_CTRL)                                                                        |
| <a id="#FUSION_SOURCE_AGP"></a> FUSION_SOURCE_AGP                                                                                                                                                 | `uint8`  | 3    | Auxiliary Global Position (EKF2_AGP{i}\_CTRL, use instance param)                                    |
| <a id="#FUSION_SOURCE_BARO"></a> FUSION_SOURCE_BARO                                                                                                                                               | `uint8`  | 4    | Barometer (EKF2_BARO_CTRL)                                                                            |
| <a id="#FUSION_SOURCE_RNG"></a> FUSION_SOURCE_RNG                                                                                                                                                 | `uint8`  | 5    | Range Finder (EKF2_RNG_CTRL)                                                                          |
| <a id="#FUSION_SOURCE_MAG"></a> FUSION_SOURCE_MAG                                                                                                                                                 | `uint8`  | 6    | Magnetometer (EKF2_MAG_TYPE)                                                                          |
| <a id="#FUSION_SOURCE_ASPD"></a> FUSION_SOURCE_ASPD                                                                                                                                               | `uint8`  | 7    | Airspeed (EKF2_ARSP_THR)                                                                              |
| <a id="#FUSION_SOURCE_RNGBCN"></a> FUSION_SOURCE_RNGBCN                                                                                                                                           | `uint8`  | 8    | Ranging Beacon                                                                                                                                                     |
| <a id="#VEHICLE_MOUNT_MODE_RETRACT"></a> VEHICLE_MOUNT_MODE_RETRACT                                                                                                          | `uint8`  | 0    | Load and keep safe position (Roll,Pitch,Yaw) from permanent memory and stop stabilization.                                      |
| <a id="#VEHICLE_MOUNT_MODE_NEUTRAL"></a> VEHICLE_MOUNT_MODE_NEUTRAL                                                                                                          | `uint8`  | 1    | Load and keep neutral position (Roll,Pitch,Yaw) from permanent memory.                                                          |
| <a id="#VEHICLE_MOUNT_MODE_MAVLINK_TARGETING"></a> VEHICLE_MOUNT_MODE_MAVLINK_TARGETING                                                                 | `uint8`  | 2    | Load neutral position and start MAVLink Roll,Pitch,Yaw control with stabilization.                                                                 |
| <a id="#VEHICLE_MOUNT_MODE_RC_TARGETING"></a> VEHICLE_MOUNT_MODE_RC_TARGETING                                                                           | `uint8`  | 3    | Load neutral position and start RC Roll,Pitch,Yaw control with stabilization.                                                                      |
| <a id="#VEHICLE_MOUNT_MODE_GPS_POINT"></a> VEHICLE_MOUNT_MODE_GPS_POINT                                                                                 | `uint8`  | 4    | Load neutral position and start to point to Lat,Lon,Alt.                                                                                           |
| <a id="#VEHICLE_MOUNT_MODE_ENUM_END"></a> VEHICLE_MOUNT_MODE_ENUM_END                                                                                   | `uint8`  | 5    |                                                                                                                                                                    |
| <a id="#ACTUATOR_CONFIGURATION_NONE"></a> ACTUATOR_CONFIGURATION_NONE                                                                                                                             | `uint8`  | 0    | Do nothing.                                                                                                                                        |
| <a id="#ACTUATOR_CONFIGURATION_BEEP"></a> ACTUATOR_CONFIGURATION_BEEP                                                                                                                             | `uint8`  | 1    | Command the actuator to beep now.                                                                                                                  |
| <a id="#ACTUATOR_CONFIGURATION_3D_MODE_ON"></a> ACTUATOR_CONFIGURATION_3D_MODE_ON                                                                       | `uint8`  | 2    | Permanently set the actuator (ESC) to 3D mode (reversible thrust).                                           |
| <a id="#ACTUATOR_CONFIGURATION_3D_MODE_OFF"></a> ACTUATOR_CONFIGURATION_3D_MODE_OFF                                                                     | `uint8`  | 3    | Permanently set the actuator (ESC) to non 3D mode (non-reversible thrust).                                   |
| <a id="#ACTUATOR_CONFIGURATION_SPIN_DIRECTION1"></a> ACTUATOR_CONFIGURATION_SPIN_DIRECTION1                                                                                  | `uint8`  | 4    | Permanently set the actuator (ESC) to spin direction 1 (which can be clockwise or counter-clockwise).        |
| <a id="#ACTUATOR_CONFIGURATION_SPIN_DIRECTION2"></a> ACTUATOR_CONFIGURATION_SPIN_DIRECTION2                                                                                  | `uint8`  | 5    | Permanently set the actuator (ESC) to spin direction 2 (opposite of direction 1).                            |
| <a id="#PARACHUTE_ACTION_DISABLE"></a> PARACHUTE_ACTION_DISABLE                                                                                                                                   | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#PARACHUTE_ACTION_ENABLE"></a> PARACHUTE_ACTION_ENABLE                                                                                                                                     | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#PARACHUTE_ACTION_RELEASE"></a> PARACHUTE_ACTION_RELEASE                                                                                                                                   | `uint8`  | 2    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_GYRO"></a> FAILURE_UNIT_SENSOR_GYRO                                                                                                              | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_ACCEL"></a> FAILURE_UNIT_SENSOR_ACCEL                                                                                                            | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_MAG"></a> FAILURE_UNIT_SENSOR_MAG                                                                                                                | `uint8`  | 2    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_BARO"></a> FAILURE_UNIT_SENSOR_BARO                                                                                                              | `uint8`  | 3    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_GPS"></a> FAILURE_UNIT_SENSOR_GPS                                                                                                                | `uint8`  | 4    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_OPTICAL_FLOW"></a> FAILURE_UNIT_SENSOR_OPTICAL_FLOW                                                                         | `uint8`  | 5    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_VIO"></a> FAILURE_UNIT_SENSOR_VIO                                                                                                                | `uint8`  | 6    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_DISTANCE_SENSOR"></a> FAILURE_UNIT_SENSOR_DISTANCE_SENSOR                                                                   | `uint8`  | 7    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SENSOR_AIRSPEED"></a> FAILURE_UNIT_SENSOR_AIRSPEED                                                                                                      | `uint8`  | 8    |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_BATTERY"></a> FAILURE_UNIT_SYSTEM_BATTERY                                                                                                        | `uint8`  | 100  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_MOTOR"></a> FAILURE_UNIT_SYSTEM_MOTOR                                                                                                            | `uint8`  | 101  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_SERVO"></a> FAILURE_UNIT_SYSTEM_SERVO                                                                                                            | `uint8`  | 102  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_AVOIDANCE"></a> FAILURE_UNIT_SYSTEM_AVOIDANCE                                                                                                    | `uint8`  | 103  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_RC_SIGNAL"></a> FAILURE_UNIT_SYSTEM_RC_SIGNAL                                                                               | `uint8`  | 104  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_MAVLINK_SIGNAL"></a> FAILURE_UNIT_SYSTEM_MAVLINK_SIGNAL                                                                     | `uint8`  | 105  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_ESC"></a> FAILURE_UNIT_SYSTEM_ESC                                                                                                                | `uint8`  | 106  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_SYSTEM_TRAFFIC_AVOIDANCE"></a> FAILURE_UNIT_SYSTEM_TRAFFIC_AVOIDANCE                                                               | `uint8`  | 107  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_DATALINK_LTE"></a> FAILURE_UNIT_DATALINK_LTE                                                                                                            | `uint8`  | 150  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_DATALINK_WIFI"></a> FAILURE_UNIT_DATALINK_WIFI                                                                                                          | `uint8`  | 151  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_DATALINK_TELEM_RADIO"></a> FAILURE_UNIT_DATALINK_TELEM_RADIO                                                                       | `uint8`  | 152  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_BUS_CAN"></a> FAILURE_UNIT_BUS_CAN                                                                                                                      | `uint8`  | 200  |                                                                                                                                                                    |
| <a id="#FAILURE_UNIT_BUS_I2C"></a> FAILURE_UNIT_BUS_I2C                                                                                                                      | `uint8`  | 201  |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_OK"></a> FAILURE_TYPE_OK                                                                                                                                                     | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_OFF"></a> FAILURE_TYPE_OFF                                                                                                                                                   | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_STUCK"></a> FAILURE_TYPE_STUCK                                                                                                                                               | `uint8`  | 2    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_GARBAGE"></a> FAILURE_TYPE_GARBAGE                                                                                                                                           | `uint8`  | 3    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_WRONG"></a> FAILURE_TYPE_WRONG                                                                                                                                               | `uint8`  | 4    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_SLOW"></a> FAILURE_TYPE_SLOW                                                                                                                                                 | `uint8`  | 5    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_DELAYED"></a> FAILURE_TYPE_DELAYED                                                                                                                                           | `uint8`  | 6    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_INTERMITTENT"></a> FAILURE_TYPE_INTERMITTENT                                                                                                                                 | `uint8`  | 7    |                                                                                                                                                                    |
| <a id="#FAILURE_TYPE_DRIFT"></a> FAILURE_TYPE_DRIFT                                                                                                                                               | `uint8`  | 8    |                                                                                                                                                                    |
| <a id="#RC_TYPE_SPEKTRUM"></a> RC_TYPE_SPEKTRUM                                                                                                                                                   | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#RC_TYPE_CRSF"></a> RC_TYPE_CRSF                                                                                                                                                           | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#RC_SUB_TYPE_SPEKTRUM_DSM2"></a> RC_SUB_TYPE_SPEKTRUM_DSM2                                                                                       | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#RC_SUB_TYPE_SPEKTRUM_DSMX"></a> RC_SUB_TYPE_SPEKTRUM_DSMX                                                                                       | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#RC_SUB_TYPE_SPEKTRUM_DSMX8"></a> RC_SUB_TYPE_SPEKTRUM_DSMX8                                                                                     | `uint8`  | 2    |                                                                                                                                                                    |
| <a id="#ARMING_ACTION_DISARM"></a> ARMING_ACTION_DISARM                                                                                                                                           | `int8`   | 0    |                                                                                                                                                                    |
| <a id="#ARMING_ACTION_ARM"></a> ARMING_ACTION_ARM                                                                                                                                                 | `int8`   | 1    |                                                                                                                                                                    |
| <a id="#GRIPPER_ACTION_RELEASE"></a> GRIPPER_ACTION_RELEASE                                                                                                                                       | `uint8`  | 0    |                                                                                                                                                                    |
| <a id="#GRIPPER_ACTION_GRAB"></a> GRIPPER_ACTION_GRAB                                                                                                                                             | `uint8`  | 1    |                                                                                                                                                                    |
| <a id="#REBOOT_SHUTDOWN_ACTION_NONE"></a> REBOOT_SHUTDOWN_ACTION_NONE                                                                                                        | `uint8`  | 0    | Do nothing.                                                                                                                                        |
| <a id="#REBOOT_SHUTDOWN_ACTION_REBOOT"></a> REBOOT_SHUTDOWN_ACTION_REBOOT                                                                                                    | `uint8`  | 1    | Reboot.                                                                                                                                            |
| <a id="#REBOOT_SHUTDOWN_ACTION_SHUTDOWN"></a> REBOOT_SHUTDOWN_ACTION_SHUTDOWN                                                                                                | `uint8`  | 2    | Shut down.                                                                                                                                         |
| <a id="#REBOOT_SHUTDOWN_ACTION_REBOOT_TO_BOOTLOADER"></a> REBOOT_SHUTDOWN_ACTION_REBOOT_TO_BOOTLOADER                              | `uint8`  | 3    | Reboot into the PX4 bootloader and stay there until upgraded.                                                                                      |
| <a id="#REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER"></a> REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER | `uint8`  | 6    | Reboot into the chip's ROM bootloader.                                                                                                             |
| <a id="#SAFETY_SAFE"></a> SAFETY_SAFE                                                                                                                                                                                  | `uint8`  | 0    | Activate safety (MAVLink SAFETY_SWITCH_STATE_SAFE)                               |
| <a id="#SAFETY_DANGEROUS"></a> SAFETY_DANGEROUS                                                                                                                                                                        | `uint8`  | 1    | Deactivate safety (MAVLink SAFETY_SWITCH_STATE_DANGEROUS)                        |
| <a id="#ORB_QUEUE_LENGTH"></a> ORB_QUEUE_LENGTH                                                                                                                                                   | `uint8`  | 8    |                                                                                                                                                                    |
| <a id="#COMPONENT_MODE_EXECUTOR_START"></a> COMPONENT_MODE_EXECUTOR_START                                                                                                    | `uint16` | 1000 |                                                                                                                                                                    |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/versioned/VehicleCommand.msg)

:::details
Click here to see original file

```c
# Vehicle Command uORB message. Used for commanding a mission / action / etc.
# Follows the MAVLink COMMAND_INT / COMMAND_LONG definition

uint32 MESSAGE_VERSION = 1

uint64 timestamp # [us] Time since system start.

uint16 VEHICLE_CMD_CUSTOM_0 = 0 # Test command.
uint16 VEHICLE_CMD_CUSTOM_1 = 1 # Test command.
uint16 VEHICLE_CMD_CUSTOM_2 = 2 # Test command.
uint16 VEHICLE_CMD_NAV_WAYPOINT = 16 # Navigate to MISSION. |[s] (decimal) Hold time. (ignored by fixed wing, time to stay at MISSION for rotary wing)|[m] Acceptance radius (if the sphere with this radius is hit, the MISSION counts as reached)|0 to pass through the WP, if > 0 radius [m] to pass by WP. Positive value for clockwise orbit, negative value for counter-clockwise orbit. Allows trajectory control.|Desired yaw angle at MISSION (rotary wing)|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_LOITER_UNLIM = 17 # Loiter around this MISSION an unlimited amount of time. |Unused|Unused|[m] Radius around MISSION. If positive loiter clockwise, else counter-clockwise|Desired yaw angle.|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_LOITER_TURNS = 18 # Loiter around this MISSION for X turns. |Turns|Unused|Radius around MISSION [m]. If positive loiter clockwise, else counter-clockwise|Desired yaw angle.|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_LOITER_TIME = 19 # Loiter around this MISSION for time. |[s] Seconds (decimal)|Unused|Radius around MISSION [m]. If positive loiter clockwise, else counter-clockwise|Desired yaw angle.|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_RETURN_TO_LAUNCH = 20 # Return to launch location. |Unused|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_NAV_LAND = 21 # Land at location. |Unused|Unused|Unused|Desired yaw angle.|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_TAKEOFF = 22 # Takeoff from ground / hand. |Unused (FW pitch from FW_TKO_PITCH_MIN)|Unused|Unused|[deg] [@range 0,360] Multicopter: yaw angle in NED if yaw source available, ignored otherwise. Fixed-wing: course over ground to continue on in Guided Course mode after the climbout (only if no latitude/longitude is set), NaN = Hold mode|Latitude (WGS-84)|Longitude (WGS-84)|[m] Altitude AMSL|
uint16 VEHICLE_CMD_NAV_PRECLAND = 23 # Attempt a precision landing.
uint16 VEHICLE_CMD_DO_ORBIT = 34 # Start orbiting on the circumference of a circle defined by the parameters. |[m] Radius|[m/s] Velocity|[@enum ORBIT_YAW_BEHAVIOUR] Yaw behaviour|Unused|Latitude/X|Longitude/Y|Altitude/Z|
uint16 VEHICLE_CMD_DO_FIGUREEIGHT = 35 # Start flying on the outline of a figure eight defined by the parameters. |[m] Major radius|[m] Minor radius|[m/s] Velocity|Orientation|Latitude/X|Longitude/Y|Altitude/Z|
uint16 VEHICLE_CMD_NAV_ROI = 80 # Sets the region of interest (ROI) for a sensor set or the vehicle itself. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras. |[@enum VEHICLE_ROI] Region of interest mode.|MISSION index/ target ID.|ROI index (allows a vehicle to manage multiple ROI's)|Unused|x the location of the fixed ROI (see MAV_FRAME)|y|z|
uint16 VEHICLE_CMD_NAV_PATHPLANNING = 81 # Control autonomous path planning on the MAV. |0: Disable local obstacle avoidance / local path planning (without resetting map), 1: Enable local path planning, 2: Enable and reset local path planning|0: Disable full path planning (without resetting map), 1: Enable, 2: Enable and reset map/occupancy grid, 3: Enable and reset planned route, but not occupancy grid|Unused|[deg] [@range 0, 360] Yaw angle at goal, in compass degrees|Latitude/X of goal|Longitude/Y of goal|Altitude/Z of goal|
uint16 VEHICLE_CMD_NAV_VTOL_TAKEOFF = 84 # Takeoff from ground / hand and transition to fixed wing. |Minimum pitch (if airspeed sensor present), desired pitch without sensor|Transition heading, 0: Default, 3: Use specified transition heading|Unused|Yaw angle (if magnetometer present), ignored without magnetometer|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_VTOL_LAND = 85 # Transition to MC and land at location. |Unused|Unused|Unused|Desired yaw angle.|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_NAV_GUIDED_LIMITS = 90 # Set limits for external control. |[s] Timeout  - maximum time that external controller will be allowed to control vehicle. 0 means no timeout|[m] Absolute altitude min AMSL - if vehicle moves below this alt, the command will be aborted and the mission will continue. 0 means no lower altitude limit|[m] Absolute altitude max - if vehicle moves above this alt, the command will be aborted and the mission will continue. 0 means no upper altitude limit|[m] Horizontal move limit (AMSL) - if vehicle moves more than this distance from it's location at the moment the command was executed, the command will be aborted and the mission will continue. 0 means no horizontal altitude limit|Unused|Unused|Unused|
uint16 VEHICLE_CMD_NAV_GUIDED_MASTER = 91 # Set id of master controller. |System ID|Component ID|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_NAV_DELAY = 93 # Delay the next navigation command a number of seconds or until a specified time. |[s] Delay (decimal, -1 to enable time-of-day fields)|[h] hour (24h format, UTC, -1 to ignore)|minute (24h format, UTC, -1 to ignore)|second (24h format, UTC)|Unused|Unused|Unused|
uint16 VEHICLE_CMD_NAV_LAST = 95 # NOP - This command is only used to mark the upper limit of the NAV/ACTION commands in the enumeration.|Unused|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_CONDITION_DELAY = 112 # Delay mission state machine. |[s] Delay (decimal seconds)|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_CONDITION_CHANGE_ALT = 113 # Ascend/descend at rate. Delay mission state machine until desired altitude reached.|Descent / Ascend rate (m/s)|Unused|Unused|Unused|Unused|Unused|Finish Altitude|
uint16 VEHICLE_CMD_CONDITION_DISTANCE = 114 # Delay mission state machine until within desired distance of next NAV point. |Distance [m]|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_CONDITION_YAW = 115 # Reach a certain target angle. |[deg] [@range 0,360] Target angle. 0 is north|[deg/s] Speed during yaw change|[@range -1,1] Direction: negative: counter clockwise, positive: clockwise |[ 1,0] Relative offset or absolute angle|Unused|Unused|Unused|
uint16 VEHICLE_CMD_CONDITION_LAST = 159 # NOP - This command is only used to mark the upper limit of the CONDITION commands in the enumeration. |Unused|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_CONDITION_GATE = 4501 # Wait until passing a threshold. |2D coord mode: 0: Orthogonal to planned route|Altitude mode: 0: Ignore altitude|Unused|Unused|Lat|Lon|Alt|
uint16 VEHICLE_CMD_DO_SET_MODE = 176 # Set system mode. |Mode, as defined by ENUM MAV_MODE|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_JUMP = 177 # Jump to the desired command in the mission list. Repeat this action only the specified number of times. |Sequence number|Repeat count|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_CHANGE_SPEED = 178 # Change speed and/or throttle set points. |[@enum SPEED_TYPE] Speed type (0=Airspeed, 1=Ground Speed)|Speed (m/s, -1 indicates no change)|[%] Throttle ( Percent, -1 indicates no change)|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_HOME = 179 # Changes the home location either to the current location or a specified location. |Use current (1=use current location, 0=use specified location)|Unused|Unused|Unused|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_DO_SET_PARAMETER = 180 # Set a system parameter. Caution! Use of this command requires knowledge of the numeric enumeration value of the parameter. |Parameter number|Parameter value|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_RELAY = 181 # Set a relay to a condition. |Relay number|Setting (1=on, 0=off, others possible depending on system hardware)|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_REPEAT_RELAY = 182 # Cycle a relay on and off for a desired number of cycles with a desired period. |Relay number|Cycle count|[s] Cycle time (decimal seconds)|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_REPEAT_SERVO = 184 # Cycle a between its nominal setting and a desired PWM for a desired number of cycles with a desired period. |Servo number|[us] PWM rate (1000 to 2000 typical)|Cycle count|[s] Cycle time|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_FLIGHTTERMINATION = 185 # Terminate flight immediately. |Flight termination activated if > 0.5|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_CHANGE_ALTITUDE = 186 # Set the vehicle to Loiter mode and change the altitude to specified value. |Altitude|Frame of new altitude|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_ACTUATOR = 187 # Sets actuators (e.g. servos) to a desired value. |Actuator 1|Actuator 2|Actuator 3|Actuator 4|Actuator 5|Actuator 6|Index|
uint16 VEHICLE_CMD_DO_LAND_START = 189 # Mission command to perform a landing. This is used as a marker in a mission to tell the autopilot where a sequence of mission items that represents a landing starts. It may also be sent via a COMMAND_LONG to trigger a landing, in which case the nearest (geographically) landing sequence in the mission will be used. The Latitude/Longitude is optional, and may be set to 0/0 if not needed. If specified then it will be used to help find the closest landing sequence. |Unused|Unused|Unused|Unused|Latitude|Longitude|Unused|
uint16 VEHICLE_CMD_DO_GO_AROUND = 191 # Mission command to safely abort an autonomous landing. |[m] Altitude|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_REPOSITION = 192 # Reposition to specific WGS84 GPS position. |[m/s] Ground speed|Bitmask|[m] Loiter radius for planes|[deg] Yaw|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_DO_PAUSE_CONTINUE = 193
uint16 VEHICLE_CMD_DO_SET_ROI_LOCATION = 195 # Sets the region of interest (ROI) to a location. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras. |Unused|Unused|Unused|Unused|Latitude|Longitude|Altitude|
uint16 VEHICLE_CMD_DO_SET_ROI_WPNEXT_OFFSET = 196 # Sets the region of interest (ROI) to be toward next waypoint, with optional pitch/roll/yaw offset. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras. |Unused|Unused|Unused|Unused|Pitch offset from next waypoint|Roll offset from next waypoint|Yaw offset from next waypoint|
uint16 VEHICLE_CMD_DO_SET_ROI_NONE = 197 # Cancels any previous ROI command returning the vehicle/sensors to default flight characteristics. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras. |Unused|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_CONTROL_VIDEO = 200 # Control onboard camera system. |Camera ID (-1 for all)|Transmission: 0: disabled, 1: enabled compressed, 2: enabled raw|Transmission mode: 0: video stream, >0: single images every n seconds (decimal seconds)|Recording: 0: disabled, 1: enabled compressed, 2: enabled raw|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_ROI = 201 # Sets the region of interest (ROI) for a sensor set or the vehicle itself. This can then be used by the vehicles control system to control the vehicle attitude and the attitude of various sensors such as cameras. |[@enum VEHICLE_ROI] Region of interest mode.|MISSION index/ target ID.|ROI index (allows a vehicle to manage multiple ROI's)|Unused|x the location of the fixed ROI (see MAV_FRAME)|y|z|
uint16 VEHICLE_CMD_DO_DIGICAM_CONTROL=203
uint16 VEHICLE_CMD_DO_MOUNT_CONFIGURE=204 # Mission command to configure a camera or antenna mount. |[@enum MAV_MOUNT_MODE] Mount operation mode|Stabilize roll? (1 = yes, 0 = no)|Stabilize pitch? (1 = yes, 0 = no)|stabilize yaw? (1 = yes, 0 = no)|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_MOUNT_CONTROL=205 # Mission command to control a camera or antenna mount. |[deg] Pitch or lat, depending on mount mode.|[deg] Roll or lon depending on mount mode|[deg]/[m] Yaw or alt depending on mount mode|Unused|Unused|Unused|[@enum MAV_MOUNT_MODE]|
uint16 VEHICLE_CMD_DO_SET_CAM_TRIGG_DIST=206 # Mission command to set TRIG_DIST for this flight. |[m] Camera trigger distance|[ms] Shutter integration time|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_FENCE_ENABLE=207 # Mission command to enable the geofence. |enable? (0=disable, 1=enable)|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_PARACHUTE=208 # Mission command to trigger a parachute. |action [@enum PARACHUTE_ACTION] (0=disable, 1=enable, 2=release, for some systems see [@enum PARACHUTE_ACTION], not in general message set.)|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_MOTOR_TEST=209 # Motor test command. |Instance (@range 1, )|throttle type|throttle|timeout [s]|Motor count|Test order|Unused|
uint16 VEHICLE_CMD_DO_INVERTED_FLIGHT=210 # Change to/from inverted flight. |inverted (0=normal, 1=inverted)|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_GRIPPER = 211 # Command to operate a gripper.
uint16 VEHICLE_CMD_DO_AUTOTUNE_ENABLE = 212 # Enable autotune module. |1 to enable|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_CAM_TRIGG_INTERVAL=214 # Mission command to set TRIG_INTERVAL for this flight. |[m] Camera trigger distance|Shutter integration time (ms)|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_MOUNT_CONTROL_QUAT=220 # Mission command to control a camera or antenna mount, using a quaternion as reference. |q1 - quaternion param #1, w (1 in null-rotation)|q2 - quaternion param #2, x (0 in null-rotation)|q3 - quaternion param #3, y (0 in null-rotation)|q4 - quaternion param #4, z (0 in null-rotation)|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_GUIDED_MASTER=221 # Set id of master controller. |System ID|Component ID|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_GUIDED_LIMITS=222 # Set limits for external control. |[s] Timeout - maximum time that external controller will be allowed to control vehicle. 0 means no timeout|[m] Absolute altitude min(AMSL) - if vehicle moves below this alt, the command will be aborted and the mission will continue. 0 means no lower altitude limit|[m] Absolute altitude max - if vehicle moves above this alt, the command will be aborted and the mission will continue. 0 means no upper altitude limit|[m] Horizontal move limit (AMSL) - if vehicle moves more than this distance from it's location at the moment the command was executed, the command will be aborted and the mission will continue. 0 means no horizontal altitude limit|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_SET_MISSION_CURRENT = 224 # Set the mission item with sequence number seq as current item and emit MISSION_CURRENT (whether or not the mission mode is active). ACKs FAILED if seq is out of range or there is no current mission item. |Mission sequence value to set, -1 for the current mission item (use to reset jump counters without changing the current item)|Reset repeat/jump counters and clear mission complete flag (1=true,0=false; default:0)|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_DO_LAST = 240 # NOP - This command is only used to mark the upper limit of the DO commands in the enumeration. |Unused|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_PREFLIGHT_CALIBRATION = 241 # Trigger calibration. This command will be only accepted if in pre-flight mode. See MAVLink spec MAV_CMD_PREFLIGHT_CALIBRATION.
uint16 PREFLIGHT_CALIBRATION_TEMPERATURE_CALIBRATION = 3# Param value for VEHICLE_CMD_PREFLIGHT_CALIBRATION to start temperature calibration.
uint16 VEHICLE_CMD_PREFLIGHT_SET_SENSOR_OFFSETS = 242 # Set sensor offsets. This command will be only accepted if in pre-flight mode. |Sensor to adjust the offsets for: 0: gyros, 1: accelerometer, 2: magnetometer, 3: barometer, 4: optical flow|X axis offset (or generic dimension 1), in the sensor's raw units|Y axis offset (or generic dimension 2), in the sensor's raw units|Z axis offset (or generic dimension 3), in the sensor's raw units|Generic dimension 4, in the sensor's raw units|Generic dimension 5, in the sensor's raw units|Generic dimension 6, in the sensor's raw units|
uint16 VEHICLE_CMD_PREFLIGHT_UAVCAN = 243 # UAVCAN configuration. If param 1 == 1 actuator mapping and direction assignment should be started.
uint16 VEHICLE_CMD_PREFLIGHT_STORAGE = 245 # Request storage of different parameter values and logs. This command will be only accepted if in pre-flight mode. |Parameter storage: 0: READ FROM FLASH/EEPROM, 1: WRITE CURRENT TO FLASH/EEPROM|Mission storage: 0: READ FROM FLASH/EEPROM, 1: WRITE CURRENT TO FLASH/EEPROM|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246 # Request the reboot or shutdown of system components. |0: Do nothing for autopilot, 1: Reboot autopilot, 2: Shutdown autopilot.|0: Do nothing for onboard computer, 1: Reboot onboard computer, 2: Shutdown onboard computer.|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_OBLIQUE_SURVEY=260 # Mission command to set a Camera Auto Mount Pivoting Oblique Survey for this flight. |[m] Camera trigger distance|[ms] Shutter integration time|Camera minimum trigger interval|Number of positions|Roll|Pitch|Unused|
uint16 VEHICLE_CMD_DO_SET_STANDARD_MODE=262 # Enable the specified standard MAVLink mode. |MAV_STANDARD_MODE|
uint16 VEHICLE_CMD_GIMBAL_DEVICE_INFORMATION = 283 # Command to ask information about a low level gimbal.

uint16 VEHICLE_CMD_MISSION_START = 300 # Start running a mission. |first_item: the first mission item to run|last_item: the last mission item to run (after this item is run, the mission ends)|
uint16 VEHICLE_CMD_ACTUATOR_GROUP_TEST = 309 # Test groups of related actuators (e.g. all actuators contributing to roll torque). |[@enum ACTUATOR_TEST_GROUP] Group|[@range -1,1] Value|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_ACTUATOR_TEST = 310 # Actuator testing command. |[@range -1,1] value|[s] timeout|Unused|Unused|output function|
uint16 VEHICLE_CMD_CONFIGURE_ACTUATOR = 311 # Actuator configuration command. |configuration|Unused|Unused|Unused|output function|
uint16 VEHICLE_CMD_ESC_REQUEST_EEPROM = 312 # Request EEPROM data from an ESC. |ESC Index|Firmware Type|Unused|Unused|Unused|
uint16 VEHICLE_CMD_COMPONENT_ARM_DISARM = 400 # Arms / Disarms a component. |1 to arm, 0 to disarm.
uint16 VEHICLE_CMD_RUN_PREARM_CHECKS = 401 # Instructs a target system to run pre-arm checks.
uint16 VEHICLE_CMD_INJECT_FAILURE = 420 # Inject artificial failure for testing purposes.
uint16 VEHICLE_CMD_START_RX_PAIR = 500 # Starts receiver pairing. |0:Spektrum|0:Spektrum DSM2, 1:Spektrum DSMX|
uint16 VEHICLE_CMD_REQUEST_MESSAGE = 512 # Request to send a single instance of the specified message.
uint16 VEHICLE_CMD_REQUEST_CAMERA_INFORMATION = 521 # Request camera information (CAMERA_INFORMATION). |0: No action 1: Request camera capabilities|Reserved (all remaining params)|Reserved (default:0)|Reserved (default:0)|Reserved (default:0)|Reserved (default:0)|Reserved (default:0)|
uint16 VEHICLE_CMD_SET_CAMERA_MODE = 530 # Set camera capture mode (photo, video, etc.).
uint16 VEHICLE_CMD_SET_CAMERA_ZOOM = 531 # Set camera zoom.
uint16 VEHICLE_CMD_SET_CAMERA_FOCUS = 532
uint16 VEHICLE_CMD_EXTERNAL_ATTITUDE_ESTIMATE = 620 # Set an external estimate of vehicle attitude in degrees.
uint16 VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW = 1000 # Setpoint to be sent to a gimbal manager to set a gimbal pitch and yaw.
uint16 VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE = 1001 # Gimbal configuration to set which sysid/compid is in primary and secondary control.
uint16 VEHICLE_CMD_IMAGE_START_CAPTURE = 2000 # Start image capture sequence.
uint16 VEHICLE_CMD_DO_TRIGGER_CONTROL = 2003 # Enable or disable on-board camera triggering system.
uint16 VEHICLE_CMD_VIDEO_START_CAPTURE = 2500 # Start a video capture.
uint16 VEHICLE_CMD_VIDEO_STOP_CAPTURE = 2501 # Stop the current video capture.
uint16 VEHICLE_CMD_LOGGING_START = 2510 # Start streaming ULog data.
uint16 VEHICLE_CMD_LOGGING_STOP = 2511 # Stop streaming ULog data.
uint16 VEHICLE_CMD_CONTROL_HIGH_LATENCY = 2600 # Control starting/stopping transmitting data over the high latency link.
uint16 VEHICLE_CMD_DO_VTOL_TRANSITION = 3000 # Command VTOL transition.
uint16 VEHICLE_CMD_DO_SET_SAFETY_SWITCH_STATE = 5300 # Command safety on/off. |SAFETY_SAFE (0) to activate safety, SAFETY_DANGEROUS (1) to deactivate safety and allow non-throttling actuator movement|Unused|Unused|Unused|Unused|Unused|Unused|
uint16 VEHICLE_CMD_ARM_AUTHORIZATION_REQUEST = 3001 # Request arm authorization.
uint16 VEHICLE_CMD_PAYLOAD_PREPARE_DEPLOY = 30001 # Prepare a payload deployment in the flight plan.
uint16 VEHICLE_CMD_PAYLOAD_CONTROL_DEPLOY = 30002 # Control a pre-programmed payload deployment.
uint16 VEHICLE_CMD_FIXED_MAG_CAL_YAW = 42006 # Magnetometer calibration based on provided known yaw. This allows for fast calibration using WMM field tables in the vehicle, given only the known yaw of the vehicle. If Latitude and longitude are both zero then use the current vehicle location.
uint16 VEHICLE_CMD_DO_WINCH = 42600 # Command to operate winch.

uint16 VEHICLE_CMD_EXTERNAL_POSITION_ESTIMATE = 43003 # External reset of estimator global position when dead reckoning.
uint16 VEHICLE_CMD_EXTERNAL_WIND_ESTIMATE = 43004
uint16 VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE = 43006 # Enable/disable estimator sensor fusion. |Source (FUSION_SOURCE_*)|Sensor instance (0-based)|Enable (1) or Disable (0)|Estimator Instance (NaN: not used)|Empty|Empty|Empty|
# Sensor fusion source types for VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE
uint8 FUSION_SOURCE_GPS = 0   # GNSS (EKF2_GPS{i}_CTRL, use instance param)
uint8 FUSION_SOURCE_OF = 1    # Optical Flow (toggles all sensors, per-slot config via EKF2_OF{i}_CTRL)
uint8 FUSION_SOURCE_EV = 2    # External Vision (EKF2_EV_CTRL)
uint8 FUSION_SOURCE_AGP = 3   # Auxiliary Global Position (EKF2_AGP{i}_CTRL, use instance param)
uint8 FUSION_SOURCE_BARO = 4  # Barometer (EKF2_BARO_CTRL)
uint8 FUSION_SOURCE_RNG = 5   # Range Finder (EKF2_RNG_CTRL)
uint8 FUSION_SOURCE_MAG = 6   # Magnetometer (EKF2_MAG_TYPE)
uint8 FUSION_SOURCE_ASPD = 7  # Airspeed (EKF2_ARSP_THR)
uint8 FUSION_SOURCE_RNGBCN = 8 # Ranging Beacon

# PX4 vehicle commands (beyond 16 bit MAVLink commands).
uint32 VEHICLE_CMD_PX4_INTERNAL_START = 65537 # Start of PX4 internal only vehicle commands (> UINT16_MAX).
uint32 VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN = 100000 # Sets the GPS coordinates of the vehicle local origin (0,0,0) position. |Unused|Unused|Unused|Unused|Latitude (WGS-84)|Longitude (WGS-84)|[m] Altitude (AMSL from GNSS, positive above ground)|
uint32 VEHICLE_CMD_SET_NAV_STATE = 100001 # Change mode by specifying nav_state directly. |nav_state|Unused|Unused|Unused|Unused|Unused|Unused|

uint16 VEHICLE_CMD_DO_SET_GLOBAL_ORIGIN = 611 # Sets GNSS coordinates of the vehicle local origin (0,0,0) position. Send as COMMAND_INT with MAV_FRAME_GLOBAL_INT. |Unused|Unused|Unused|Unused|Latitude (WGS-84)|Longitude (WGS-84)|[m] Altitude (AMSL)|
uint16 VEHICLE_CMD_GUIDED_CHANGE_HEADING = 43002 # Change heading/course. param1: heading type (0=course-over-ground, 1=heading). param2: target [deg]. param3: max rate [deg/s]. |Heading type (HEADING_TYPE enum)|[deg] Target bearing [0..360]|[deg/s] Max rate of change|Unused|Unused|Unused|Unused|

uint8 VEHICLE_MOUNT_MODE_RETRACT = 0 # Load and keep safe position (Roll,Pitch,Yaw) from permanent memory and stop stabilization.
uint8 VEHICLE_MOUNT_MODE_NEUTRAL = 1 # Load and keep neutral position (Roll,Pitch,Yaw) from permanent memory.
uint8 VEHICLE_MOUNT_MODE_MAVLINK_TARGETING = 2 # Load neutral position and start MAVLink Roll,Pitch,Yaw control with stabilization.
uint8 VEHICLE_MOUNT_MODE_RC_TARGETING = 3 # Load neutral position and start RC Roll,Pitch,Yaw control with stabilization.
uint8 VEHICLE_MOUNT_MODE_GPS_POINT = 4 # Load neutral position and start to point to Lat,Lon,Alt.
uint8 VEHICLE_MOUNT_MODE_ENUM_END = 5 #

uint8 VEHICLE_ROI_NONE = 0 # No region of interest.
uint8 VEHICLE_ROI_WPNEXT = 1 # Point toward next MISSION.
uint8 VEHICLE_ROI_WPINDEX = 2 # Point toward given MISSION.
uint8 VEHICLE_ROI_LOCATION = 3 # Point toward fixed location.
uint8 VEHICLE_ROI_TARGET = 4 # Point toward target.
uint8 VEHICLE_ROI_ENUM_END = 5

uint8 ACTUATOR_CONFIGURATION_NONE = 0 # Do nothing.
uint8 ACTUATOR_CONFIGURATION_BEEP = 1 # Command the actuator to beep now.
uint8 ACTUATOR_CONFIGURATION_3D_MODE_ON = 2 # Permanently set the actuator (ESC) to 3D mode (reversible thrust).
uint8 ACTUATOR_CONFIGURATION_3D_MODE_OFF = 3 # Permanently set the actuator (ESC) to non 3D mode (non-reversible thrust).
uint8 ACTUATOR_CONFIGURATION_SPIN_DIRECTION1 = 4 # Permanently set the actuator (ESC) to spin direction 1 (which can be clockwise or counter-clockwise).
uint8 ACTUATOR_CONFIGURATION_SPIN_DIRECTION2 = 5 # Permanently set the actuator (ESC) to spin direction 2 (opposite of direction 1).

uint8 PARACHUTE_ACTION_DISABLE = 0
uint8 PARACHUTE_ACTION_ENABLE = 1
uint8 PARACHUTE_ACTION_RELEASE = 2

uint8 FAILURE_UNIT_SENSOR_GYRO = 0
uint8 FAILURE_UNIT_SENSOR_ACCEL = 1
uint8 FAILURE_UNIT_SENSOR_MAG = 2
uint8 FAILURE_UNIT_SENSOR_BARO = 3
uint8 FAILURE_UNIT_SENSOR_GPS = 4
uint8 FAILURE_UNIT_SENSOR_OPTICAL_FLOW = 5
uint8 FAILURE_UNIT_SENSOR_VIO = 6
uint8 FAILURE_UNIT_SENSOR_DISTANCE_SENSOR = 7
uint8 FAILURE_UNIT_SENSOR_AIRSPEED = 8
uint8 FAILURE_UNIT_SYSTEM_BATTERY = 100
uint8 FAILURE_UNIT_SYSTEM_MOTOR = 101
uint8 FAILURE_UNIT_SYSTEM_SERVO = 102
uint8 FAILURE_UNIT_SYSTEM_AVOIDANCE = 103
uint8 FAILURE_UNIT_SYSTEM_RC_SIGNAL = 104
uint8 FAILURE_UNIT_SYSTEM_MAVLINK_SIGNAL = 105
uint8 FAILURE_UNIT_SYSTEM_ESC = 106
uint8 FAILURE_UNIT_SYSTEM_TRAFFIC_AVOIDANCE = 107
uint8 FAILURE_UNIT_DATALINK_LTE = 150
uint8 FAILURE_UNIT_DATALINK_WIFI = 151
uint8 FAILURE_UNIT_DATALINK_TELEM_RADIO = 152
uint8 FAILURE_UNIT_BUS_CAN = 200
uint8 FAILURE_UNIT_BUS_I2C = 201

uint8 FAILURE_TYPE_OK = 0
uint8 FAILURE_TYPE_OFF = 1
uint8 FAILURE_TYPE_STUCK = 2
uint8 FAILURE_TYPE_GARBAGE = 3
uint8 FAILURE_TYPE_WRONG = 4
uint8 FAILURE_TYPE_SLOW = 5
uint8 FAILURE_TYPE_DELAYED = 6
uint8 FAILURE_TYPE_INTERMITTENT = 7
uint8 FAILURE_TYPE_DRIFT = 8

# Used as param1 in DO_CHANGE_SPEED command.
uint8 SPEED_TYPE_AIRSPEED = 0
uint8 SPEED_TYPE_GROUNDSPEED = 1
uint8 SPEED_TYPE_CLIMB_SPEED = 2
uint8 SPEED_TYPE_DESCEND_SPEED = 3

# Used as param3 in CMD_DO_ORBIT.
uint8 ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER = 0
uint8 ORBIT_YAW_BEHAVIOUR_HOLD_INITIAL_HEADING = 1
uint8 ORBIT_YAW_BEHAVIOUR_UNCONTROLLED = 2
uint8 ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE = 3
uint8 ORBIT_YAW_BEHAVIOUR_RC_CONTROLLED = 4
uint8 ORBIT_YAW_BEHAVIOUR_UNCHANGED = 5

# Used as param1&2 in CMD_START_RX_PAIR.
uint8 RC_TYPE_SPEKTRUM = 0
uint8 RC_TYPE_CRSF = 1
uint8 RC_SUB_TYPE_SPEKTRUM_DSM2 = 0
uint8 RC_SUB_TYPE_SPEKTRUM_DSMX = 1
uint8 RC_SUB_TYPE_SPEKTRUM_DSMX8 = 2

# Used as param1 in ARM_DISARM command.
int8 ARMING_ACTION_DISARM = 0
int8 ARMING_ACTION_ARM = 1

# param2 in VEHICLE_CMD_DO_GRIPPER.
uint8 GRIPPER_ACTION_RELEASE = 0
uint8 GRIPPER_ACTION_GRAB = 1

# Used as param1 in PREFLIGHT_REBOOT_SHUTDOWN command (matches MAVLink REBOOT_SHUTDOWN_ACTION enum).
uint8 REBOOT_SHUTDOWN_ACTION_NONE = 0 # Do nothing.
uint8 REBOOT_SHUTDOWN_ACTION_REBOOT = 1 # Reboot.
uint8 REBOOT_SHUTDOWN_ACTION_SHUTDOWN = 2 # Shut down.
uint8 REBOOT_SHUTDOWN_ACTION_REBOOT_TO_BOOTLOADER = 3 # Reboot into the PX4 bootloader and stay there until upgraded.
uint8 REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER = 6 # Reboot into the chip's ROM bootloader.

# Used as param1 in DO_SET_SAFETY_SWITCH_STATE command (matches MAVLink SAFETY_SWITCH_STATE enum).
uint8 SAFETY_SAFE = 0 # Activate safety (MAVLink SAFETY_SWITCH_STATE_SAFE)
uint8 SAFETY_DANGEROUS = 1 # Deactivate safety (MAVLink SAFETY_SWITCH_STATE_DANGEROUS)

# param1 in VEHICLE_CMD_ACTUATOR_GROUP_TEST (matches MAVLink ACTUATOR_TEST_GROUP enum)
uint8 ACTUATOR_TEST_GROUP_ROLL_TORQUE = 0
uint8 ACTUATOR_TEST_GROUP_PITCH_TORQUE = 1
uint8 ACTUATOR_TEST_GROUP_YAW_TORQUE = 2
uint8 ACTUATOR_TEST_GROUP_COLLECTIVE_TILT = 3
uint8 ACTUATOR_TEST_GROUP_X_THRUST = 4
uint8 ACTUATOR_TEST_GROUP_Y_THRUST = 5
uint8 ACTUATOR_TEST_GROUP_Z_THRUST = 6

uint8 ORB_QUEUE_LENGTH = 8

float32 param1 # Parameter 1, as defined by MAVLink uint16 VEHICLE_CMD enum.
float32 param2 # Parameter 2, as defined by MAVLink uint16 VEHICLE_CMD enum.
float32 param3 # Parameter 3, as defined by MAVLink uint16 VEHICLE_CMD enum.
float32 param4 # Parameter 4, as defined by MAVLink uint16 VEHICLE_CMD enum.
float64 param5 # Parameter 5, as defined by MAVLink uint16 VEHICLE_CMD enum.
float64 param6 # Parameter 6, as defined by MAVLink uint16 VEHICLE_CMD enum.
float32 param7 # Parameter 7, as defined by MAVLink uint16 VEHICLE_CMD enum.
uint32 command # Command ID.
uint32 target_system # System which should execute the command.
uint8 target_component # Component which should execute the command, 0 for all components.
uint32 source_system # System sending the command.
uint16 source_component # Component / mode executor sending the command.
uint8 confirmation # 0: First transmission of this command. 1-255: Confirmation transmissions (e.g. for kill command).
bool from_external

uint16 COMPONENT_MODE_EXECUTOR_START = 1000

# TOPICS vehicle_command gimbal_v1_command vehicle_command_mode_executor
```

:::
