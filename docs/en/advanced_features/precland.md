# Precision Landing

PX4 supports precision landing for _multicopters_ on either stationary or moving targets.
The target may be provided by an onboard IR sensor and a landing beacon, or by an offboard positioning system.

Precision landing can be [started/initiated](#initiating-a-precision-landing) as part of a [mission](#mission), in a [Return mode](#return-mode-precision-landing) landing, or by entering the [_Precision Land_ flight mode](#precision-landing-flight-mode).

::: info
Precision landing is only possible with a valid global position (due to a limitation in the current implementation of the position controller).
:::

## Overview

### Land Modes

A precision landing can be configured to either be "required" or "opportunistic".
The choice of mode affects how a precision landing is performed.

#### Required Mode

In _Required Mode_ the vehicle will search for the target if it is not visible during the landing.
The vehicle will perform a precision landing if a target is located.

The vehicle descends normally above the landing point until it is below the search altitude ([PLD_SRCH_ALT](../advanced_config/parameter_reference.md#PLD_SRCH_ALT)) above the [ground](#ground-height).
If the target is not visible there, the vehicle holds at the search altitude (climbing back to it if it was already lower) and waits for the target.
If the target is still not visible after the search timeout ([PLD_SRCH_TOUT](../advanced_config/parameter_reference.md#PLD_SRCH_TOUT)), a normal landing is initiated at the current position.
Setting `PLD_SRCH_TOUT` or [PLD_MAX_SRCH](../advanced_config/parameter_reference.md#PLD_MAX_SRCH) to `0` disables the search.

::: info
If using an offboard positioning system PX4 assumes that the target is visible when it is receiving MAVLink [LANDING_TARGET](https://mavlink.io/en/messages/common.html#LANDING_TARGET) messages.
:::

#### Opportunistic Mode

In _Opportunistic Mode_ the vehicle performs a normal landing and uses the target _if_ it becomes visible.
It never stops or climbs to search for the target.

### Landing Phases

A precision landing has the following phases:

1. **Start:** The vehicle flies to the landing point at its current altitude.
   The landing point is the land waypoint of a mission or Return, or the current position when the _Precision Land_ mode is entered.
   If the target is already visible, the vehicle starts the descent right away.

1. **Descent without target:** The vehicle descends normally above the landing point.
   In [Required Mode](#required-mode) it starts searching once it is below the search altitude ([PLD_SRCH_ALT](../advanced_config/parameter_reference.md#PLD_SRCH_ALT)).
   Otherwise it lands at the landing point.
   If the target is visible while the vehicle is above the search altitude, the vehicle descends towards it without stopping, and the last seen target position becomes the landing point.

1. **Search:** Only in [Required Mode](#required-mode).
   The vehicle holds above the landing point at the search altitude, climbing back to it if needed.
   If the target is not found within the search timeout ([PLD_SRCH_TOUT](../advanced_config/parameter_reference.md#PLD_SRCH_TOUT)), the vehicle does a normal landing at its current position (fallback).

1. **Horizontal approach:** The vehicle approaches the target horizontally while keeping its altitude.
   Once it has been within a threshold ([PLD_HACC_RAD](../advanced_config/parameter_reference.md#PLD_HACC_RAD)) of the visible target for two seconds, the next phase is entered.
   If the target is lost (not visible for longer than [PLD_BTOUT](../advanced_config/parameter_reference.md#PLD_BTOUT)), the vehicle continues to the last known target position and then [searches again](#losing-the-target).

1. **Descent over target:** The vehicle descends, while remaining centred over the target.
   If the target is lost during this phase (not visible for longer than `PLD_BTOUT`), the vehicle [searches again](#losing-the-target).
   If [PLD_DRIFT_RAD](../advanced_config/parameter_reference.md#PLD_DRIFT_RAD) is set and the vehicle drifts farther than this from the target, it stops descending and returns to the horizontal approach.

1. **Final approach:** When the vehicle is less than [PLD_FAPPR_ALT](../advanced_config/parameter_reference.md#PLD_FAPPR_ALT) above the target, it lands on the last target position without further horizontal corrections.
   The landing continues even if the target is lost, as it is often too close to be seen.

The vehicle switches to the horizontal approach as soon as the target is visible during the search, or during the descent without target once it is below the search altitude.
If it is already less than `PLD_FAPPR_ALT` above the target, it goes straight on to the final approach.
The landing ends when touchdown is detected, in any phase.

A flow diagram showing the phases can be found in [landing phases flow diagram](#landing-phases-flow-diagram) below.

#### Losing the Target

When the target is lost, the landing point moves to the current vehicle position and the vehicle restarts the descent without target from there, searching again in [Required Mode](#required-mode).
This happens at most [PLD_MAX_SRCH](../advanced_config/parameter_reference.md#PLD_MAX_SRCH) times per landing.
The next time the target is lost, the vehicle does a normal landing at its current position (fallback), without using the target.
With `PLD_MAX_SRCH` set to `0` the vehicle falls back the first time the target is lost.

A target lost during the descent without target, while the vehicle is still above the search altitude, does not count: the vehicle keeps descending towards the last seen target position.

### Ground Height

The search altitude is a height above the ground.
The ground height is taken from the first valid source enabled in [MPC_LAND_GND_SRC](../advanced_config/parameter_reference.md#MPC_LAND_GND_SRC).

### Yaw Alignment

Precision landing can optionally align the multicopter's yaw to match the detected target orientation while the vehicle is approaching or descending above the pad.
Enable this behaviour with [PLD_YAW_EN](#PLD_YAW_EN).

When enabled, PX4 uses the [`vte_orientation`](../msg_docs/VteOrientation.md) topic (published by the [Vision Target Estimator](../advanced_features/vision_target_estimator.md)) to command the yaw setpoint as long as the orientation data remains valid.
If the orientation feed times out (see [PLD_BTOUT](../advanced_config/parameter_reference.md#PLD_BTOUT)) or the parameter is disabled, yaw control falls back to the default mission behaviour.

::: warning
Yaw alignment depends on the [Vision Target Estimator](../advanced_features/vision_target_estimator.md), which is not in the default board configurations.
To use this feature you must [build a firmware that includes the module](../advanced_features/vision_target_estimator.md#building-the-module) and enable it at runtime with [VTE_EN](../advanced_config/parameter_reference.md#VTE_EN)=1 and [VTE_YAW_EN](../advanced_config/parameter_reference.md#VTE_YAW_EN)=1.
Without this, `vte_orientation` is never published and [PLD_YAW_EN](#PLD_YAW_EN) has no effect.
:::

### Precision Takeoff

The Vision Target Estimator can also keep the vehicle over the pad during a vertical takeoff.
Set [MIS_TKO_PREC](../advanced_config/parameter_reference.md#MIS_TKO_PREC)=1 and enable bit 2 of [VTE_TASK_MASK](../advanced_config/parameter_reference.md#VTE_TASK_MASK).
[MIS_TKO_PREC_DLY](../advanced_config/parameter_reference.md#MIS_TKO_PREC_DLY) sets how long after the takeoff ramp the setpoint may move onto the target, so the vehicle clears the pad first.
In static-target builds, bit 5 of [VTE_AID_MASK](../advanced_config/parameter_reference.md#VTE_AID_MASK) fuses home as the pad's absolute position during precision takeoff.
See [Precision Takeoff](../advanced_features/vision_target_estimator.md#precision-takeoff) for details.

## Initiating a Precision Landing

Precision landing can be used in missions, during the landing phase in _Return mode_, or by entering the _Precision Land_ mode.

### Mission Precision Landing {#mission}

Precision landing can be initiated as part of a [mission](../flying/missions.md) using [MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND) with `param2` set appropriately:

- `0`: Normal landing without using the target.
- `1`: [Opportunistic](#opportunistic-mode) precision landing.
- `2`: [Required](#required-mode) precision landing.

### Return Mode Precision Landing

Precision landing can be used in the [Return mode](../flight_modes_mc/return.md) landing phase.

This is enabled using the parameter [RTL_PLD_MD](../advanced_config/parameter_reference.md#RTL_PLD_MD), which takes the following values:

- `0`: Precision landing disabled (land as normal).
- `1`: [Opportunistic](#opportunistic-mode) precision landing.
- `2`: [Required](#required-mode) precision landing.

### Precision Landing Flight Mode

Precision landing can be enabled by switching to the _Precision Landing_ flight mode.

You can verify this using the [_QGroundControl_ MAVLink Console](../debug/mavlink_shell.md#qgroundcontrol-mavlink-console) to enter the following command:

```sh
commander mode auto:precland
```

::: info
When switching to the mode in this way, the precision landing is always "required"; there is no way to specify the type of landing.
:::

::: info
At time of writing is no _convenient_ way to directly invoke precision landing (other than commanding return mode):

- _QGroundControl_ does not provide it as a UI option.
- [MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND) only works in missions.
- [MAV_CMD_DO_SET_MODE](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_MODE) should work, but you will need to determine the appropriate base and custom modes used by PX4 to represent the precision landing mode.
  :::

<!-- AUTO-GENERATED: mode_requirements_rotary_wing_auto_precland -->

### Mode Requirements

The following requirements must be met to arm in this mode, or to switch to this mode when it is armed.

- [`mode_req_angular_velocity`](../flight_modes/mode_requirements.md#mode_req_angular_velocity) — Angular velocity
- [`mode_req_attitude`](../flight_modes/mode_requirements.md#mode_req_attitude) — Attitude/pose
- [`mode_req_local_alt`](../flight_modes/mode_requirements.md#mode_req_local_alt) — Local altitude relative to EKF2 origin ('0') position
- [`mode_req_local_position`](../flight_modes/mode_requirements.md#mode_req_local_position) — Position relative to EKF2 origin ('0') point
- [`mode_req_prevent_arming`](../flight_modes/mode_requirements.md#mode_req_prevent_arming) — Mode prevents arming

<!-- END AUTO-GENERATED: mode_requirements_rotary_wing_auto_precland -->

## Hardware Setup

### IR Sensor/Beacon Setup

The IR sensor/landing beacon solution requires an [IR-LOCK Sensor](https://irlock.com/products/ir-lock-sensor-precision-landing-kit) and downward facing [distance sensor](../sensor/rangefinders.md) connected to the flight controller, and an IR beacon as a target (e.g. [IR-LOCK MarkOne](https://irlock.com/collections/ir-markers)).
This enables landing with a precision of roughly 10 cm (GPS precision, by contrast, may be as large as several meters).

Install the IR-LOCK sensor by following the [official guide](https://irlock.readme.io/docs/getting-started).
Ensure that the sensor's x axis is aligned with the vehicle's y axis and the sensor's y axis aligned with the vehicle's -x direction (this is the case if the camera is pitched down 90 degrees from facing forward).

Install a [range/distance sensor](../sensor/rangefinders.md) (the _LidarLite v3_ has been found to work well).

::: info
Many infrared based range sensors do not perform well in the presence of the IR-LOCK beacon.
Refer to the IR-LOCK guide for other compatible sensors.
:::

## Offboard Positioning

The offboard solution requires a positioning system that implements the MAVLink [Landing Target Protocol](https://mavlink.io/en/services/landing_target.html).
This can use any positioning mechanism to determine the landing target, for example computer vision and a visual marker.

The system must publish the coordinates of the target in the [LANDING_TARGET](https://mavlink.io/en/messages/common.html#LANDING_TARGET) message.
Note that PX4 _requires_ `LANDING_TARGET.frame` to be [MAV_FRAME_LOCAL_NED](https://mavlink.io/en/messages/common.html#MAV_FRAME_LOCAL_NED) and only populates the fields `x`, `y`, and `z`.
The origin of the local NED frame [0,0] is the home position (you can map this home position to global coordinates using [GPS_GLOBAL_ORIGIN](https://mavlink.io/en/messages/common.html#GPS_GLOBAL_ORIGIN)).

PX4 does not explicitly require a [distance sensor](../sensor/rangefinders.md) or other sensors, but will perform better if it can more precisely determine its own position.

## Firmware Configuration

Precision landing requires the modules `irlock` and `landing_target_estimator`.
These are included in PX4 firmware by default, for most flight controllers.

They are not included by default on FMUv2-based controllers.
On these, and other boards where they are not included, you can add them by setting the following keys to 'y' in the relevant configuration file for your flight controller (e.g. as done here for FMUv5: [PX4-Autopilot/boards/px4/fmu-v5/default.px4board](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/default.px4board)):

```
CONFIG_DRIVERS_IRLOCK=y
CONFIG_MODULES_LANDING_TARGET_ESTIMATOR=y
```

## PX4 Configuration (Parameters)

The IR-Lock sensor is disabled by default.
Enable it by setting [SENS_EN_IRLOCK](../advanced_config/parameter_reference.md#SENS_EN_IRLOCK) to `1` (true).

[LTEST_MODE](../advanced_config/parameter_reference.md#LTEST_MODE) determines if the target is assumed to be stationary or moving.
If `LTEST_MODE` is set to moving (e.g. it is installed on a vehicle on which the multicopter is to land), target measurements are only used to generate position setpoints in the precision landing controller.
If `LTEST_MODE` is set to stationary, the target measurements are also used by the vehicle position estimator (EKF2 or LPE).

Other relevant parameters are listed in the parameter reference under [Landing_target estimator](../advanced_config/parameter_reference.md#landing-target-estimator) and [Precision land](../advanced_config/parameter_reference.md#precision-land) parameters.
Some of the most useful ones are listed below.

| Parameter                                                                                                   | Description                                                                                                            |
| ----------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| <a id="SENS_EN_IRLOCK"></a>[SENS_EN_IRLOCK](../advanced_config/parameter_reference.md#SENS_EN_IRLOCK)       | IR-LOCK Sensor (external I2C). Disable: `0` (default): Enable: `1`).                                                   |
| <a id="LTEST_MODE"></a>[LTEST_MODE](../advanced_config/parameter_reference.md#LTEST_MODE)                   | Landing target is moving (`0`) or stationary (`1`). Default is moving.                                                 |
| <a id="PLD_HACC_RAD"></a>[PLD_HACC_RAD](../advanced_config/parameter_reference.md#PLD_HACC_RAD)             | Horizontal acceptance radius, within which the vehicle will start descending. Default is 0.2m.                         |
| <a id="PLD_DRIFT_RAD"></a>[PLD_DRIFT_RAD](../advanced_config/parameter_reference.md#PLD_DRIFT_RAD)          | Horizontal drift radius, beyond which the vehicle stops descending and returns to the horizontal approach. Default is `0` (disabled). |
| <a id="PLD_MOVING_T_MIN"></a>[PLD_MOVING_T_MIN](../advanced_config/parameter_reference.md#PLD_MOVING_T_MIN) | Minimum moving-target prediction time for the precision landing setpoint.                                              |
| <a id="PLD_MOVING_T_MAX"></a>[PLD_MOVING_T_MAX](../advanced_config/parameter_reference.md#PLD_MOVING_T_MAX) | Maximum moving-target prediction time for the precision landing setpoint.                                              |
| <a id="PLD_BTOUT"></a>[PLD_BTOUT](../advanced_config/parameter_reference.md#PLD_BTOUT)                      | Landing Target Timeout, after which the target is assumed lost. Default is 5 seconds.                                  |
| <a id="PLD_FAPPR_ALT"></a>[PLD_FAPPR_ALT](../advanced_config/parameter_reference.md#PLD_FAPPR_ALT)          | Final approach altitude, above the target. Default is 0.1 metres.                          |
| <a id="PLD_SRCH_ALT"></a>[PLD_SRCH_ALT](../advanced_config/parameter_reference.md#PLD_SRCH_ALT)             | Search altitude, above the [ground](#ground-height). Below it the vehicle searches for the target, or centres over it when it is visible. Default is 10 metres. |
| <a id="PLD_SRCH_TOUT"></a>[PLD_SRCH_TOUT](../advanced_config/parameter_reference.md#PLD_SRCH_TOUT)          | Search timeout, after which the vehicle lands without the target. `0` disables the search. Default is 10 seconds.                     |
| <a id="PLD_MAX_SRCH"></a>[PLD_MAX_SRCH](../advanced_config/parameter_reference.md#PLD_MAX_SRCH)             | Maximum number of times the vehicle searches again after losing the target.                                                           |
| <a id="MPC_LAND_GND_SRC"></a>[MPC_LAND_GND_SRC](../advanced_config/parameter_reference.md#MPC_LAND_GND_SRC) | Sources of the [ground height](#ground-height) for the search altitude. Default is `25` (distance sensor, home, EKF origin).          |
| <a id="PLD_YAW_EN"></a>[PLD_YAW_EN](../advanced_config/parameter_reference.md#PLD_YAW_EN)                   | Enable yaw alignment during precision landing when target orientation is available.                                    |
| <a id="RTL_PLD_MD"></a>[RTL_PLD_MD](../advanced_config/parameter_reference.md#RTL_PLD_MD)                   | Return precision land mode. `0`: disabled, `1`: [Opportunistic](#opportunistic-mode), `2`: [Required](#required-mode). |

### IR Beacon Scaling

Measurement scaling may be necessary due to lens distortions of the IR-LOCK sensor.

[LTEST_SCALE_X](../advanced_config/parameter_reference.md#LTEST_SCALE_X) and [LTEST_SCALE_Y](../advanced_config/parameter_reference.md#LTEST_SCALE_Y) can be used to scale beacon measurements before they are used to estimate the beacon's position and velocity relative to the vehicle.
Note that `LTEST_SCALE_X` and `LTEST_SCALE_Y` are considered in the sensor frame, not the vehicle frame.

To calibrate these scale parameters, set `LTEST_MODE` to moving, fly your multicopter above the beacon and perform forward-backward and left-right motions with the vehicle, while [logging](../dev_log/logging.md#configuration) `landing_target_pose` and `vehicle_local_position`.
Then, compare `landing_target_pose.vx_rel` and `landing_target_pose.vy_rel` to `vehicle_local_position.vx` and `vehicle_local_position.vy`, respectively (both measurements are in NED frame).
If the estimated beacon velocities are consistently smaller or larger than the vehicle velocities, adjust the scale parameters to compensate.

If you observe slow sideways oscillations of the vehicle while doing a precision landing with `LTEST_MODE` set to stationary, the beacon measurements are likely scaled too high and you should reduce the scale parameter in the relevant direction.

## Simulation

Precision landing with the IR-LOCK sensor and beacon can be simulated in [Gazebo Classic](../sim_gazebo_classic/index.md).

To start the simulation with the world that contains a IR-LOCK beacon and a vehicle with a range sensor and IR-LOCK camera, run:

```sh
make px4_sitl gazebo-classic_iris_irlock
```

You can change the location of the beacon either by moving it in the Gazebo Classic GUI or by changing its location in the [Gazebo world](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/main/worlds/iris_irlock.world#L42).

## Operating Principles

### Landing Target Estimator

The `landing_target_estimator` takes measurements from the `irlock` driver as well as the estimated terrain height to estimate the beacon's position relative to the vehicle.

The measurements in `irlock_report` contain the tangent of the angles from the image center to the beacon.
In other words, the measurements are the x and y components of the vector pointing towards the beacon, where the z component has length "1".
This means that scaling the measurement by the distance from the camera to the beacon results in the vector from the camera to the beacon.
This relative position is then rotated into the north-aligned, level body frame using the vehicle's attitude estimate.
Both x and y components of the relative position measurement are filtered in separate Kalman Filters, which act as simple low-pass filters that also produce a velocity estimate and allow for outlier rejection.

The `landing_target_estimator` publishes the estimated relative position and velocity whenever a new `irlock_report` is fused into the estimate.
Nothing is published if the beacon is not seen or beacon measurements are rejected.
The landing target estimate is published in the `landing_target_pose` uORB message.

### Enhanced Vehicle Position Estimation

If the target is specified to be stationary using the parameter `LTEST_MODE`, the vehicle's position/velocity estimate can be improved with the help of the target measurements.
This is done by fusing the target's velocity as a measurement of the negative velocity of the vehicle.

### Landing Phases Flow Diagram

This image shows the [landing phases](#landing-phases) as a flow diagram.

![Flow diagram of the precision landing phases: start, descent without target and search while the target is not visible; horizontal approach once the target is visible below the search altitude, then descent over target; a lost target returns to the descent without target while searches are left, otherwise to fallback; then final approach and landed](../../assets/precision_land/precland_flow_diagram.jpg)
