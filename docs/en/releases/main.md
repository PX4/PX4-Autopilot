---
latestVersion: banner
---

# PX4-Autopilot Main Release Notes

<Badge type="danger" text="Alpha" />

This contains changes to the PX4 `main` branch that are not included in the next release ([PX4 v1.18](../releases/1.18.md)).

::: warning
These notes cover changes on `main` since PX4 v1.18, the current stable release.
Update them with features that are going to be in `main` (PX4 v2.0 or later).
:::

## Read Before Upgrading

Please continue reading for [upgrade instructions](#upgrade-guide).

## Major Changes

- **[Motor failure recovery for hexarotors](../config/motor_failure_recovery.md).** On a detected single motor failure the control allocator removes the failed motor and, on a hexarotor, additionally stops ([CA_FAILURE_MODE](../advanced_config/parameter_reference.md#CA_FAILURE_MODE) = `1`) or reverses (`2`) the motor opposite it, recovering the yaw authority that is otherwise lost. Reversing keeps the opposite motor in the allocation and needs a reverse-capable ESC; the reverse thrust the allocator expects from a forward propeller is set with [CA_REV_THR_FRAC](../advanced_config/parameter_reference.md#CA_REV_THR_FRAC) (default `0.4`). Disabled by default. ([PX4-Autopilot#28078](https://github.com/PX4/PX4-Autopilot/pull/28078))

## Upgrade Guide

- `COM_ARM_TRAFF` has been replaced by `COM_TRAFF_AVOID`. The old value 3 ("enforce for mission modes only") is migrated to `COM_TRAFF_AVOID=2`, which blocks arming in all modes, not just mission modes. If you relied on being able to arm manually with traffic detected, set `COM_TRAFF_AVOID=1` (warning only) instead.
- `PCA9685_SCHD_HZ` has been removed. `PCA9685_PWM_FREQ` now sets both the PWM frequency of the PCA9685 and the rate at which values are pushed to it; if you had `PCA9685_SCHD_HZ` set to a non-default value, set `PCA9685_PWM_FREQ` to it after upgrading. Frequencies above 400Hz (previously only usable in duty-cycle mode) are no longer supported.
- The Kconfig options `CONFIG_PCA9685_USE_EXTERNAL_CRYSTAL`, `CONFIG_PCA9685_EXTERNAL_CRYSTAL_FREQ` and `CONFIG_PCA9685_INTERNAL_CRYSTAL_FREQ` have been removed. Set the clock with the `PCA9685_EXT_CLK` and `PCA9685_CLK_FREQ` parameters instead.
  ([PX4-Autopilot#29093](https://github.com/PX4/PX4-Autopilot/pull/29093))
- **The default of `SENS_TFMINI_HW` has changed from `1` to `5`.** Value `5` selects the TFmini-S with its datasheet minimum of 0.1m; value `1` now selects the discontinued TFmini only. If you run a discontinued TFmini, set [SENS_TFMINI_HW](../advanced_config/parameter_reference.md#SENS_TFMINI_HW) to `1` after upgrading.
- **Flight controller firmware no longer embeds CAN node firmware.** The `px4_fmu-v5_uavcanv0periph` build, which carried CUAV CAN GPS v1 firmware in its ROMFS so the flight controller could update the GPS over DroneCAN, and the `CONFIG_BOARD_UAVCAN_PERIPHERALS` board option behind it have been removed. Use the standard `px4_fmu-v5_default` firmware and update the GPS from the SD card with `cuav_can-gps-v1_default.uavcan.bin` from the release instead; see [DroneCAN Firmware Update](../dronecan/index.md#firmware-update). ([PX4-Autopilot#28870](https://github.com/PX4/PX4-Autopilot/pull/28870))
- **`px4_sitl_default` builds the MAVLink `common.xml` dialect.**
  The v1.18 release notes said this changed in [PX4-Autopilot#25834](https://github.com/PX4/PX4-Autopilot/pull/25834), but SITL still built `development.xml`.
  Use `px4_sitl_mavlink-dev` for `development.xml` messages, such as the `TARGET_RELATIVE` and `TARGET_ABSOLUTE` input of the [vision target estimator](../advanced_features/vision_target_estimator.md), and the `ESC_EEPROM`, `GNSS_INTEGRITY` and `ESTIMATOR_SENSOR_FUSION_STATUS` streams.
- **jMAVSim has been removed.** `make px4_sitl jmavsim` and the `10017_jmavsim_iris` airframe (`SYS_AUTOSTART=10017`) no longer exist, and the setup scripts no longer install Java or `ant`. Use [SIH](../sim_sih/index.md) with the [Hawkeye](../sim_hawkeye/index.md) visualizer instead (`make px4_sitl_sih sihsim_quadx`), or [Gazebo](../sim_gazebo_gz/index.md).
- **The gyro FFT SNR is now 3 dB lower for the same peak.**
  It was computed against the bin count of the full mirrored spectrum while averaging only half of it.
  The [IMU_GYRO_FFT_SNR](../advanced_config/parameter_reference.md#IMU_GYRO_FFT_SNR) default changed from `10` to `7`, so the default detection is unchanged.
  If you set `IMU_GYRO_FFT_SNR` yourself, lower it by 3.
  The `peak_snr` fields of `sensor_gyro_fft` read 3 lower than in earlier logs.
- **Re-check motor failure handling on hexarotors.** [CA_FAILURE_MODE](../advanced_config/parameter_reference.md#CA_FAILURE_MODE) = `1` now also stops the motor opposite the failed one on a hexarotor (previously only the failed motor was removed from the allocation). Other airframes are unaffected, and `CA_FAILURE_MODE=0` (the default) is unchanged. See [Motor Failure Recovery](../config/motor_failure_recovery.md). ([PX4-Autopilot#28078](https://github.com/PX4/PX4-Autopilot/pull/28078))
- **Dual-antenna GNSS heading must be reconfigured.** `GPS_YAW_OFFSET`, `SEP_YAW_OFFS`, `SEP_PITCH_OFFS` and `EKF2_GPS_YAW_OFF` are removed, including on DroneCAN GNSS nodes, and are not migrated: GNSS yaw is not used until [SENS_GNSSn_HDG](../advanced_config/parameter_reference.md#SENS_GNSS0_HDG) is set on the autopilot for the receiver reporting the heading. Until then, a warning names what is missing: `SENS_GNSSn_HDG` or the antenna positions. The baseline comes from the antenna positions (`SENS_GNSSn_OFFX/Y/Z` of both receivers for a moving base, plus `SENS_GNSSn_AUXX/Y/Z` for the second antenna of a dual-antenna receiver), and headings whose reported baseline is more than 20% off it are rejected. See [GPS as Yaw/Heading Source](../gps_compass/rtk_gps.md#configuring-gps-as-yaw-heading-source). A DroneCAN node running older firmware still subtracts its own `GPS_YAW_OFFSET`; set that to 0. Heading is taken only from `sensor_gnss_relative` (u-blox, Unicore UM982, Septentrio, DroneCAN `RelPosHeading`): the Trimble MB-Two, Femtomes, NMEA `HDT`, SBG and MicroStrain headings and the heading in DroneCAN `Fix2` are no longer used, and the `heading`, `heading_offset` and `heading_accuracy` fields of `sensor_gps` are removed. ([PX4-Autopilot#27102](https://github.com/PX4/PX4-Autopilot/pull/27102))
- **GNSS topics, messages and parameters are renamed.**
  The per-receiver topic `sensor_gps` is now `sensor_gnss` ([SensorGnss](../msg_docs/SensorGnss.md)).
  `vehicle_gps_position` is now `vehicle_gnss` ([VehicleGnss](../msg_docs/VehicleGnss.md)), which nests the selected receiver's sample as `receiver` (for example `vehicle_gnss.receiver.latitude`) and adds the corrected `timestamp_sample` and `antenna_offset`.
  Renamed fields: `latitude_deg` → `latitude`, `longitude_deg` → `longitude`, `altitude_msl_m` → `altitude_msl`, `altitude_ellipsoid_m` → `altitude_ellipsoid`, `s_variance_m_s` → `speed_accuracy`, `c_variance_rad` → `course_accuracy`, `noise_per_ms` → `noise`, `vel_m_s` → `ground_speed`, `vel_n_m_s`/`vel_e_m_s`/`vel_d_m_s` → `vel_north`/`vel_east`/`vel_down` and `cog_rad` → `course`; `antenna_offset_x/y/z` moved to `vehicle_gnss.antenna_offset`.
  ROS 2 applications must subscribe to `/fmu/out/vehicle_gnss` (`px4_msgs/msg/VehicleGnss`) instead of `/fmu/out/vehicle_gps_position` (`px4_msgs/msg/SensorGps`).
  Read the timestamps from the top level of `VehicleGnss`: only `timestamp` and `timestamp_sample` are converted to ROS time, while `receiver.timestamp` and `receiver.timestamp_sample` stay on the PX4 boot clock.
  `timestamp` is now when the sensors module published the sample; use `timestamp_sample` for the measurement time.
  `SENS_GPS_MASK`, `SENS_GPS_TAU`, `SENS_GPS_PRIME` and `SENS_GPSn_ID/OFFX/OFFY/OFFZ/DELAY` are now `SENS_GNSS_*` and `SENS_GNSSn_*` (the driver `GPS_*` parameters are unchanged).
  Saved parameters are migrated automatically, but loading a QGC parameter file with the old names does not restore them.
  The log analysis scripts in the tree read both the old and the new names.
  The uORB-over-Cyphal registers are renamed from `uorb.sensor_gps` to `uorb.sensor_gnss` (`uavcan.sub.uorb.sensor_gnss.0.id`, `uavcan.pub.uorb.sensor_gnss.0.id`); `UCAN1_UORB_GPS` and `UCAN1_UORB_GPS_P` are unchanged. ([PX4-Autopilot#24399](https://github.com/PX4/PX4-Autopilot/pull/24399))
- **The GNSS check parameters moved from EKF2 to the sensors module.**
  `EKF2_GPS_CHECK` is now [GNSS_CHECK](../advanced_config/parameter_reference.md#GNSS_CHECK), `EKF2_REQ_EPH`, `EKF2_REQ_EPV`, `EKF2_REQ_NSATS`, `EKF2_REQ_PDOP`, `EKF2_REQ_HDRIFT`, `EKF2_REQ_VDRIFT`, `EKF2_REQ_FIX` and `EKF2_REQ_SACC` are now `GNSS_REQ_*`, and `EKF2_REQ_GPS_H` is now [GNSS_REQ_TIME](../advanced_config/parameter_reference.md#GNSS_REQ_TIME).
  Saved parameters are migrated automatically, but loading a QGC parameter file with the old names does not restore them. ([PX4-Autopilot#28520](https://github.com/PX4/PX4-Autopilot/pull/28520), [PX4-Autopilot#28798](https://github.com/PX4/PX4-Autopilot/pull/28798))
- **`COM_FLTT_LOW_ACT` has been removed: distance-aware return is now set with [COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT).**
  A low remaining flight time is now always reported as a warning, and `COM_LOW_BAT_ACT` options `3` and `4` also engage Return mode ([distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe)).
  The new options `5` and `6` are the same as `3` and `4` without distance-aware return (they only warn).
  `COM_FLTT_LOW_ACT` is not migrated: if you use `COM_LOW_BAT_ACT` `3` or `4` and do not want distance-aware return, change it to `5` or `6`.
  Distance-aware return is not available together with `COM_LOW_BAT_ACT` `0` (Warning) or `2` (Land), and the warning can no longer be disabled (previously `COM_FLTT_LOW_ACT=0`). ([PX4-Autopilot#26955](https://github.com/PX4/PX4-Autopilot/pull/26955))
- **`DO_JUMP` can only loop back to a waypoint and its repeat count must fit.**
  A mission is now rejected unless each `DO_JUMP` targets an earlier item from which a waypoint (or takeoff, land or loiter item) is reached before any `DO_JUMP`, including the jump itself.
  This applies even if the repeat count is 0: a jump can no longer target itself, a later item or another jump, or loop over commands with no waypoint.
  A mission is also rejected if the repeat count is negative, above 65535 or not a number (it is no longer narrowed to a different count).
  Missions stored on the vehicle with such jumps must be edited and uploaded again.
- **`MAV_CMD_MISSION_START` is no longer supported.**
  The command is rejected with `MAV_RESULT_UNSUPPORTED` (it used to switch to [Mission mode](../flight_modes_mc/mission.md) and arm the vehicle).
  To start a mission, switch to Mission mode, optionally set the first item with `MAV_CMD_DO_SET_MISSION_CURRENT`, and arm with `MAV_CMD_COMPONENT_ARM_DISARM` (QGroundControl, MAVSDK and the PX4 ROS 2 Interface Library already do this).
  The `VEHICLE_CMD_MISSION_START` constant is removed from the `VehicleCommand` uORB message.
  pymavlink's `set_mode_auto()` sends this command: use `set_mode('MISSION')` instead.
  `MAV_CMD_DO_LAND_START` still switches to Mission mode at the landing sequence, and no longer arms the vehicle.
- **Multicopters stop waiting for a waypoint heading after a timeout.**
  [MIS_YAW_TMT](../advanced_config/parameter_reference.md#MIS_YAW_TMT) now defaults to `10` instead of `-1` and is counted from when the heading is commanded instead of from when the waypoint is reached.
  A multicopter that cannot reach a waypoint heading in time, in a mission or in Return mode, continues without it instead of hovering indefinitely.
  If a mission requires the heading, the mission fails and the vehicle returns.
  The meaning of parameter values changes:
  - Multicopters with `MIS_YAW_TMT` set above `0` used to skip all headings that the mission does not require. They now wait for them for up to `MIS_YAW_TMT`.
  - VTOL vehicles in multicopter mode now always skip headings that the mission does not require, even with `MIS_YAW_TMT` set to `-1`.
  - `MIS_YAW_TMT` set to `0` used to wait indefinitely, like `-1`. It now means not to wait.
  - Set `MIS_YAW_TMT` to `-1` to keep waiting indefinitely for headings that are awaited.

  See [Mission Mode > Waypoint Heading Timeout](../flight_modes_mc/mission.md#waypoint-heading-timeout).

- **Plans are transferred only with the integer mission messages.**
  PX4 requests and sends plan items with `MISSION_REQUEST_INT` and `MISSION_ITEM_INT` only, and no longer reports `MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT`.
  The deprecated `MISSION_REQUEST` is answered with `MISSION_ITEM_INT`, as the [MAVLink mission protocol](https://mavlink.io/en/services/mission.html) asks, and an upload that sends the deprecated `MISSION_ITEM` is rejected with `MAV_MISSION_UNSUPPORTED`.
  _QGroundControl_ and MAVSDK already use the integer messages.
  Scripts that upload with `MISSION_ITEM` (for example pymavlink's `mission_item_send()`) must send `MISSION_ITEM_INT`, with latitude and longitude in degrees × 10⁷.
- **The primary GNSS receiver defaults to Auto.**
  [SENS_GNSS_PRIME](../advanced_config/parameter_reference.md#SENS_GNSS_PRIME) now defaults to `-1` (Auto) instead of `0`, and saved values are not changed: with Auto the moving base of a moving base pair is the primary receiver, and without one, a receiver that passes the strict checks ([GNSS_REQ_EPH](../advanced_config/parameter_reference.md#GNSS_REQ_EPH) and the other `GNSS_REQ_*` parameters) is used, then one with an RTK fixed solution.
  To keep preferring the receiver on the main serial port, set `SENS_GNSS_PRIME` to `0`.
  In flight the primary receiver is now also left when it has failed the strict checks for 10s while the other receiver passed them. ([PX4-Autopilot#28798](https://github.com/PX4/PX4-Autopilot/pull/28798))
- **Re-check the motor failure trigger thresholds.**
  `MOTFAIL_OFF` and `MOTFAIL_TIME` are replaced by a separate band and trigger time per direction ([MOTFAIL_OVER](../advanced_config/parameter_reference.md#MOTFAIL_OVER)/[MOTFAIL_OVR_TIME](../advanced_config/parameter_reference.md#MOTFAIL_OVR_TIME) and [MOTFAIL_UNDER](../advanced_config/parameter_reference.md#MOTFAIL_UNDER)/[MOTFAIL_UND_TIME](../advanced_config/parameter_reference.md#MOTFAIL_UND_TIME)), and are not migrated: the new parameters start at their defaults. The check now compares a low-pass filtered current residual instead of the instantaneous value, so the thresholds are worth re-deriving: see [Motor Failure Detection > Upgrading from PX4 v1.18](../config/motor_failure_detection.md#upgrading-from-px4-v1-18). ([PX4-Autopilot#27917](https://github.com/PX4/PX4-Autopilot/pull/27917))
- **The failure detector attitude trigger checks the tilt error instead of roll and pitch separately.**
  [FD_TILT_ERROR](../advanced_config/parameter_reference.md#FD_TILT_ERROR) replaces `FD_FAIL_R` and `FD_FAIL_P` and is the maximum angle between the vehicle tilt and the attitude setpoint tilt, in any direction. [FD_TILT_ERROR_T](../advanced_config/parameter_reference.md#FD_TILT_ERROR_T) replaces `FD_FAIL_R_TTRI` and `FD_FAIL_P_TTRI` and is the time it has to be exceeded (default now 1 s instead of 0.3 s).
  The old values are not migrated because their meaning changed: the new parameters start at their defaults, except that a check disabled for both roll and pitch stays disabled.
  Without a recent attitude setpoint, for example on rovers, the tilt from level is checked instead.
  Vehicles may now fly at any tilt their attitude setpoint asks for, and a large tracking error triggers the check at any tilt.
  The check is paused for the first 5 s after a VTOL switches to multicopter mode without back-transition, i.e. a quad-chute or an aborted front transition, while the vehicle recovers from fixed-wing flight.
  Limits raised or disabled to allow large tilts, for example roll on fixed-wing vehicles, are no longer needed.
  The check is disabled with `FD_TILT_ERROR` set to -1.
  The `fd_roll` and `fd_pitch` fields of [FailureDetectorStatus](../msg_docs/FailureDetectorStatus.md) are replaced by `fd_tilt`.
- **The failsafe flag `geofence_breached` is renamed to `gf_emer_breach`.**
  The field of [FailsafeFlags](../msg_docs/FailsafeFlags.md) (`failsafe_flags`) now names the emergency geofence, next to the new `gf_cont_breach` flag of the contingency geofence.
  Both names are short because the message is at the logger's format limit.
  ROS 2 applications and log analysis that read `geofence_breached` must use the new name.
- **The `geofence_result` fields of the existing geofence are renamed.**
  `geofence_max_dist_triggered`, `geofence_max_alt_triggered`, `geofence_custom_fence_triggered` and `geofence_action` of [GeofenceResult](../msg_docs/GeofenceResult.md) are now `geofence_emer_max_dist_triggered`, `geofence_emer_max_alt_triggered`, `geofence_emer_custom_fence_triggered` and `geofence_emer_action`.
  They name the emergency geofence, next to the new `geofence_cont_*` fields of the contingency geofence.
  Log analysis that reads the old names must use the new ones.
- **Re-assign `UART 6` on boards where it is now `UART 7` or `UART 8`.**
  On the CORVON 743v1 and 743v2, MicoAir H743, H743-AIO, H743-Lite and H743-v2, Tustin Mach and X-MAV AP-H743v3, the port that QGroundControl listed as `UART 6` is the MCU's UART7 and is now listed as `UART 7`; on the ZenFC H743 it is UART8 and now listed as `UART 8`.
  Anything assigned to `UART 6` on these boards (for example [DSHOT_TEL_CFG](../advanced_config/parameter_reference.md#DSHOT_TEL_CFG), `MAV_n_CONFIG` or `GPS_n_CONFIG`) must be set to the new port after upgrading, and a non-default `SER_URT6_BAUD` must be set again as `SER_URT7_BAUD` or `SER_URT8_BAUD`.
  ([PX4-Autopilot#30290](https://github.com/PX4/PX4-Autopilot/pull/30290))
- **The IMU fault thresholds moved from the EKF2 selector to the sensors module, and now refer to the full sensor error.**
  `EKF2_SEL_IMU_RAT`, `EKF2_SEL_IMU_ANG`, `EKF2_SEL_IMU_ACC` and `EKF2_SEL_IMU_VEL` are renamed [SENS_IMU_INC_RAT](../advanced_config/parameter_reference.md#SENS_IMU_INC_RAT), [SENS_IMU_INC_ANG](../advanced_config/parameter_reference.md#SENS_IMU_INC_ANG), [SENS_IMU_INC_ACC](../advanced_config/parameter_reference.md#SENS_IMU_INC_ACC) and [SENS_IMU_INC_VEL](../advanced_config/parameter_reference.md#SENS_IMU_INC_VEL).
  They now compare each IMU with the mean of the other IMUs instead of the mean of all IMUs, so the same value detects the same sensor error whatever the number of IMUs.
  The defaults are multiplied by 1.5, which keeps the behaviour with three IMUs.
  Saved values are carried over to the new names but not rescaled: multiply a tuned value by 2 with two IMUs, 1.5 with three and 1.33 with four to keep the previous behaviour.
  Boards with constrained flash are built without the check and its parameters, unless their configuration enables `CONFIG_SENSORS_IMU_INCONSISTENCY_CHECK`.
- **The IMU fault status is logged in `sensors_status_imu`.**
  `gyro_health` and `accel_health` of [SensorsStatusImu](../msg_docs/SensorsStatusImu.md) replace its `gyro_healthy` and `accel_healthy` flags, and the `gyro_fault_detected` and `accel_fault_detected` flags of [EstimatorSelectorStatus](../msg_docs/EstimatorSelectorStatus.md).
  `gyro_accumulated_error_rad` and `accel_accumulated_error_m_s` replace `accumulated_gyro_error` and `accumulated_accel_error` of `EstimatorSelectorStatus`.
  Log analysis that reads the old fields must use the new ones.
- **Arming without a rally point is denied again when [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) is `5`.**
  PX4 v1.18 only warned.
  The new [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) sets the behaviour: `1` (the default) denies arming, `0` only warns as v1.18 did.
- **Return mode is not available with [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) `5` and no rally point.**
  A switch to Return is denied, and a failsafe with the Return action switches to Hold mode instead, centered around the current position.
  The same applies whenever Return cannot run, for example without a valid Home position or when an external Return mode reports that it cannot run.
  Without a rally point the check reports an error in flight whatever [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) says; the parameter only decides arming.
  `RTL_TYPE` 5 no longer requires a Home position; a rally point with an altitude relative to Home is skipped while Home is not set.
- **The airspeed [first principle check](../advanced_config/airspeed_validation.md#first-principle-check) has new limits that should be tuned per airframe.**
  It now checks the TECS integrators against [ASPD_FP_THR](../advanced_config/parameter_reference.md#ASPD_FP_THR) and [ASPD_FP_PTCH](../advanced_config/parameter_reference.md#ASPD_FP_PTCH).
  `ASPD_FP_T_WINDOW` has been removed. ([PX4-Autopilot#30314](https://github.com/PX4/PX4-Autopilot/pull/30314))
- **Battery checks have their own circuit breaker.**
  [CBRK_SUPPLY_CHK](../advanced_config/parameter_reference.md#CBRK_SUPPLY_CHK) now disables only the flight controller power supply checks, and the new [CBRK_BAT_CHK](../advanced_config/parameter_reference.md#CBRK_BAT_CHK) disables the battery warnings, arming checks and failsafes.
  `CBRK_SUPPLY_CHK` isn't copied to `CBRK_BAT_CHK`, so that the two can be set separately and vehicles that set it only to be able to arm get their battery failsafes back.
  If you set `CBRK_SUPPLY_CHK` to arm with a missing or faulty battery, set `CBRK_BAT_CHK` to `284953` instead.
  Flight controllers that can't sense their power supply now skip those checks, so they no longer set `CBRK_SUPPLY_CHK` by default.
  These flight controllers, and vehicles that set `CBRK_SUPPLY_CHK` themselves, now give battery warnings, trigger battery failsafes and refuse to arm while the battery cell count is unknown.
  Set [BAT1_N_CELLS](../advanced_config/parameter_reference.md#BAT1_N_CELLS) and check the [battery failsafe](../config/safety.md#battery-failsafes) settings before flying. ([PX4-Autopilot#30282](https://github.com/PX4/PX4-Autopilot/pull/30282))
- **Re-check the delay of MAVLink optical flow sensors.**
  `OPTICAL_FLOW_RAD` samples are now stamped with the sensor's `time_usec` instead of their arrival time if the sensor answers `TIMESYNC`.
  If you tuned [SENS_FLOW0_DELAY](../advanced_config/parameter_reference.md#SENS_FLOW0_DELAY) (previously `EKF2_OF_DELAY`) for such a sensor, subtract the transport latency.
  See [Optical Flow > Measurement Delay](../sensor/optical_flow.md#measurement-delay). ([PX4-Autopilot#30060](https://github.com/PX4/PX4-Autopilot/pull/30060))
- **Reconfigure AFBR-S50 rangefinder rate and range settings.**
  `SENS_AFBR_S_RATE`, `SENS_AFBR_L_RATE`, `SENS_AFBR_THRESH` and `SENS_AFBR_HYSTER` are removed with the distance-based range switching, and are not migrated.
  Rate and dual frequency mode are now set per module by [SENS_AFBR_PROF](../advanced_config/parameter_reference.md#SENS_AFBR_PROF), or explicitly with [SENS_AFBR_RATE](../advanced_config/parameter_reference.md#SENS_AFBR_RATE) and [SENS_AFBR_DFM](../advanced_config/parameter_reference.md#SENS_AFBR_DFM).
  ([PX4-Autopilot#28454](https://github.com/PX4/PX4-Autopilot/pull/28454))

## Other changes

- Fast mission Return modes ([RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 2 and 4) now skip `DO_JUMP` commands (loops) while following the mission path. ([PX4-Autopilot#26993: fix(navigator): goToNextPositionItem skip loops when required](https://github.com/PX4/PX4-Autopilot/pull/26993))
- A mission Return mode ([RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 1, 2, 3 or 4) now reads the current mission on the cycle that activates it, so a mission uploaded or changed right as Return starts is used for the return type, the geofence avoidance destination and the starting item. The fast variants also discard the item index they recorded from an earlier mission when a different one is current. ([PX4-Autopilot#28748](https://github.com/PX4/PX4-Autopilot/pull/28748))
- A `DO_JUMP` whose counter cannot be written to storage, for example on a failing SD card, is now skipped with a message to the operator. Previously the jump was taken again on every pass, repeating the same mission segment until a failsafe stopped the mission. ([PX4-Autopilot#28752](https://github.com/PX4/PX4-Autopilot/pull/28752))
- Return mode now stops in the cycle it is left, not one cycle later. Before, a precision landing selected right after Return was partly reset, and Return selected again after one cycle of Hold hovered in place instead of returning. ([PX4-Autopilot#29444](https://github.com/PX4/PX4-Autopilot/pull/29444))
- If Return selects the mission landing or Home and cannot allocate its mission executor, it now flies directly there and tells the pilot "Return: cannot follow the mission; flying directly". Before, Return did nothing. ([PX4-Autopilot#29444](https://github.com/PX4/PX4-Autopilot/pull/29444))
- Return no longer reports a stale VTOL landing approach in `rtl_status`, for example one found before an [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) change. With [MIS_TKO_LAND_REQ](../advanced_config/parameter_reference.md#MIS_TKO_LAND_REQ) = 5, a mission without a landing, uploaded or started in the air, can therefore now be rejected where it passed before. ([PX4-Autopilot#29444](https://github.com/PX4/PX4-Autopilot/pull/29444))
- With [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 5 and no rally point, Return now holds where it started, whatever [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) is, for every vehicle type.
  It used to land there when `RTL_LAND_DELAY` was not -1, which is not an approved landing spot for this return type.
  The pilot can take over.
  The battery failsafe lands the vehicle only if [COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT) is set to an action that lands; the default only warns.
- With [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 6, the check whether Home is within reach now includes the landing approach at Home for a VTOL in fixed-wing flight, as the Return and its remaining time estimate already did.
  Home can therefore drop out of reach at a different battery level than before.

### Hardware Support

- [Accton Godwit G-FH7](../flight_controller/accton-godwit_gfh7.md): compact STM32H753 flight controller with dual IMUs (ICM-42688-P, LSM6DSK320X), a DPS368 barometer, an IST8310 magnetometer, 8 bidirectional DShot outputs, and an analog OSD. ([PX4-Autopilot#28817](https://github.com/PX4/PX4-Autopilot/pull/28817))
- [Agam MegH7](../flight_controller/agam_megh7.md): STM32H743 flight controller in a 30.5 x 30.5 mm format (ICM-45686 IMU, BMP390 barometer, AT7456E analog OSD, CAN, 8 DShot outputs). ([PX4-Autopilot#28757](https://github.com/PX4/PX4-Autopilot/pull/28757))
- [AIFoundry Erbium](../flight_controller/aifoundry_erbium.md): new experimental target for the AIFoundry Erbium RISC-V (ET-Minion) chip, which runs the SIH quadcopter on the `erbium_emu` emulator until silicon is available. ([PX4-Autopilot#29094](https://github.com/PX4/PX4-Autopilot/pull/29094))
- [ARK Electronics ARKV6X](../flight_controller/ark_v6x.md): support for the ARKV6X Pro, which has an ADIS16607 IMU, two LSM6DSV32X IMUs and an IIS2MDC magnetometer. ([PX4-Autopilot#30291](https://github.com/PX4/PX4-Autopilot/pull/30291))
- [CyberCraft CyberX-v10](../flight_controller/cyberx_v10.md): STM32H743 autopilot with PX4IO, triple IMUs (ICM-20689, BMI088, ICM-42688-P), dual barometers (BMP581, ICP-20100), an IST8310 magnetometer, and 100 Mbps Ethernet. ([PX4-Autopilot#28797](https://github.com/PX4/PX4-Autopilot/pull/28797))
- [DroneCAN](../dronecan/index.md#can-fd) can run a CAN port as CAN FD on boards built with `CONFIG_UAVCAN_CANFD` (ARK FPV, ARK FMU-v6X, ARK FMU-v6XRT): set [UAVCAN_FD_RATE1](../advanced_config/parameter_reference.md#UAVCAN_FD_RATE1) or `UAVCAN_FD_RATE2` to the data rate. ESC commands go out as CAN FD frames. PX4 answers each request as classic CAN or CAN FD, whichever the request used. ([PX4-Autopilot#30160](https://github.com/PX4/PX4-Autopilot/pull/30160), [PX4-Autopilot#30161](https://github.com/PX4/PX4-Autopilot/pull/30161), [PX4-Autopilot#30162](https://github.com/PX4/PX4-Autopilot/pull/30162), [PX4-Autopilot#30184](https://github.com/PX4/PX4-Autopilot/pull/30184), [PX4-Autopilot#30251](https://github.com/PX4/PX4-Autopilot/pull/30251))
- [DroneCAN ESCs](../dronecan/escs.md) no longer need to set `UAVCAN_PUB_ARM` as `ArmingStatus` is published automatically whenever `UAVCAN_ENABLE` is `3` (ESC output enabled). ([PX4-Autopilot#28364](https://github.com/PX4/PX4-Autopilot/pull/28364))
- [DroneCAN ESC](../dronecan/escs.md) channels assigned a non-motor function (e.g. _Peripheral via Actuator Set_) can be driven bidirectionally via `UAVCAN_EC_SIGNED` (signed RawCommand, 0 = neutral). Motors continue to use `CA_R_REV`. ([PX4-Autopilot#26903](https://github.com/PX4/PX4-Autopilot/pull/26903))
- [DroneCAN](../dronecan/index.md) batteries that set the charging flag in `BatteryInfo` now report a charging state (shown in MAVLink `BATTERY_STATUS.charge_state`) as long as the pack has no low, critical or emergency warning. Charging does not count as a battery warning, so it does not affect the [battery level failsafe](../config/safety.md#battery-level-failsafe) or the arming checks. ([PX4-Autopilot#28422](https://github.com/PX4/PX4-Autopilot/pull/28422), [PX4-Autopilot#29012](https://github.com/PX4/PX4-Autopilot/pull/29012))
- [Serial Passthrough](../uart/serial_passthrough.md): new reference [bridge application](../uart/serial_passthrough.md#bridge-application), `Tools/mavlink_serial_bridge.py`, exposes a flight controller serial port or ESC signal pin as a virtual serial port on a Linux/macOS host, so ESC configuration and GPS tools can connect to it over MAVLink.
  ([PX4-Autopilot#28782: feat(tools): add mavlink_serial_bridge.py reference bridge application](https://github.com/PX4/PX4-Autopilot/pull/28782))
- [Serial Port Mapping](../hardware/serial_port_mapping.md): boards can now map ports that are labelled by UART number rather than function to the generic names `URT1` to `URT9` (`CONFIG_BOARD_SERIAL_URT1` … `CONFIG_BOARD_SERIAL_URT9`), shown in QGroundControl as `UART 1` to `UART 9`. Previously only `URT6` was available. ([PX4-Autopilot#30139](https://github.com/PX4/PX4-Autopilot/pull/30139))
- [X-MAV AP-H743v3](../flight_controller/x-mav_ap-h743v3.md): new STM32H743 flight controller with dual IMUs (BMI088, ICM-45686), analog OSD and two CAN buses. ([PX4-Autopilot#28284](https://github.com/PX4/PX4-Autopilot/pull/28284))
- [Agam FloRange](../dronecan/agam_florange.md): new DroneCAN optical flow, distance sensor and IMU module (PAA3905, AFBR-S50LV85D, ICM-42688-P). ([PX4-Autopilot#28901](https://github.com/PX4/PX4-Autopilot/pull/28901))
- [ARK Electronics ARKV6X-RT](../flight_controller/ark_v6xrt.md): support for Rev 2.0, which has three ST LSM6DSV32X IMUs and the BMP390 on I2C3. ([PX4-Autopilot#30246](https://github.com/PX4/PX4-Autopilot/pull/30246))
- [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md): new FMUv6X-RT flight controller (NXP i.MX RT1176) with triple-redundant IMUs and 100BASE-T1 Ethernet. ([PX4-Autopilot#28285](https://github.com/PX4/PX4-Autopilot/pull/28285))
- [NewBeeDrone PixNova](../flight_controller/newbeedrone_pixnova.md): new FMUv6X-based flight controller (STM32H753) with PX4IO, three ICM-45686 IMUs, ICP-20100 and BMP388 barometers, a BMM150 magnetometer and 100Mbps Ethernet. ([PX4-Autopilot#26966](https://github.com/PX4/PX4-Autopilot/pull/26966))
- [Syro V6X](../flight_controller/syro_v6x.md): new FMUv6X-based flight controller (STM32H753) with two ICM-45686 IMUs, a BMI088 IMU, two BMP581 barometers and a BMM350 magnetometer. ([PX4-Autopilot#29784](https://github.com/PX4/PX4-Autopilot/pull/29784))
- [NXP MR-NavQ95](../flight_controller/nxp_mr_navq95.md): new i.MX 95 flight controller with PX4 on the Cortex-M7 core and Linux on the Cortex-A55 cores. ([PX4-Autopilot#29055](https://github.com/PX4/PX4-Autopilot/pull/29055))
- [Avian Automata 305AP](../flight_controller/avianautomata_305ap.md): new STM32H743 flight controller with two IMU slots, two CAN buses and eight DShot outputs. ([PX4-Autopilot#29689](https://github.com/PX4/PX4-Autopilot/pull/29689))
- [Droneer X6](../flight_controller/droneer_x6.md): Pixhawk FMUv6X-based flight controller (STM32H753) with triple ICM-45686 IMUs, dual ICP-20100 barometers, and an RM3100 compass. ([PX4-Autopilot#27745](https://github.com/PX4/PX4-Autopilot/pull/27745))
- [Tustin MACH](../flight_controller/tustin_mach.md): new STM32H743 flight controller with dual IMUs (BMI088, ICM-45686), eight bidirectional DShot outputs, CAN and an analogue OSD. The default firmware includes the MS4525DO differential pressure sensor driver. ([PX4-Autopilot#28234](https://github.com/PX4/PX4-Autopilot/pull/28234), [PX4-Autopilot#28881](https://github.com/PX4/PX4-Autopilot/pull/28881))

### Common

- The unit and functional test suite builds, links and runs on macOS (`make tests`), and `px4_poll()` timeouts on macOS wait for their full duration instead of returning at once. The blended GPS timestamp is accumulated in double and rounded once instead of truncating each weighted term. ([PX4-Autopilot#28516](https://github.com/PX4/PX4-Autopilot/pull/28516))
- The AlphaFilter library takes its sample interval and time constant in microseconds, and the float seconds overloads are removed, so a value in the wrong unit no longer compiles. Out-of-tree code that constructs the filter with seconds needs updating. ([PX4-Autopilot#28421](https://github.com/PX4/PX4-Autopilot/pull/28421))
- The dataman module now hands out 16-bit client IDs instead of 8-bit ones. Each switch between mission-based return types and each MAVLink instance started in flight used up IDs, and once 254 had been handed out, every new client failed its requests with "Max Dataman clients reached". ([PX4-Autopilot#28944](https://github.com/PX4/PX4-Autopilot/pull/28944))
- [GPIO Outputs](../config/actuators.md#gpio-outputs): individual FMU PWM outputs can now be used as plain digital (on/off) outputs, for example to switch a relay, LED or payload power rail. Select the outputs in the **GPIO Output** column of the PWM tab in QGroundControl ([PWM_MAIN_GPIO_EN](../advanced_config/parameter_reference.md#PWM_MAIN_GPIO_EN) / [PWM_AUX_GPIO_EN](../advanced_config/parameter_reference.md#PWM_AUX_GPIO_EN), reboot required); the pin is high if the output value is above the midpoint of its minimum and maximum. The outputs are driven by the new `gpio_out` driver (enable with `CONFIG_DRIVERS_GPIO_OUT=y`). DShot timer groups are not supported. The [PCA9685](../modules/modules_driver.md#pca9685-pwm-out) driver offers the same through [PCA9685_GPIO_EN](../advanced_config/parameter_reference.md#PCA9685_GPIO_EN), no reboot required. ([PX4-Autopilot#29409](https://github.com/PX4/PX4-Autopilot/pull/29409))

### Control

- [Gain compression](../features_mc/gain_compression.md) is now available on multicopters ([MC_GC_EN](../advanced_config/parameter_reference.md#MC_GC_EN)). When an oscillation is detected on the torque setpoint the rate loop gain is dynamically reduced instead of requiring a manual retune, and recovers to 1.0 once the oscillation stops. The lower bound is set with [MC_GC_GAIN_MIN](../advanced_config/parameter_reference.md#MC_GC_GAIN_MIN) (default `0.3`). Disabled by default.

### Safety

- [Geofence Aware Return mode](../flight_modes/return.md#geofence_awareness). ([PX4-Autopilot#27145: feat(navigator): Geofence Aware RTL](https://github.com/PX4/PX4-Autopilot/pull/27145), [PX4-Autopilot#28001: docs(navigator): [geofence] added some more warnings about limitations](https://github.com/PX4/PX4-Autopilot/pull/28001)).
- [Contingency geofence](../config/safety.md#contingency-geofence): a second boundary at a horizontal margin inside the geofence ([GF_CONT_H_MARGIN](../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN)), with its own action ([GF_CONT_ACTION](../advanced_config/parameter_reference.md#GF_CONT_ACTION)).
  A vehicle can for example hold at the contingency geofence, and only terminate if it still crosses the geofence.
  The names follow the SORA framework: messages about a breach or a refused target now call the existing geofence the emergency geofence.
  The margin applies to the maximum distance from Home and to the Geofence Plan.
  Outside the contingency geofence missions are rejected, arming is denied unless its action is None, and _Go to location_ targets are refused unless its action is None or Warning.
  Return mode plans its route with the margin added.
- [Flight termination](../advanced_config/flight_termination.md) can now be used instead of a Descent mode as a fallback failsafe mode, allowing safer landing for unpiloted vehicles that carry a parachute.
  See [Battery level failsafe](../config/safety.md#battery-level-failsafe) ([COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT)) and [Position Loss Failsafe Action](../config/safety.md#position-loss-failsafe-action) (new [COM_POS_FS_ACT](../advanced_config/parameter_reference.md#COM_POS_FS_ACT)). ([PX4-Autopilot#28064: feat(commander): add terminate options for critical battery and lost position failsafes](https://github.com/PX4/PX4-Autopilot/pull/28064)).
- [Failure injection](../debug/failure_injection.md) ( [SYS_FAILURE_EN](../advanced_config/parameter_reference.md#SYS_FAILURE_EN)) has been significantly extended. (PX4-Autopilot#27572, PX4-Autopilot#27832, PX4-Autopilot#27950)
  - Now applied on real hardware, not just simulators (injection hooks live in the shared sensor drivers).
  - Command handling is centralized behind a dedicated failure-injection manager module.
  - Multiple sensor instances can be failed simultaneously via a bitmask, and failures can be triggered from an RC switch.
  - Changed default behaviour of injected WRONG failure for Batteries, to publish a wrong level, and not stop publishing
- [Motor failure recovery](../config/motor_failure_recovery.md) for hexarotors: on a single motor failure the control allocator removes the failed motor and additionally stops ([CA_FAILURE_MODE](../advanced_config/parameter_reference.md#CA_FAILURE_MODE) = `1`) or reverses (`2`) the motor opposite it to recover the lost yaw authority. Mode `2` requires a reverse-capable ESC and models the reverse thrust of a forward propeller with the new [CA_REV_THR_FRAC](../advanced_config/parameter_reference.md#CA_REV_THR_FRAC) (default `0.4`). Reversible motor outputs on DroneCAN are now sent as signed `RawCommand` values (negative is reverse). ([PX4-Autopilot#28078](https://github.com/PX4/PX4-Autopilot/pull/28078))
- [Distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) (also known as "bingo fuel"): engaging Return mode when the remaining flight time is only just enough to return is now part of [COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT) `3` and `4` (the new options `5` and `6` opt out), instead of with the separate `COM_FLTT_LOW_ACT`. See the [Upgrade Guide](#upgrade-guide). ([PX4-Autopilot#26955](https://github.com/PX4/PX4-Autopilot/pull/26955))
- Added [Mission Return mode](../flight_modes/mission_return.md) to follow the mission path back to Home without changing the Return used by failsafes.
  Set [MIS_RTN_GOAL](../advanced_config/parameter_reference.md#MIS_RTN_GOAL) to `1` to allow the nearer mission landing.
- Added `RTL_TYPE=6` for battery-aware home priority return ([PX4-Autopilot#26968](https://github.com/PX4/PX4-Autopilot/pull/26968)).
  Returns to home if the estimated flight time to home is within the remaining battery time; otherwise returns to the closest rally point if it is closer than home.
  Falls back to the closest safe point (home or rally) if battery time remaining is unavailable.
  The [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) engages once neither home nor that rally point is within reach.
- [Secure boot](../advanced_config/bootloader_secure_boot.md#multi-part-signed-images) now supports applications that can boot securely from SD card or eMMC. ([PX4-Autopilot#28228](https://github.com/PX4/PX4-Autopilot/pull/28228))
- [Motor failure detection](../config/motor_failure_detection.md) now compares a low-pass filtered current residual against a separate trip band and trigger time for the undercurrent and overcurrent directions, instead of one symmetric band on the instantaneous current, and the current model gains an offset term. See [Upgrading from PX4 v1.18](../config/motor_failure_detection.md#upgrading-from-px4-v1-18). ([PX4-Autopilot#27711](https://github.com/PX4/PX4-Autopilot/pull/27711), [PX4-Autopilot#27917](https://github.com/PX4/PX4-Autopilot/pull/27917))
- For MC, arming check can detect [stuck motors](../config/safety.md#motor-not-spinning-after-arming) and disarm before takeoff. ([PX4-Autopilot#29436](https://github.com/PX4/PX4-Autopilot/pull/29436))
- A missing rally point with [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = `5` denies arming by default again.
  Set [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` to only warn, as PX4 v1.18 did.
  See the [Upgrade Guide](#upgrade-guide).
- Arming messages now say "vehicle", to distinguish vehicle arming from payload arming: for example, "Armed by RC switch" is now "Vehicle armed by RC switch", and "Arming denied: calibrating" is now "Vehicle arming denied: calibrating".
  See [Vehicle Arming vs Payload Arming](../advanced_config/prearm_arm_disarm.md#vehicle_vs_payload_arming). ([PX4-Autopilot#29868](https://github.com/PX4/PX4-Autopilot/pull/29868))

### Estimation

- EKF2 fuses dual-antenna GNSS heading from its own topic, `vehicle_gnss_heading`, at the heading's rate and measurement time instead of with each position sample. GNSS yaw fusion is gated on the heading itself (its baseline checks, and the spoofing and jamming state of the receiver providing it under [GNSS_CHECK](../advanced_config/parameter_reference.md#GNSS_CHECK), which stop it like position fusion), not on the position checks, and it keeps running when position and velocity fusion stop. `GPS_RAW_INT` and `GPS2_RAW` report the body-frame heading of the receiver that provides it. ([PX4-Autopilot#27102](https://github.com/PX4/PX4-Autopilot/pull/27102))
- When the local position estimate is lost in flight because of GNSS, commander now reports the reason as an event: either the receiver checks that failed, or that the receiver stopped sending data. The ground station and the log show the cause ahead of the "GNSS data fusion stopped" message. ([PX4-Autopilot#28873](https://github.com/PX4/PX4-Autopilot/pull/28873))

### Sensors

- Enable [u-blox Diagnostics with u-center](../gps_compass/u-center.md) while the vehicle's GPS runs as usual. ([PX4-Autopilot#28280](https://github.com/PX4/PX4-Autopilot/pull/28280)).
- [Benewake TFmini Plus](../sensor/tfmini.md) rangefinder support: select it with [SENS_TFMINI_HW](../advanced_config/parameter_reference.md#SENS_TFMINI_HW) = `4` (0.1–12m, 3.6° field of view). ([PX4-Autopilot#29575](https://github.com/PX4/PX4-Autopilot/pull/29575))
- [JRT PTGL-100 Laser Rangefinder](../sensor/ptgl100.md): new `ptgl100` UART rangefinder driver (included in the [Amovlab Flycore](../flight_controller/amovlab_flycore.md) firmware). ([PX4-Autopilot#29088](https://github.com/PX4/PX4-Autopilot/pull/29088))
- [Benewake TFmini-S](../sensor/tfmini.md) gets its own [SENS_TFMINI_HW](../advanced_config/parameter_reference.md#SENS_TFMINI_HW) value `5` (0.1–12m, 2° field of view), now the default: the shared value `1` applied the discontinued TFmini's 0.4m minimum to the TFmini-S, discarding its readings from 0.1m to 0.4m. Value `1` remains for the discontinued TFmini. See the [Upgrade Guide](#upgrade-guide). ([PX4-Autopilot#29976](https://github.com/PX4/PX4-Autopilot/pull/29976))

### Simulation

- jMAVSim has been removed in favour of [SIH](../sim_sih/index.md) with the [Hawkeye](../sim_hawkeye/index.md) visualizer. See the [Upgrade Guide](#upgrade-guide).
- SIH can simulate up to three IMUs, each with its own noise, to test IMU redundancy and failover: set [SIH_IMU_COUNT](../advanced_config/parameter_reference.md#SIH_IMU_COUNT) (default `1`). See [SIH > Multiple IMUs](../sim_sih/index.md#multiple-imus). ([PX4-Autopilot#30086](https://github.com/PX4/PX4-Autopilot/pull/30086))
- SIH can load the terrain elevation from a GeoTIFF file, set with the `PX4_SIH_TERRAIN` environment variable (rovers are not supported). The `terrain_alt` field of `vehicle_global_position_groundtruth` is now the terrain altitude, instead of the vehicle's height above its start position, also on flat ground. See [SIH > Terrain Elevation (DEM)](../sim_sih/index.md#terrain). ([PX4-Autopilot#29619](https://github.com/PX4/PX4-Autopilot/pull/29619))
- Gazebo: the GNSS failure injection commands (`failure gps off`, `stuck` and `wrong`) now apply to the NavSat data published by the gz bridge, consistent with the other simulator paths. ([PX4-Autopilot#28398](https://github.com/PX4/PX4-Autopilot/pull/28398))

### Debug & Logging

- [Offline motor failure replay](../debug/motor_failure_replay.md): a host tool that runs the real motor failure detector over a recorded `.ulg`, for calibrating and verifying the [motor failure detection](../config/motor_failure_detection.md) thresholds against a vehicle's own flights. ([PX4-Autopilot#27917](https://github.com/PX4/PX4-Autopilot/pull/27917))

### Ethernet

- TBD

### uXRCE-DDS / Zenoh / ROS 2

- (uXRCE-DDS): SITL multi vehicle automatic namespace prefix is now `uav_{px4_instance}` and it is aligned with the behaviour of `UXRCE_DDS_NS_IDX`. ([PX4-Autopilot#28338](https://github.com/PX4/PX4-Autopilot/pull/28338))
- (Zenoh): Vehicles can have their own ROS 2 [namespace](../middleware/zenoh.md#namespace), set with `zenoh start -n`, [ZENOH_NS_IDX](../advanced_config/parameter_reference.md#ZENOH_NS_IDX) or, in simulation, `PX4_ZENOH_NS`. SITL instances above 0 now use `uav_{px4_instance}`, as with uXRCE-DDS. ([PX4-Autopilot#30506](https://github.com/PX4/PX4-Autopilot/pull/30506))
- (uXRCE-DDS): RTK corrections can be published from ROS 2 on `/fmu/in/rtcm_corrections` ([RtcmData](../msg_docs/RtcmData.md)); see [Corrections from ROS 2](../advanced/rtk_gps.md#corrections-from-ros-2). ([PX4-Autopilot#29368](https://github.com/PX4/PX4-Autopilot/pull/29368))

### MAVLink

- [SYS_STATUS](https://mavlink.io/en/messages/common.html#SYS_STATUS) now reports ESC/motor health using the [MAV_SYS_STATUS_SENSOR_PROPULSION](https://mavlink.io/en/messages/common.html#MAV_SYS_STATUS_SENSOR_PROPULSION) bit, and the safety interlock using [MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS](https://mavlink.io/en/messages/common.html#MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS).
  `MOTOR_OUTPUTS` previously reported ESC/motor health: it is now enabled when safety is off (always, with the default [COM_SAFETY_MODE](../advanced_config/parameter_reference.md#COM_SAFETY_MODE) = `Always off`), and its health bit is always set.
  ([PX4-Autopilot#29192](https://github.com/PX4/PX4-Autopilot/pull/29192), [PX4-Autopilot#29721](https://github.com/PX4/PX4-Autopilot/pull/29721))
- [SYS_STATUS](https://mavlink.io/en/messages/common.html#SYS_STATUS) now sets the [MAV_SYS_STATUS_EXTENSION_USED](https://mavlink.io/en/messages/common.html#MAV_SYS_STATUS_EXTENSION_USED) flag in `onboard_control_sensors_present` when extended sensor fields are used.
- [TIME_ESTIMATE_TO_TARGET](https://mavlink.io/en/messages/common.html#TIME_ESTIMATE_TO_TARGET) reports `safe_return` as `-1` (landed or no estimate) when Return has no time estimate: before Home is set, on the ground unless Return would follow a mission landing, and with [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 2 or 4 and a valid mission.
  It used to send `0`, or an undefined value with `RTL_TYPE` 2 and 4.
- The number of [MAVLink instances](../peripherals/mavlink_peripherals.md#mavlink-instances) can now be set per board, and the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md) has five (`MAV_0_CONFIG` to `MAV_4_CONFIG`). ([PX4-Autopilot#29573](https://github.com/PX4/PX4-Autopilot/pull/29573))
- Camera commands in missions are now all sent to the camera component set in the mission item's target camera ID parameter, falling back to `MAV_COMP_ID_CAMERA` (100) if it is not set. `MAV_CMD_SET_CAMERA_ZOOM` can now be uploaded in missions. See [Camera Commands in Missions](../camera/mavlink_v2_camera.md#camera-commands-in-missions). ([PX4-Autopilot#28945](https://github.com/PX4/PX4-Autopilot/pull/28945))
- [MAV_CMD_EXTERNAL_WIND_ESTIMATE](https://mavlink.io/en/messages/common.html#MAV_CMD_EXTERNAL_WIND_ESTIMATE) is now ACKed once: `TEMPORARILY_REJECTED` when not landed (the estimate is only applied on the ground), and `DENIED` for a non-finite or negative speed, a direction outside 0–360°, or a negative accuracy.
  With multiple EKF instances, it and [MAV_CMD_EXTERNAL_POSITION_ESTIMATE](https://mavlink.io/en/messages/common.html#MAV_CMD_EXTERNAL_POSITION_ESTIMATE) are ACKed by the primary instance only.
  ([PX4-Autopilot#28638](https://github.com/PX4/PX4-Autopilot/pull/28638))
- MAVLink [work-in-progress definitions](../mavlink/index.md#work-in-progress-definitions) can only be used in builds that use the `development` dialect, such as the `mavlink-dev` variants. An unguarded use of a WIP message or enum entry from `common.xml` fails to build.
- The work-in-progress [LINK_NODE_STATUS](https://mavlink.io/en/messages/common.html#LINK_NODE_STATUS) stream has been removed, as the message is deprecated in MAVLink.
  ([PX4-Autopilot#28809](https://github.com/PX4/PX4-Autopilot/pull/28809))
- [MAV_CMD_DO_MOUNT_CONTROL_QUAT](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_MOUNT_CONTROL_QUAT) is now rejected with `MAV_RESULT_UNSUPPORTED` instead of being ignored with no response.
  PX4 has never implemented it: use [MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW) instead.
  ([PX4-Autopilot#28237](https://github.com/PX4/PX4-Autopilot/pull/28237))

### RC

- TBD

### Multi-Rotor

- The neural network controller (`mc_nn_control`) now maps its actions to motor commands over the real motor range, so action -1 idles a motor instead of stopping it and the top of the range no longer runs past full scale. The two RPM limits and the thrust coefficient (`MC_NN_MIN_RPM`, `MC_NN_MAX_RPM`, `MC_NN_THRST_COEF`) are now checked against each other, and the module has its first unit tests. ([PX4-Autopilot#28433](https://github.com/PX4/PX4-Autopilot/pull/28433))
- The neural network controller (`mc_nn_control`) now rejects at load a model whose input or output shape does not match what the controller expects, checks the position, attitude and angular velocity observations each cycle for validity, age and finiteness, and reports a fault on a bad observation or a non-finite output instead of stopping one motor. ([PX4-Autopilot#28504](https://github.com/PX4/PX4-Autopilot/pull/28504))
- The multicopter position controller now moves its stored fallback setpoint along with the current setpoint when the estimator resets its position, velocity or heading, so when the setpoint is unusable at the moment of a reset the controller no longer flies a fallback setpoint that is offset by the amount of the reset. ([PX4-Autopilot#28810](https://github.com/PX4/PX4-Autopilot/pull/28810))
- [Precision landing](../advanced_features/precland.md) started by a mission or Return now keeps the altitude of the land waypoint in its land setpoints, during the descent over the target and the fallback landing, like a normal landing. ([PX4-Autopilot#29921](https://github.com/PX4/PX4-Autopilot/pull/29921))
- A mission [precision landing](../advanced_features/precland.md) now always starts at the land waypoint. Before, when the vehicle was already within the acceptance radius ([NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD)) of the land waypoint, it started at the previous waypoint or, after the mission was resumed, at the current position. ([PX4-Autopilot#29921](https://github.com/PX4/PX4-Autopilot/pull/29921))
- Return along the mission in reverse no longer starts a precision landing when a negative [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) makes it loiter instead of landing. ([PX4-Autopilot#29921](https://github.com/PX4/PX4-Autopilot/pull/29921))
- [Follow Me](../flight_modes_mc/follow_me.md) no longer treats an [EKF2 instance switch](../advanced_config/tuning_the_ecl_ekf.md#running-multiple-ekf-instances) or a change of the local origin as a jump of the target while the mode is active. The vehicle holds its position until the next target position message and keeps its altitude instead of climbing or descending by the change in reference altitude. ([PX4-Autopilot#29029](https://github.com/PX4/PX4-Autopilot/pull/29029))
- Added smart mission rejoin for multicopters ([MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN), off by default): starting or resuming Mission in flight joins the uploaded route near the vehicle instead of flying back to the current mission item.
  If the vehicle cannot reach the route, it holds in Mission mode and retries.
  It needs firmware built with the mission route cache; SITL builds include it.
  See [Smart Mission Rejoin](../flight_modes_mc/mission.md#smart-mission-rejoin).
- Added `RTL_TYPE=7` for multicopters with the mission route cache.
  Return follows the uploaded route to the rally point with the shortest flight, or, without a usable rally point, to the mission landing or back to Home.
  In flight, pilot and failsafe requests start Return even if the previous route check failed.
  If Return cannot find a plan on entry or loses its plan later, it holds until it finds one.
  By default arming requires a supported vehicle, firmware with the cache and a usable route.
  Set [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` to only warn when arming.
  When the vehicle or firmware lacks support, an activated Return uses the `RTL_TYPE=0` destination rules.
  See [Route-Following Return](../flight_modes/return.md#rtl_type_7).

### VTOL

- After a [quad-chute](../config/safety.md#quad-chute-failsafe), Mission and VTOL Takeoff mode no longer command forward transitions and continue in multicopter mode. Before, a resumed mission commanded the next transition again, which also cleared the quad-chute, and with [COM_QC_ACT](../advanced_config/parameter_reference.md#COM_QC_ACT) set to Warning a quad-chute during a mission transition left the mission waiting at that item.
- A [quad-chute](../config/safety.md#quad-chute-failsafe) commanded with `MAV_CMD_DO_VTOL_TRANSITION` (`param2` = 1) now only switches to multicopter mode, as it is not caused by a failure. It no longer executes [COM_QC_ACT](../advanced_config/parameter_reference.md#COM_QC_ACT) or requires a reboot before the next arming.
- Standard VTOLs using pusher assist ([VT_FWD_THRUST_EN](../advanced_config/parameter_reference.md#VT_FWD_THRUST_EN)) now detect a pusher failure in multicopter mode, when the forward velocity stays well below its setpoint although the pusher assist throttle is above [VT_EF_THROT](../advanced_config/parameter_reference.md#VT_EF_THROT). A detected failure is handled as a [quad-chute](../config/safety.md#quad-chute-failsafe) that blocks front transitions until reboot. Setting [VT_EF_TIME](../advanced_config/parameter_reference.md#VT_EF_TIME) to 0 disables the detection and, in flight, allows front transitions again.
- [Tailsitters](../frames_vtol/tailsitter.md) and [tiltrotors](../frames_vtol/tiltrotor.md) now restart the front transition when fixed-wing flight is requested during a [back-transition](../config_vtol/vtol_back_transition_tuning.md), as standard VTOLs already do.
  Before, they switched to fixed-wing mode at once, even after the vehicle had slowed down or a tiltrotor had tilted its rotors back.
  A tiltrotor still switches at once while its rotors are tilted at least as far forward as [VT_TILT_TRANS](../advanced_config/parameter_reference.md#VT_TILT_TRANS). ([PX4-Autopilot#29608](https://github.com/PX4/PX4-Autopilot/pull/29608), [PX4-Autopilot#29609](https://github.com/PX4/PX4-Autopilot/pull/29609))
- Added smart mission rejoin for VTOL vehicles ([MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN), off by default), as on [multicopters](#multi-rotor) and [fixed-wings](#fixed-wing).
  The vehicle changes to the flight mode of the joined leg where it joins the route.
  See [Smart Mission Rejoin](../flight_modes_vtol/mission.md#smart-mission-rejoin).
- Added `RTL_TYPE=7` for VTOL vehicles with the mission route cache: as on [multicopters](#multi-rotor) and [fixed-wings](#fixed-wing), Return follows the uploaded route to a rally point, the mission landing or Home.
  The vehicle flies each leg in its planned flight mode and lands vertically at a rally point or Home.
  Both route-following Return and Mission Return can continue a front transition already in progress when joining a forward-flight leg.
  See [Route-Following Return](../concept/mission_route_planning.md#route-following-vtol).
- A VTOL in fixed-wing mode that flies away from the mission route turns around before it joins the route, with smart mission rejoin and `RTL_TYPE=7`.
  It turns on a circle that is checked against the geofence, or in hover if the circle does not fit or [MIS_UTURN_TYPE](../advanced_config/parameter_reference.md#MIS_UTURN_TYPE) is `1`.
  See [U-Turn](../concept/mission_route_planning.md#u-turn).

### Fixed-wing

- Added smart mission rejoin for fixed-wings ([MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN), off by default), as on [multicopters](#multi-rotor).
  A fixed-wing does not join inside its landing sequence: there it flies to the current mission item, as without the rejoin.
  See [Smart Mission Rejoin](../flight_modes_fw/mission.md#smart-mission-rejoin).
- Added `RTL_TYPE=7` for fixed-wings with the mission route cache: as on [multicopters](#multi-rotor), Return follows the uploaded route to a rally point, the mission landing or Home.
  A fixed-wing circles around a rally point or Home instead of stopping above it, and flies some extra route to avoid a U-turn ([MIS_FW_UTURN_PEN](../advanced_config/parameter_reference.md#MIS_FW_UTURN_PEN)).
  See [Route-Following Return](../concept/mission_route_planning.md#route-following-fixed-wing).
- A fixed-wing that flies away from the mission route turns around on a circle that is checked against the geofence before it joins the route, with smart mission rejoin and `RTL_TYPE=7`.
  See [U-Turn](../concept/mission_route_planning.md#u-turn).
- TECS underspeed protection now starts at the minimum airspeed ([FW_AIRSPD_MIN](../advanced_config/parameter_reference.md#FW_AIRSPD_MIN)) and is fully active at 90% of it, or halfway to [FW_AIRSPD_STALL](../advanced_config/parameter_reference.md#FW_AIRSPD_STALL) if that is higher. Previously it only started 15% of trim airspeed below the minimum airspeed. The roll angle is limited towards 20° (or [FW_R_LIM](../advanced_config/parameter_reference.md#FW_R_LIM) if lower) while undersped, and the altitude reference is reset to avoid a pitch-up on recovery. ([PX4-Autopilot#26859](https://github.com/PX4/PX4-Autopilot/pull/26859))
- Fixed-wing course control now maps the course setpoint to a heading using the [true airspeed](../config_fw/airspeed_scale_handling.md#airspeed-in-px4) setpoint, so the wind triangle against the estimated wind is also correct at altitude. Previously it used the equivalent airspeed setpoint, which at 3000m and 15m/s airspeed pointed the heading about 7° too far into a 10m/s crosswind and left the vehicle a few metres upwind of its track. ([PX4-Autopilot#29567](https://github.com/PX4/PX4-Autopilot/pull/29567))

### Rover

- Modes that rovers don't support, such as Position Slow, Takeoff, Orbit, Follow Me or Precision Land, are now marked as not supported: PX4 rejects them while armed and denies arming in them.
  If a rover still ends up in such a mode, it stops and PX4 logs a warning.
  Before, it kept driving with the last setpoints of the previous mode. ([PX4-Autopilot#30276](https://github.com/PX4/PX4-Autopilot/pull/30276))
- [External modes](../flight_modes_rover/index.md#external-modes) can switch between the [rover setpoint types](../ros2/px4_ros2_control_interface.md#rover-setpoints) while active.
  PX4 resets only the controllers that start or stop being used, and a controller that starts being used ignores setpoints left over from an earlier mode. ([PX4-Autopilot#30276](https://github.com/PX4/PX4-Autopilot/pull/30276))
- [Stabilized mode](../flight_modes_rover/manual.md#stabilized-mode) also holds the heading at rest on Ackermann and differential rovers, like on mecanum rovers.
  Ackermann rovers correct the heading once they drive. ([PX4-Autopilot#30382](https://github.com/PX4/PX4-Autopilot/pull/30382))
- The manual modes apply [MAN_DEADZONE](../advanced_config/parameter_reference.md#MAN_DEADZONE) to every stick, so Stabilized and Position mode also hold the heading with the turn stick slightly off center.
  `RO_YAW_STICK_DZ` is removed: set `MAN_DEADZONE` instead. ([PX4-Autopilot#30382](https://github.com/PX4/PX4-Autopilot/pull/30382))

### ROS 2

- `rover_throttle_setpoint` is now `surface_vehicle_thrust_setpoint` ([SurfaceVehicleThrustSetpoint](../msg_docs/SurfaceVehicleThrustSetpoint.md)), and `SetpointConfig.TYPE_ROVER_THROTTLE_*` is now `TYPE_SURFACE_VEHICLE_THRUST_*`.
  The `throttle_body_x/y` and `speed_body_x/y` fields of the thrust and speed setpoints are now `x` and `y`, and the PX4 ROS 2 Interface Library rover setpoint types are now `SurfaceVehicle*SetpointType`.
  ROS 2 applications must publish to `/fmu/in/surface_vehicle_thrust_setpoint` instead of `/fmu/in/rover_throttle_setpoint`. ([PX4-Autopilot#29777](https://github.com/PX4/PX4-Autopilot/pull/29777))
- PX4 now enforces the setpoint timeout that an [external mode](../ros2/px4_ros2_control_interface.md#failsafes-and-mode-requirements) sets with `timeout_ms` in [SetpointConfig](../msg_docs/SetpointConfig.md).
  If the active mode stops sending setpoints for longer than that while the vehicle is armed and not landed, PX4 handles it like an unresponsive mode and triggers a failsafe, or falls back to the internal mode if the external mode replaces one.
  The timeout could already be set in v1.18 but was not checked.
  A mode that sets one now has to set it back to `0`, which disables the check, before it goes quiet while it stays selected, for example after it completes. ([PX4-Autopilot#29799](https://github.com/PX4/PX4-Autopilot/pull/29799))
