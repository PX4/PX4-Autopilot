# Switching State Estimators

This page shows you which state estimators are available and how you can switch between them.

:::tip
EKF2 is the default and should be used unless you have a reason not to (in particular on vehicles with a GNSS/GPS).
The Q-Estimator can be used if you don't have GPS, and is commonly used in [multicopter racers](../config_mc/racer_setup.md).
:::

## Available Estimators

The available estimators are:

- **EKF2 attitude, position and wind states estimator** (_recommended_) - An extended Kalman filter estimating attitude, 3D position / velocity and wind states.
- **LPE position estimator** (_deprecated_) - An extended Kalman filter for 3D position and velocity states.

  :::warning
  LPE is deprecated.
  It works (at time of writing, in PX4 v1.14) but is no longer supported or maintained.
  :::

- **Q attitude estimator** - A very simple, quaternion based complementary filter for attitude.
  It does not require a GPS, magnetometer, or barometer.
  <!-- Q estimator is supported (at time of writing in PX4 v1.14). Test added in PX4-Autopilot/pull/21922 -->

## How to Enable Different Estimators

<!-- Changed in https://github.com/PX4/PX4-Autopilot/pull/22567 after v1.14 -->

To enable a particular estimator enable its parameter and disable the others:

- [EKF2_EN](../advanced_config/parameter_reference.md#EKF2_EN) - EKF2 (default/recommended)
- [ATT_EN](../advanced_config/parameter_reference.md#ATT_EN) - Q Estimator (quaternion based attitude estimator)
- [LPE_EN](../advanced_config/parameter_reference.md#LPE_EN) - LPE (not supported for Fixed-wing)

::: warning
It is important to enable one, and only one, estimator.
If more than one is enabled, the first to publish the UOrb topics [vehicle_attitude](../msg_docs/VehicleAttitude.md) or [vehicle_local_position](../msg_docs/VehicleLocalPosition.md) is used.
If none are enabled then the topics are not published.
:::

::: info
LPE is not included in the default firmware of many boards, including FMU-v2, FMU-v5 and FMU-v6X.
LPE takes its attitude from the Q estimator, so to use it on such a board add both `CONFIG_MODULES_LOCAL_POSITION_ESTIMATOR=y` and `CONFIG_MODULES_ATTITUDE_ESTIMATOR_Q=y` to the board's `default.px4board` file, or enable them in [boardconfig](../hardware/porting_guide_config.md#px4-menuconfig-setup), and then [build and upload the firmware](../dev_setup/building_px4.md).
:::
