# 切换状态估计器

此页显示了可用的状态估计器以及如何在它们之间切换。

:::tip
EKF2 is the default and should be used unless you have a reason not to (in particular on vehicles with a GNSS/GPS).
The Q-Estimator can be used if you don't have GPS, and is commonly used in [multicopter racers](../config_mc/racer_setup.md).
:::

## 可用的估计器

可用的估计器如下：

- **EKF2 attitude, position and wind states estimator** (_recommended_) - An extended Kalman filter estimating attitude, 3D position / velocity and wind states.

- **LPE position estimator** (_deprecated_) - An extended Kalman filter for 3D position and velocity states.

  :::warning
  LPE is deprecated.
  It is still included in PX4 but is no longer supported or maintained.

:::

- **Q attitude estimator** - A very simple, quaternion based complementary filter for attitude.
  它不需要 GPS、磁力计或气压计。
  <!-- Q estimator is supported (at time of writing in PX4 v1.14). Test added in PX4-Autopilot/pull/21922 -->

## 如何启用不同的估计器

<!-- Changed in https://github.com/PX4/PX4-Autopilot/pull/22567 after v1.14 -->

要启用特定的估算器，请启用其参数并禁用其他参数：

- [EKF2_EN](../advanced_config/parameter_reference.md#EKF2_EN) - EKF2 (default/recommended)
- [ATT_EN](../advanced_config/parameter_reference.md#ATT_EN) - Q Estimator (quaternion based attitude estimator)
- [LPE_EN](../advanced_config/parameter_reference.md#LPE_EN) - LPE (not supported for Fixed-wing).
  LPE takes its attitude from the Q estimator, so also set `ATT_EN` to 1.

:::warning
It is important to enable only one estimator, or LPE together with the Q estimator.
If more than one is enabled, the first to publish the UOrb topics [vehicle_attitude](../msg_docs/VehicleAttitude.md) or [vehicle_local_position](../msg_docs/VehicleLocalPosition.md) is used.
如果没有启用，主题将不发布。
:::

:::info
Many boards don't include the Q estimator or LPE in their default firmware, including FMU-v2 and FMU-v6X (FMU-v5 includes the Q estimator but not LPE).
To use them on such a board, add `CONFIG_MODULES_ATTITUDE_ESTIMATOR_Q=y` (and `CONFIG_MODULES_LOCAL_POSITION_ESTIMATOR=y` for LPE) to the board's `default.px4board` file, or enable them in [boardconfig](../hardware/porting_guide_config.md#px4-menuconfig-setup), and then [build and upload the firmware](../dev_setup/building_px4.md).
On FMU-v2 you may also need to disable other modules, such as `CONFIG_MODULES_EKF2`, to fit the firmware into 1MB flash.
:::
