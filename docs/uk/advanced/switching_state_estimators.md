# Перемикання оцінювачів стану

Ця сторінка показує вам доступні оцінювачі стану та як ви можете перемикатися між ними.

:::tip
EKF2 є типовим і повинен використовуватися, якщо немає причин не робити цього (особливо на транспортних засобах з GNSS/GPS).
Q-оцінювач може бути використаний, якщо у вас немає GPS, і це часто використовується у [multicopter racers](../config_mc/racer_setup.md).
:::

## Доступні оцінювачі

Доступні оцінювачі:

- **EKF2 оцінювач стану орієнтації, положення та вітру** (_рекомендовано_) - Розширений фільтр Кальмана, який оцінює орієнтацію, тривимірну позицію/швидкість та стан вітру.

- **LPE оцінювач положення** (_не рекомендовано_) - Розширений фільтр Кальмана для тривимірної позиції та швидкості.

  :::warning
  LPE є застарілим.
  It is still included in PX4 but is no longer supported or maintained.

:::

- **Q оцінювач положення** - Дуже простий додатковий фільтр на основі кватерніонів для орієнтації.
  Він не вимагає наявності GPS, магнітомера або барометра.
  <!-- Q estimator is supported (at time of writing in PX4 v1.14). Test added in PX4-Autopilot/pull/21922 -->

## Як увімкнути різні оцінювачі

<!-- Changed in https://github.com/PX4/PX4-Autopilot/pull/22567 after v1.14 -->

Щоб увімкнути певний оцінювач, увімкніть його параметр та вимкніть інші:

- [EKF2_EN](../advanced_config/parameter_reference.md#EKF2_EN) - EKF2 (за замовчуванням/рекомендовано)
- [ATT_EN](../advanced_config/parameter_reference.md#ATT_EN) - Q Estimator (оцінювач орієнтації на основі кватерніонів)
- [LPE_EN](../advanced_config/parameter_reference.md#LPE_EN) - LPE (not supported for Fixed-wing).
  LPE takes its attitude from the Q estimator, so also set `ATT_EN` to 1.

:::warning
It is important to enable only one estimator, or LPE together with the Q estimator.
Якщо увімкнено більше одного, використовується перший, хто публікує теми UOrb [vehicle_attitude](../msg_docs/VehicleAttitude.md) або [vehicle_local_position](../msg_docs/VehicleLocalPosition.md).
Якщо жоден з них не увімкнено, то теми не публікуються.
:::

:::info
Many boards don't include the Q estimator or LPE in their default firmware, including FMU-v2 and FMU-v6X (FMU-v5 includes the Q estimator but not LPE).
To use them on such a board, add `CONFIG_MODULES_ATTITUDE_ESTIMATOR_Q=y` (and `CONFIG_MODULES_LOCAL_POSITION_ESTIMATOR=y` for LPE) to the board's `default.px4board` file, or enable them in [boardconfig](../hardware/porting_guide_config.md#px4-menuconfig-setup), and then [build and upload the firmware](../dev_setup/building_px4.md).
On FMU-v2 you may also need to disable other modules, such as `CONFIG_MODULES_EKF2`, to fit the firmware into 1MB flash.
:::
