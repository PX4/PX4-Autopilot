# Режим місії (фіксоване крило)

<img src="../../assets/site/position_fixed.svg" title="Global position fix required (e.g. GPS)" width="30px" />

_Режим місії_ змушує транспортний засіб виконувати передбачений автономний [план місії](../flying/missions.md) (план польоту), який був завантажений до керуючого пристрою польоту.
Зазвичай місія створюється та завантажується за допомогою програми для керування наземною станцією (GCS), такої як [QGroundControl](https://docs.qgroundcontrol.com/master/en/) (QGC).

::: info

- Цей режим потребує глобальної оцінки 3D-позиції (з GPS або виведеної з [локальної позиції](../ros/external_position_estimation.md#enabling-auto-modes-with-a-local-position)).
- The mission will start once the vehicle is armed.
- Цей режим є автоматичним - для керування автомобілем не потрібно втручання користувача.
- Sticks/switches can be used to switch out of mission mode on any vehicle.

:::

<!-- AUTO-GENERATED: mode_requirements_fixed_wing_auto_mission -->

### Mode Requirements

The following requirements must be met to arm in this mode, or to switch to this mode when it is armed.

- [`mode_req_angular_velocity`](../flight_modes/mode_requirements.md#mode_req_angular_velocity) — Angular velocity
- [`mode_req_attitude`](../flight_modes/mode_requirements.md#mode_req_attitude) — Attitude/pose
- [`mode_req_global_position_relaxed`](../flight_modes/mode_requirements.md#mode_req_global_position_relaxed) — Position measurement updates in a global coordinate frame but accepts poor accuracy
- [`mode_req_local_alt`](../flight_modes/mode_requirements.md#mode_req_local_alt) — Local altitude relative to EKF2 origin ('0') position
- [`mode_req_local_position_relaxed`](../flight_modes/mode_requirements.md#mode_req_local_position_relaxed) — Position relative to EKF2 origin ('0') point but accepts poor accuracy
- [`mode_req_mission`](../flight_modes/mode_requirements.md#mode_req_mission) — Valid mission in autopilot's storage
- [`mode_req_wind_and_flight_time_compliance`](../flight_modes/mode_requirements.md#mode_req_wind_and_flight_time_compliance) — Safety compliance limits on wind and flight time.

<!-- END AUTO-GENERATED: mode_requirements_fixed_wing_auto_mission -->

## Опис

Місії зазвичай створюються в земній контрольній станції (наприклад, [QGroundControl](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/plan_view.html)) та завантажуються перед запуском.
Вони також можуть бути створені за допомогою розробника API або завантажені під час польоту.

[Команди місії](#mission-commands) обробляються таким чином, який є відповідним для кожної характеристики польоту з фіксованим крилом (наприклад, обертання виконується у вигляді польоту по колу).

:::info
Місії завантажуються на SD-карту, яку потрібно вставити **перед** запуском автопілота.
:::

На високому рівні всі типи транспортних засобів ведуть себе однаково, коли ввімкнено режим МІСІЯ:

1. Якщо місія не збережена, або якщо PX4 завершив виконання всіх команд місії, або якщо [місія не є можливою](#mission-feasibility-checks):
   - Якщо літає транспортний засіб, він буде марнувати час.
   - Якщо посадять транспортний засіб, він буде "чекати".

2. Якщо місія збережена, а PX4 летить, вона виконає [місію / план польоту](../flying/missions.md) з поточного кроку.
   - Пункт відправлення буде розглядатися як звичайна точка місії.

3. Якщо місія збережена, а транспортний засіб приземлений, він злетить лише у випадку, якщо активна точка маршруту - це 'Зльот'.
   Якщо налаштовано для запуску з катапульта, транспортний засіб також повинен бути запущений (див. [Зліт/посадка FW у місії](#mission-takeoff)).

4. Якщо жодне завдання не збережено, або якщо PX4 завершив виконання всіх команд місії:
   - Якщо літає транспортний засіб, він буде марнувати час.
   - Якщо посадять транспортний засіб, він буде "чекати".

5. Ви можете вручну змінити поточну команду місії, вибравши її в _QGroundControl_.

   :::info
   Якщо у вас є команда _Перейти до елементу_ в місії, переміщення до іншого елементу **не** скине лічильник циклу.
   Однією з наслідків є те, що якщо ви зміните поточну команду місії на 1, це не призведе до "повного перезапуску" місії.

:::

6. Місія скине тільки тоді, коли транспортний засіб буде роззброєний або коли буде завантажена нова місія.

   :::tip
   To automatically disarm the vehicle after it lands, in _QGroundControl_ go to [Vehicle Setup > Return & Land](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/px4/return_land.html#landing) and set the _Touchdown_ disarm delay (a value of 0 or less disables it).

:::

Missions can be paused by switching out of mission mode to any other mode (such as [Hold mode](../flight_modes_fw/hold.md) or [Cruise mode](../flight_modes_fw/cruise.md)), and resumed by switching back to mission mode.
Якщо транспортний засіб не захоплював зображення, коли він був призупинений, під час відновлення він рухатиметься зі своєї _поточної позиції_ до тієї ж точки шляху, до якої він спочатку рухався.
Якщо транспортний засіб захоплював зображення (має елементи спуску камери), він замість цього рухатиметься зі своєї поточної позиції до останньої точки шляху, якою він проїхав (перед зупинкою), а потім пройде свій шлях з тією самою швидкістю та з такою самою поведінкою спуску камери.
Це забезпечує, що планований шлях зафіксований під час місій з опитування/камери.
A mission can be uploaded while the vehicle is paused, in which case the current active mission item is set to 1.

:::info
Коли місію призупинено під час спрацювання камери на транспортному засобі, PX4 встановлює поточний активний пункт місії на попередню точку маршруту, так що при відновленні місії транспортний засіб буде повторювати свій останній етап місії.
Крім того, PX4 зберігає останні застосовані пункти місії для налаштування швидкості та спуску камери (з вже покритого плану місії) та знову застосовує ці налаштування при відновленні місії.
:::

:::warning
Переконайтеся, що палиця регулювання газу не дорівнює нулю перед переключенням в будь-який режим RC (інакше транспортний засіб розбився).
Ми рекомендуємо вам вирівнювати ручки керування перед переходом до будь-якого іншого режиму.
:::

Для отримання додаткової інформації про планування місії, див:

- [Планування місій](../flying/missions.md)
- [План Перегляду](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/plan_view.html) (_Посібник користувача QGroundControl_)

## Перевірки можливостей місії

PX4 runs some basic sanity checks to determine if a mission is feasible when it is uploaded and before executing a mission.
If any of the checks fail, the user is notified and it is not possible to start the mission (the vehicle will switch to [Hold mode](../flight_modes_mc/hold.md) instead of Mission mode).

Підмножина найважливіших перевірок перерахована нижче:

- Any mission item conflicts with a plan or safety geofence, or with the [contingency geofence](../config/safety.md#contingency-geofence)
- Визначено більше одного елемента місії початку посадки ([MAV_CMD_DO_LAND_START](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_LAND_START))
- Посадка на фіксованих крилах має неможливий кут нахилу схилу ([FW_LND_ANG](#FW_LND_ANG))
- Land start item (`MAV_CMD_DO_LAND_START`) appears in mission before an RTL ("Return") item ([MAV_CMD_NAV_RETURN_TO_LAUNCH](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_RETURN_TO_LAUNCH))
- Відсутній пункт зльоту та/або посадки, коли вони налаштовані як вимога ([MIS_TKO_LAND_REQ](#MIS_TKO_LAND_REQ))

Additionally there is a check if the first waypoint is too far from the Home position ([MIS_DIST_1WP](#MIS_DIST_1WP)).
The user is notified should the check fail, but it has no effect on the validity of a mission plan (the mission can still be started even if the distance is too great).

## QGroundControl Підтримка

_QGroundControl_ надає додаткову підтримку обробки місій на рівні GCS (на додачу до того, що надає контролер польоту).

Для додаткової інформації дивіться:

- [Remove mission after vehicle lands](https://docs.qgroundcontrol.com/Stable_V4.3/en/qgc-user-guide/releases/stable_v3.2_long.html#remove-mission-after-vehicle-lands)
- [Resume mission after Return mode](https://docs.qgroundcontrol.com/Stable_V4.3/en/qgc-user-guide/releases/stable_v3.2_long.html#resume-mission)

## Параметри місії

Поведінка місій залежить від ряду параметрів, більшість з яких задокументовані в [Довідник параметрів > Місія](../advanced_config/parameter_reference.md#mission).
Дуже маленька підмножина наведені нижче.

Загальні параметри:

| Parameter                                                                                                                                    | Опис                                                                                                                                                                                                        |
| -------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="NAV_RCL_ACT"></a>[NAV_RCL_ACT](../advanced_config/parameter_reference.md#NAV_RCL_ACT)       | Режим аварійного відновлення зв'язку RC (що робить транспортний засіб, якщо втрачає зв'язок RC) - наприклад, увійти в режим утримання, режим повернення, завершити тощо. |
| <a id="NAV_LOITER_RAD"></a>[NAV_LOITER_RAD](../advanced_config/parameter_reference.md#NAV_RCL_ACT) | Фіксований радіус утримання крил.                                                                                                                                                           |

Параметри, пов'язані з [перевірками можливостей місії](#mission-feasibility-checks):

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                                   |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="MIS_DIST_1WP"></a>[MIS_DIST_1WP](../advanced_config/parameter_reference.md#MIS_DIST_1WP)                                  | There is a warning message if the distance of the first waypoint to Home is more than this value. Вимкнено, якщо значення дорівнює 0 або менше.                        |
| <a id="FW_LND_ANG"></a>[FW_LND_ANG](../advanced_config/parameter_reference.md#FW_LND_ANG)                                        | Максимальний кут нахилу підйому.                                                                                                                                                       |
| <a id="MIS_TKO_LAND_REQ"></a>[MIS_TKO_LAND_REQ](../advanced_config/parameter_reference.md#MIS_TKO_LAND_REQ) | Sets whether mission _requires_ takeoff and/or landing items. FW та VTOL обидва мають його задано на 2 за замовчуванням, що означає, що місія повинна містити посадку. |

## Команди місій

PX4 "приймає" наступні команди місії MAVLink у режимі Місії (з деякими _попередженнями_, які наведені після списку).
Якщо не вказано інше, реалізація відповідає визначенню у специфікації MAVLink.

Предмети місії:

- [MAV_CMD_NAV_WAYPOINT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_WAYPOINT)
  - _Param3_ (проліт) ігнорується. Flythrough завжди ввімкнено, якщо _param 1_ (time_inside) > 0.
- [MAV_CMD_NAV_LOITER_UNLIM](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_UNLIM)
- [MAV_CMD_NAV_LOITER_TIME](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_TIME)
- [MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND)
- [MAV_CMD_NAV_TAKEOFF](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_TAKEOFF)
- [MAV_CMD_NAV_LOITER_TO_ALT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_TO_ALT)
- [MAV_CMD_DO_JUMP](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_JUMP)
  - _Param1_ (sequence number) must refer to an earlier mission item, and from that item the mission must reach a waypoint (or takeoff, land or loiter item) before it reaches any `DO_JUMP`, including this one.
    A mission that breaks this rule is rejected, even if the repeat count is 0.
    So a jump can't target itself, a later item or another `DO_JUMP`, and the looped items must include a waypoint.
  - _Param2_ (repeat count) must be from 0 to 65535.
    A mission with a negative or larger repeat count is rejected.
  - At most 9 `DO_JUMP` items can follow one another with no other item between them.
    A mission with more is still accepted, but ends at that point once the first 9 have used up their repeats.
- [MAV_CMD_NAV_ROI](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_ROI)
- [MAV_CMD_DO_SET_ROI](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_ROI)
- [MAV_CMD_DO_SET_ROI_LOCATION](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_ROI_LOCATION)
- [MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET)
- [MAV_CMD_DO_SET_ROI_NONE](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_ROI_NONE)
- [MAV_CMD_DO_CHANGE_SPEED](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_CHANGE_SPEED)
- [MAV_CMD_DO_SET_HOME](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_HOME)
- [MAV_CMD_DO_WINCH](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_WINCH)
- [MAV_CMD_DO_GRIPPER](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_GRIPPER)
- [MAV_CMD_DO_SET_SERVO](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_SERVO)
- [MAV_CMD_DO_LAND_START](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_LAND_START)
- [MAV_CMD_DO_TRIGGER_CONTROL](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_TRIGGER_CONTROL)
- [MAV_CMD_DO_DIGICAM_CONTROL](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_DIGICAM_CONTROL)
- [MAV_CMD_DO_MOUNT_CONFIGURE](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_MOUNT_CONFIGURE)
- [MAV_CMD_DO_MOUNT_CONTROL](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_MOUNT_CONTROL)
- [MAV_CMD_IMAGE_START_CAPTURE](https://mavlink.io/en/messages/common.html#MAV_CMD_IMAGE_START_CAPTURE)
- [MAV_CMD_IMAGE_STOP_CAPTURE](https://mavlink.io/en/messages/common.html#MAV_CMD_IMAGE_STOP_CAPTURE)
- [MAV_CMD_VIDEO_START_CAPTURE](https://mavlink.io/en/messages/common.html#MAV_CMD_VIDEO_START_CAPTURE)
- [MAV_CMD_VIDEO_STOP_CAPTURE](https://mavlink.io/en/messages/common.html#MAV_CMD_VIDEO_STOP_CAPTURE)
- [MAV_CMD_DO_SET_CAM_TRIGG_DIST](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_CAM_TRIGG_DIST)
- [MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL)
- [MAV_CMD_SET_CAMERA_MODE](https://mavlink.io/en/messages/common.html#MAV_CMD_SET_CAMERA_MODE)
- [MAV_CMD_SET_CAMERA_SOURCE](https://mavlink.io/en/messages/common.html#MAV_CMD_SET_CAMERA_SOURCE)
- [MAV_CMD_NAV_DELAY](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_DELAY)
- [MAV_CMD_CONDITION_DELAY](https://mavlink.io/en/messages/common.html#MAV_CMD_CONDITION_DELAY)
  - PX4 converts it to a `MAV_CMD_NAV_DELAY`: the vehicle stops and waits for _param1_ seconds.
    It is also downloaded as `MAV_CMD_NAV_DELAY`.
- [MAV_CMD_NAV_RETURN_TO_LAUNCH](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_RETURN_TO_LAUNCH)
- [MAV_CMD_DO_CONTROL_VIDEO](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_CONTROL_VIDEO)
- [MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW)
- [MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE)
- [MAV_CMD_OBLIQUE_SURVEY](https://mavlink.io/en/messages/common.html#MAV_CMD_OBLIQUE_SURVEY)
- [MAV_CMD_DO_SET_CAMERA_ZOOM](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_CAMERA_ZOOM)
- [MAV_CMD_DO_SET_CAMERA_FOCUS](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_CAMERA_FOCUS)
- [MAV_CMD_DO_SET_ACTUATOR](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_ACTUATOR)
- [MAV_CMD_COMPONENT_ARM_DISARM](https://mavlink.io/en/messages/common.html#MAV_CMD_COMPONENT_ARM_DISARM)
- [MAV_CMD_DO_AUTOTUNE_ENABLE](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_AUTOTUNE_ENABLE)
  - Disabling autotune by setting `param1` to zero is currently not supported. To abort autotune during a mission, switch to another flight mode.
  - Axis selection specified in the MAVLink message is ignored (`param2` must be set to 0).
    Instead, the axis bitmask defined by [`FW_AT_AXES`](../advanced_config/parameter_reference.md#FW_AT_AXES) is used.

Визначення GeoFence

- [MAV_CMD_NAV_FENCE_RETURN_POINT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_FENCE_RETURN_POINT)
- [MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)
- [MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)
- [MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION)
- [MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)

Точки збору

- [MAV_CMD_NAV_RALLY_POINT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_RALLY_POINT)

:::info
Please add an issue report or PR if you find a missing/incorrect message.

- PX4 аналізує вищезазначені повідомлення, але на них не обов'язково _реагує_. Наприклад, деякі повідомлення є специфічними для типу транспортного засобу.
- PX4 не підтримує локальні координати для команд місій (наприклад, [MAV_FRAME_LOCAL_NED](https://mavlink.io/en/messages/common.html#MAV_FRAME_LOCAL_NED)).
- Не всі повідомлення/команди доступні через _QGroundControl_.
- Список може стати застарілим, оскільки додаються повідомлення.
  Ви можете перевірити поточний набір, оглянувши код.
  Підтримка - `MavlinkMissionManager::parse_mavlink_mission_item` у [/src/modules/mavlink/mavlink_mission.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mavlink/mavlink_mission.cpp).

:::

## Terrain-Relative Altitude

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

:::warning
This feature is experimental.
Test missions that use it in simulation first, for example in [SIH with a terrain model](../sim_sih/index.md#terrain).
:::

Waypoints and loiters ([MAV_CMD_NAV_WAYPOINT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_WAYPOINT), [MAV_CMD_NAV_LOITER_UNLIM](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_UNLIM) and [MAV_CMD_NAV_LOITER_TIME](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_TIME)) can set their altitude above the terrain, with the frame [MAV_FRAME_GLOBAL_TERRAIN_ALT](https://mavlink.io/en/messages/common.html#MAV_FRAME_GLOBAL_TERRAIN_ALT).
A mission that uses this frame on any other item is rejected, as is a mission whose landing approach waypoint (the waypoint before the landing) uses it.
Only fixed-wing vehicles support it: on multicopters and VTOL vehicles a mission that uses this frame is rejected.

The vehicle then flies at that height above the terrain directly below it, as estimated by EKF2 from a [distance sensor](../sensor/rangefinders.md).
The terrain below the waypoint is not known in advance, so the altitude follows the terrain along the whole leg.
To follow it closely, the vehicle may climb and sink up to [FW_T_CLMB_MAX](../advanced_config/parameter_reference.md#FW_T_CLMB_MAX) and [FW_T_SINK_MAX](../advanced_config/parameter_reference.md#FW_T_SINK_MAX), instead of the default rates [FW_T_CLMB_R_SP](../advanced_config/parameter_reference.md#FW_T_CLMB_R_SP) and [FW_T_SINK_R_SP](../advanced_config/parameter_reference.md#FW_T_SINK_R_SP).

A change of the height above the terrain between items is ramped as described in [Altitude Changes Between Waypoints](#altitude-changes-between-waypoints), but in height above the terrain: the ramp goes from the vehicle's current height above the terrain to the new one, and the terrain is added on top of it.
The terrain is therefore followed along the whole leg, while the change of height is spread over it.

- If [NAV_MIN_GND_DIST](../advanced_config/parameter_reference.md#NAV_MIN_GND_DIST) is set, a mission with a terrain-relative item below that height above the terrain is rejected.
- The item is reached once the height above the terrain is within the altitude acceptance radius.
  Without a valid distance to the ground it is reached horizontally only.
- Without a valid terrain estimate, when a terrain-relative leg starts or after the estimate is lost during it, the vehicle holds its current altitude and a warning is shown.
  The following terrain-relative items hold the same altitude, whatever their height above the terrain.
  Once the estimate is valid again, a message is shown and the vehicle follows the terrain again.
- [Hold mode](../flight_modes_fw/hold.md) entered while established on a terrain-relative loiter keeps following the terrain.
  Other modes started from a terrain-relative item keep the vehicle's current altitude.
- The terrain below a terrain-relative item is not known before the flight, so its altitude is not checked by the [feasibility checks](#mission-feasibility-checks): only its horizontal position is checked against the geofence.
  The geofence altitude limits ([GF_MAX_VER_DIST](../advanced_config/parameter_reference.md#GF_MAX_VER_DIST) and the altitude range of the geofence) are only enforced in flight, by the geofence breach action.
  Plan the mission so that the terrain plus the height above it stays within them.

## Mission Command Timeouts

Some mission commands/items can take time to complete, such as a gripper opening and closing, a winch extending or retracting, or a gimbal moving to point at a region of interest.

Where provided PX4 may use sensor feedback from the hardware to determine when the action has completed and then move to the next mission item.
If not provided, or if the feedback is lost, a mission command timeout can be used to ensure that these kinds of actions will progress to the next mission item rather than blocking progression.

The timeout is set using the [MIS_COMMAND_TOUT](../advanced_config/parameter_reference.md#MIS_COMMAND_TOUT) parameter.
This should be set to be a small amount greater than the time required for the longest long-running action in the mission to complete.

## Закруглені повороти: Траєкторія міжточкового маршруту

PX4 очікує пряму лінію від попередньої точки маршруту до поточної цілі (він не планує будь-якого іншого шляху між точками маршруту - якщо вам потрібен такий, ви можете симулювати це додаванням додаткових точок маршруту).

Транспортний засіб буде слідувати плавною округлою кривою до наступної точки шляху (якщо визначено) визначеною радіусом прийняття ([NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD)).
Діаграма нижче показує види шляхів, які ви можете очікувати.

![acc-rad](../../assets/flying/acceptance_radius_mission.png)

Транспортні засоби переходять на наступну точку шляху, як тільки вони увійшли в радіус прийняття.
This is defined by the "L1 distance", which is computed from two parameters: [NPFG_DAMPING](../advanced_config/parameter_reference.md#NPFG_DAMPING) and [NPFG_PERIOD](../advanced_config/parameter_reference.md#NPFG_PERIOD), and the current ground speed.
За замовчуванням, це приблизно 70 метрів.

Рівняння:

$$L_{1_{distance}}=\frac{1}{\pi}L_{1_{damping}}L_{1_{period}}\left \| \vec{v}_{ {xy}_{ground} } \right \|$$

## Altitude Changes Between Waypoints

When the target altitude changes from one waypoint to the next, PX4 does not change the altitude setpoint in a single step.
Instead it ramps the altitude setpoint linearly (a first order hold, FOH) from the vehicle's **current altitude** to the new target altitude, reaching the target by the time the vehicle arrives at the acceptance radius of the current waypoint.
The result is a smooth diagonal climb or descent along the leg, rather than an immediate climb/descent followed by level flight.

![Fixed-wing altitude profile for a climbing mission leg](../../assets/flight_modes/fw_waypoint_altitude_foh.png)

The ramp is anchored at the altitude the vehicle is at when the new target is received, and its progress is measured by the vehicle's horizontal approach to the waypoint (not by time).

If the vehicle cannot follow the ramp (for example when the required climb or sink rate exceeds what the aircraft can achieve), the altitude setpoint still reaches the full target altitude at the acceptance radius.
Any remaining altitude error is then removed by climbing or sinking once the vehicle reaches the horizontal position of the waypoint.

:::info
The ramp is (re)started whenever the target altitude changes; consecutive waypoints at the same altitude are held level.
:::

For [terrain-relative](#terrain-relative-altitude) waypoints the ramp applies only to the height above the terrain.

## Місія зліт

Початок польотів з місією зльоту (і посадка за допомогою місії посадки) є рекомендованим способом автономної роботи літака.

Обидва [зліт по злітній смузі](../flight_modes_fw/takeoff.md#runway-takeoff) та [ручний запуск злітний](../flight_modes_fw/takeoff.md#catapult-hand-launch) підтримуються — для інформації про конфігурацію див. [Режим зліт (FW)](../flight_modes_fw/takeoff.md).

Поведінка відбору визначена в елементі місій Takeoff, яка відповідає [MAV_CMD_NAV_TAKEOFF](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_TAKEOFF).
Під час виконання місії транспортний засіб злетить до цієї точки маршруту та підніметься, поки не буде досягнута вказана висота.
Пункт місії потім приймається, і місія почне виконувати наступний пункт.

Конкретніше, пункт завдання зльоту визначає курс зльоту та висоту очищення.
Курс - це лінія між точкою старту транспортного засобу та горизонтальним положенням, визначеним у пункті місії, тоді як висота дозволу - це висота пункту місії.

Для зльоту зі злітної смуги, пункт місії `Takeoff` змусить транспортний засіб взберегтися, регулювати оберти моторів і злітати.
Під час ручного запуску транспортний засіб буде озброєний, але тільки збільшить швидкість, коли транспортний засіб буде кинутий (виявлено спусковий прискорювач).
У обох випадках транспортний засіб повинен бути розміщений (або запущений) у напрямку на візуальну точку вильоту при запуску місії.
Якщо можливо, завжди здійснюйте взліт транспортного засобу проти вітру.

:::info
A fixed-wing mission requires a `Takeoff` mission item to takeoff; if however the vehicle is already flying when the mission is started the takeoff item will be treated as a normal waypoint.
:::

If the position estimate is lost during the takeoff, the vehicle keeps climbing with wings level until the takeoff item is completed, as it does in [Takeoff mode](../flight_modes_fw/takeoff.md). The takeoff is completed when its altitude is reached, or after [FW_TKO_CLMB_T](../flight_modes_fw/takeoff.md#FW_TKO_CLMB_T) seconds, if that parameter is set.
Only then does the missing position trigger the failsafe (falling back to [Descend](../flight_modes_fw/descend.md) if no position is available).

Для отримання додаткової інформації про поведінку взльоту та конфігурацію див. [Режим взльоту (FW)](../flight_modes_fw/takeoff.md).

## Посадка місії

Посадка місії на літаку є рекомендованим способом автономної посадки літака.
Це можна запланувати в _QGroundControl_ за допомогою [шаблону посадки фіксованого крила](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/pattern_fixed_wing_landing.html).

Якщо це можливо, завжди плануйте приземлення так, щоб воно виконувало підхід проти вітру.

Наступні розділи описують послідовність посадки, відміну від посадки та коригування, питання безпеки та конфігурацію.

### Посадкова послідовність

Маршрут посадки складається з точки утримання ([MAV_CMD_NAV_LOITER_TO_ALT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_TO_ALT)), за якою слідує точка посадки ([MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND)).
Позиції двох точок визначають початкову та кінцеву точки підходу до посадки, а отже, кут звисання для підходу до посадки.

Ця схема призводить до наступної послідовності посадки:

1. **Літайте до місця посадки**: Літак летить на поточній висоті до точки обертання.
2. **Опускаючись на орбіту для наближення до висоти**: При досягненні радіусу утримання точки шляху, транспортний засіб виконує опускаючу орбіту до досягнення "висоти наближення" (висота точки утримання).
   Транспортний засіб продовжує обертатися на цій висоті до тих пір, поки він не матиме тангенціальну траєкторію до пункту наземної точки, після чого ініціюється посадковий захід.
3. **Приземлення**: Літак слідує нахилу під час приземлення до точки на землі до досягнення висоти флеру.
4. **Світло**: Транспортний засіб світиться, доки не сідає на землю.

![Fixed-wing landing](../../assets/flying/fixed-wing_landing.png)

### Прильот на посадку

Транспортний засіб відстежує кут посадки (зазвичай з меншою швидкістю, ніж під час круїзу) до досягнення висоти розгортання.

Зверніть увагу, що кут зниження обчислюється з тривимірних позицій точок обертання та посадки; якщо його кут перевищує параметр [FW_LND_ANG](#FW_LND_ANG), місія буде відхилена як неможлива для завантаження.

Параметри, які впливають на посадковий захід, перераховані нижче.

| Parameter                                                                                                                                     | Опис                                                                                                                                                                       |
| --------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="FW_LND_ANG"></a>[FW_LND_ANG](../advanced_config/parameter_reference.md#FW_LND_ANG)           | Максимальний досяжний кут нахилу під час посадки. Зверніть увагу, що менші кути все ще можуть бути вказані через пункт місії посадки.      |
| [FW_LND_EARLYCFG](../advanced_config/parameter_reference.md#FW_LND_EARLYCFG)                        | Необов'язково розгортати конфігурацію посадкового спуску під час посадкової орбіти (наприклад, закрилки, спойлери, швидкість посадки).  |
| [FW_LND_AIRSPD](../advanced_config/parameter_reference.md#FW_LND_AIRSPD)                            | Встановлена швидкість повітря під час посадки.                                                                                                             |
| [FW_FLAPS_LND_SCL](../advanced_config/parameter_reference.md#FW_FLAPS_LND_SCL) | Налаштування Flaps під час посадки.                                                                                                                        |
| [FW_LND_THRTC_SC](../advanced_config/parameter_reference.md#FW_LND_THRTC_SC)   | Фактор часової константи висоти для посадки (перевизначає типове [налаштування TECS](../config_fw/position_tuning_guide_fixedwing.md)). |

### Вогніння / Розгортання

Фларінг полягає в переключенні з відстеження висоти на маленький установлений показник швидкості опускання та обмеженнях на керований дросель, що призводить до підняття носа для сповільнення спуску та отримання більш м'якого приземлення.

Висота спалаху обчислюється під час останнього підходу через "час до впливу" ([FW_LND_FL_TIME](#FW_LND_FL_TIME)) та швидкість спуску на посадку.
Додатковий параметр безпеки [FW_LND_FLALT](#FW_LND_FLALT) встановлює мінімальну висоту, на якій транспортний засіб виконає флер (якщо висота на основі часу занадто низька для безпечного виконання флер-маневру).

The flare can be disabled by setting either [FW_LND_FL_TIME](#FW_LND_FL_TIME) or [FW_LND_FLALT](#FW_LND_FLALT) to -1.
The vehicle then keeps tracking the landing slope at the landing airspeed ([FW_LND_AIRSPD](../advanced_config/parameter_reference.md#FW_LND_AIRSPD), or [FW_AIRSPD_MIN](../advanced_config/parameter_reference.md#FW_AIRSPD_MIN) if not set) until touchdown.
In this case also set [FW_LND_USETER](#FW_LND_USETER) to `0`, otherwise the landing may abort just before touchdown when the distance sensor stops giving valid readings close to the ground.

Якщо посадка на живіт, транспортний засіб буде продовжувати перебувати в стані сповільнення до посадки, виявлення землі та подальше відключення. Для посадки на взлетно-посадочной полосе, [FW_LND_TD_TIME](#FW_LND_TD_TIME) дозволяє встановити час після початку спадання для опускання носа (наприклад, розглядайте шасі з триколісною підвіскою) на взлетно-посадочій смузі ([RWTO_PSP](#RWTO_PSP)) та уникнути стрибків. Цей час приблизно відповідає посадковому посту після спалаху, і його слід налаштувати для певної конструкції корпусу під час тільки після того, як спалах буде налаштований під час випробувань.

Параметри, які впливають на вогнення, перераховані нижче.

| Parameter                                                                                                                                                            | Опис                                                                                                                                                                                                                                                          |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="FW_LND_FL_TIME"></a>[FW_LND_FL_TIME](../advanced_config/parameter_reference.md#FW_LND_FL_TIME) | Час до удару (при поточній швидкості спуску), коли транспортний засіб повинен піднятися.                                                                                                                                   |
| <a id="FW_LND_FL_SINK"></a>[FW_LND_FL_SINK](../advanced_config/parameter_reference.md#FW_LND_FL_SINK) | Поверхотинна швидкість опускання літака буде слідувати під час розкриття.                                                                                                                                                                     |
| <a id="FW_LND_FLALT"></a>[FW_LND_FLALT](../advanced_config/parameter_reference.md#FW_LND_FLALT)                            | Мінімальна висота над землею, на якій повинен спрацювати шасі літака. Він використовується лише тоді, коли висота на основі часу занадто низька.                                                                              |
| <a id="FW_LND_FL_PMAX"></a>[FW_LND_FL_PMAX](../advanced_config/parameter_reference.md#FW_LND_FL_PMAX) | Максимальний допустимий кут нахилу під час зближення.                                                                                                                                                                                         |
| <a id="FW_LND_FL_PMIN"></a>[FW_LND_FL_PMIN](../advanced_config/parameter_reference.md#FW_LND_FL_PMIN) | Мінімально допустимий кут нахилення під час підйому (часто необхідний для уникнення командування від'ємними кутами нахилу для збільшення швидкості польоту, оскільки регулювання газа зменшується до нульового положення.) |
| <a id="FW_LND_TD_TIME"></a>[FW_LND_TD_TIME](../advanced_config/parameter_reference.md#FW_LND_TD_TIME) | Час після початку спалаху, коли транспортний засіб повинен опустити ніс.                                                                                                                                                                      |
| <a id="RWTO_PSP"></a>[RWTO_PSP](../advanced_config/parameter_reference.md#RWTO_PSP)                                                             | Налагодження польоту під час зльоту. Для шасі трициклів, зазвичай близько до нуля. Для літаків з хвостовим краденцем, позитивно.                                                                              |
| <a id="FW_THR_IDLE"></a>[FW_THR_IDLE](../advanced_config/parameter_reference.md#FW_THR_IDLE)                               | Встановлення планки холостого ходу. Транспортний засіб буде зберігати цей параметр протягом спалаху та розвороту.                                                                                                             |

### Parachute Landing

A mission landing can end in a parachute descent, releasing the parachute such that the vehicle touches down on the land waypoint ([MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND)).
This allows recovery in areas where a rollout or belly landing is not possible.

The feature is enabled with [FW_LND_PARA_EN](#FW_LND_PARA_EN) and requires a [parachute](../peripherals/parachute.md), either on a flight controller output (_Parachute_ output function) or as an external MAVLink parachute system ([COM_PARACHUTE](../advanced_config/parameter_reference.md#COM_PARACHUTE)).

The vehicle follows the normal landing approach down to the release altitude ([FW_LND_PARA_ALT](#FW_LND_PARA_ALT)), then continues level towards the land waypoint.
The parachute is released by triggering [flight termination](../advanced_config/flight_termination.md) once the predicted touchdown point under canopy lies on the land waypoint.
The prediction accounts for the forward carry while the parachute deploys, and the drift with the estimated wind while the vehicle sinks at [FW_LND_PARA_SINK](#FW_LND_PARA_SINK).
Crosswind is compensated by aiming upwind of the land waypoint.

:::warning
The release triggers flight termination: the landing cannot be aborted after the release, and the vehicle must be rebooted before the next flight.
[Operator abort](#operator-abort) works normally at any time before the release.
:::

Notes:

- The touchdown point drifts with the wind, and the horizontal touchdown speed matches the wind speed.
  Accuracy and touchdown quality degrade as the wind approaches the landing airspeed ([COM_WIND_MAX](../advanced_config/parameter_reference.md#COM_WIND_MAX) can enforce a wind limit).
- Lowering the release altitude reduces the wind drift.
  For safety reasons, the release altitude is clamped to a minimum of 3 seconds of descent at [FW_LND_PARA_SINK](#FW_LND_PARA_SINK), so that the canopy has room to open before touchdown.
- [FW_LND_PARA_ALT](#FW_LND_PARA_ALT) is the altitude the vehicle holds while waiting for the release point.
  The release prediction always uses the actual altitude:
  - A vehicle that holds the altitude releases at the configured altitude, or above it if the release point is reached while still on the approach slope.
  - A vehicle that cannot hold the altitude (for example a motor-less glider) keeps sinking while the prediction adapts, and still releases such that it touches down on the land waypoint.
    Only if it sinks to the minimum release altitude before reaching the release point does it release there, and touch down short of the waypoint.
- Not supported on VTOL.

#### Parachute Landing Parameters

| Parameter                                                                                                                                                                  | Опис                                                                                                    |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| <a id="FW_LND_PARA_EN"></a>[FW_LND_PARA_EN](../advanced_config/parameter_reference.md#FW_LND_PARA_EN)       | Enable parachute landing on the mission landing approach.                               |
| <a id="FW_LND_PARA_ALT"></a>[FW_LND_PARA_ALT](../advanced_config/parameter_reference.md#FW_LND_PARA_ALT)    | Release altitude above the land waypoint.                                               |
| <a id="FW_LND_PARA_SINK"></a>[FW_LND_PARA_SINK](../advanced_config/parameter_reference.md#FW_LND_PARA_SINK) | Expected sink rate under canopy, used to predict the wind drift of the touchdown point. |

### Відміна

#### Оператор відміни Abort

Приземлення може бути перервано оператором в будь-якій точці під час остаточного підходу з використанням команди [MAV_CMD_DO_GO_AROUND](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_GO_AROUND).
Під час посадки на _QGroundControl_ висувається кнопка спливаючого вікна для активації цього.

Переривання посадки призводить до вибору курсу вище для формування орбіти над цільовою точкою на землі.
Максимальна висота поточної висоти літака та [MIS_LND_ABRT_ALT](#MIS_LND_ABRT_ALT) встановлюється як висота витягу абортного орбіту відносно (вище) пункту посадки.
Landing configuration (e.g. flaps, spoilers, landing airspeed) is disabled during abort and the aircraft flies in cruise conditions.

Команда відміни вимкнена під час спалаху для безпеки.
Оператори все ще можуть вручну припинити посадку, переключившись на будь-який ручний режим, такий як [Режим стабілізації](../flight_modes_fw/stabilized.md)), але варто зазначити, що це ризиковано!

#### Автоматичний вихід із системи

Автоматична логіка аварійного відміни додатково доступна для кількох умов, якщо налаштована.
Доступні автоматичні критерії перерви можуть бути увімкнені за допомогою параметра бітмаски [FW_LND_ABORT](#FW_LND_ABORT).
Один приклад автоматичних критеріїв аварійного відключення - це відсутність дійсного виміру діапазону від датчика відстані.

:::warning
Посадка без датчика відстані **строго** не рекомендується.
Вимкнення оцінки місцевості за допомогою [FW_LND_USETER](#FW_LND_USETER) та обрані біти [FW_LND_ABORT](#FW_LND_ABORT) призведе до видалення вимоги до датчика відстані за замовчуванням, але внаслідок цього спадає до висоти посадки GNSS для визначення висоти опускання, яка може бути кілька метрів занадто високо або занадто низько, що потенційно може призвести до пошкодження фюзеляжу.
:::

| Parameter                                                                                                                                                                  | Опис                                                                                                |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------- |
| <a id="MIS_LND_ABRT_ALT"></a>[MIS_LND_ABRT_ALT](../advanced_config/parameter_reference.md#MIS_LND_ABRT_ALT) | Мінімальна висота над точкою на землі, на яку може бути вказано відмову від орбіти. |
| <a id="FW_LND_ABORT"></a>[FW_LND_ABORT](../advanced_config/parameter_reference.md#FW_LND_ABORT)                                  | Визначає, які критерії автоматичної відмови увімкнені.                              |
| <a id="FW_LND_USETER"></a>[FW_LND_USETER](../advanced_config/parameter_reference.md#FW_LND_USETER)                               | Увімкнення використання датчика відстані під час фінального підходу.                |

### Торкання

У разі незначних розбіжностей ГНСС або карти, що викликають зміщення при підході, оператор може вносити невеликі ручні коригування до підходу до посадки та виїзду (за допомогою палиці руля), коли [FW_LND_NUDGE](../advanced_config/parameter_reference.md#FW_LND_NUDGE) увімкнено.
Варіанти включають виправлення кута підходу або повний шлях підходу.

У обох випадках транспортний засіб залишається в режимі повного автоматичного керування, відстежуючи зміщений вектор підходу.
[FW_LND_TD_OFF](../advanced_config/parameter_reference.md#FW_LND_TD_OFF) дозволяє визначити, на яку відстань вліво або вправо від пункту посадки може бути зміщена прогнозована точка дотику.
Введення палиці Yaw відповідає натисканню "швидкості".
Після відпускання палиці (нульова швидкість), шлях або кут підходу зупиниться відхилятися.

![Торкання при посадці на фіксованому крилі](../../assets/flying/fixed-wing_landing_nudge.png)

Підхідний шлях зафіксований, як тільки починається закручування.
Якщо виконується посадка на злітній смузі з керованим переднім колесом, команда керування починається безпосередньо на переднє колесо з початку флеру, під час виїзду, до відключення.
Зверніть увагу, що якщо контролер колеса увімкнено ([FW_W_EN](#FW_W_EN)), контролер активно намагатиметься керувати транспортним засобом до шляху підходу, тобто "боротьба" з введеннями оператора посадки.

:::info
Відштовхування (Nudging) не повинно використовуватися для доповнення поганого налаштування контролю позиції.
If the vehicle is regularly showing poor tracking performance on a defined path, please refer to the [fixed-wing control tuning guide](../flight_modes_fw/cruise.md) for instruction.
:::

| Parameter                                                                                                                                                         | Опис                                                                                         |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------- |
| <a id="FW_LND_NUDGE"></a>[FW_LND_NUDGE](../advanced_config/parameter_reference.md#FW_LND_NUDGE)                         | Увімкнути рух управляння для посадки літака з нерухомим крилом.              |
| <a id="FW_LND_TD_OFF"></a>[FW_LND_TD_OFF](../advanced_config/parameter_reference.md#FW_LND_TD_OFF) | Налаштувати допустиме бічне зміщення посадки від командованої точки посадки. |
| <a id="FW_W_EN"></a>[FW_W_EN](../advanced_config/parameter_reference.md#FW_W_EN)                                        | Увімкніть контролер керування передніми колесами.                            |

### Обмеження безпеки на низькій висоті

In landing mode, the distance sensor is used to determine proximity to the ground, and the airframe's geometry is used to calculate roll constraints to prevent wing strike.

![Посадка літака з фіксованим криломТоркання(../../assets/flying/wing_geometry.png)

| Parameter                                                                                                            | Опис                                                                                                    |
| -------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| [FW_WING_SPAN](../advanced_config/parameter_reference.md#FW_WING_SPAN)     | Розмах крила каркасу.                                                                   |
| [FW_WING_HEIGHT](../advanced_config/parameter_reference.md#FW_WING_HEIGHT) | Висота крила від нижньої частини шасі (або живота, якщо немає шасі). |

## Дивіться також

- [Місії](../flying/missions.md)
  - [Місія доставки посилок](../flying/package_delivery_mission.md)
- [Режим Місії (MC)](../flight_modes_mc/mission.md)
