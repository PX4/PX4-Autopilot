# Safety (Failsafe) Configuration

PX4 має кілька функцій безпеки для захисту та відновлення вашого транспортного засобу в разі виникнення проблем:

- _Failsafes_ allow you to specify areas and conditions under which you can safely fly, and the [action](#failsafe-actions) that will be performed if a failsafe is triggered (for example, landing, holding position, or returning to a specified point).
  The most important failsafe settings are configured in the _QGroundControl_ [Safety Setup](#qgroundcontrol-safety-setup) page.
  Others must be configured via [parameters](../advanced_config/parameters.md).
- [Safety switches](#emergency-switches) on the remote control can be used to immediately stop motors or return the vehicle in the event of a problem.

## Налаштування безпеки QGroundControl

The _QGroundControl_ Safety Setup page is accessed by clicking the _QGroundControl_ icon, **Vehicle Setup**, and then **Safety** in the sidebar.
This includes many of the most important failsafe settings (battery, RC loss etc.) and the settings for the triggered actions _Return_ and _Land_.

![Safety Setup(QGC)](../../assets/qgc/setup/safety/safety_setup.png)

## Дії аварійного режиму

When a failsafe is triggered, the default behavior (for most failsafes) is to enter Hold for [COM_FAIL_ACT_T](../advanced_config/parameter_reference.md#COM_FAIL_ACT_T) seconds before performing an associated failsafe action.Це дає користувачу час помітити, що відбувається, і перевизначити аварійний режим, якщо це необхідно.У більшості випадків це можна зробити, використовуючи RC або GCS для перемикання режимів (зверніть увагу, що під час утримання аварійного режиму переміщення пультів RC не спричиняє перезапуску).

Нижче наведений список всіх дій аварійного режиму, впорядкованих за зростанням серйозності.
Зверніть увагу, що різні типи аварійного режиму можуть не підтримувати всі ці дії.

| Дія                                                    | Опис                                                                                                                                                                                                                                                                                                                                                |
| ------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="act_none"></a>None/Disabled                     | Немає дій Система аварійного відключення буде ігноруватися.                                                                                                                                                                                                                                                                         |
| <a id="act_warn"></a>Warning                           | A warning message will be sent (i.e. to _QGroundControl_).                                                                                                                                                                                                                       |
| <a id="act_hold"></a>Hold mode                         | The vehicle will enter [Hold mode (MC)](../flight_modes_mc/hold.md) or [Hold mode (FW)](../flight_modes_fw/hold.md) and hover or circle, respectively. Літальні апарати VTOL будуть утримуватися відповідно до їх поточного режиму (MC/FW).                |
| <a id="act_return"></a>[Return mode][return]           | The vehicle will enter _Return mode_. Return behaviour can be set in the [Return Home Settings](#return-mode-settings) (below).                                                                                                                                                                  |
| <a id="act_land"></a>Land mode                         | The vehicle will enter [Land mode (MC)](../flight_modes_mc/land.md) or [Land mode (FW)](../flight_modes_fw/land.md), and land. Спочатку VTOL перейде в режим MC.                                                                                                              |
| <a id="act_disarm"></a>Disarm                          | Зупиняє мотори негайно.                                                                                                                                                                                                                                                                                                             |
| <a id="act_term"></a>[Flight termination][flight_term] | Turns off all controllers and sets all PWM outputs to their failsafe values (e.g. [PWM\_MAIN\_FAILn][pwm_main_failn], [PWM\_AUX\_FAILn][pwm_main_failn]). Захисні виходи можуть бути використані для розгортання парашута, шасі або виконання іншої операції. Для літального апарату це може дозволити вам плавно спустити апарат у безпечне місце. |

[flight_term]: ../advanced_config/flight_termination.md
[return]: ../flight_modes/return.md
[pwm_main_failn]: ../advanced_config/parameter_reference.md#PWM_MAIN_FAIL1
[pwm_aux_failn]: ../advanced_config/parameter_reference.md#PWM_AUX_FAIL1

Якщо спрацьовують декілька запобіжників, вживається більш сувора дія.
For example if both RC and GPS are lost, and manual control loss is set to [Return mode](#act_return) and GCS link loss to [Land](#act_land), Land is executed.

If the action is Return but Return cannot run, for example without a valid Home position or with [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) `5` and no rally point, the vehicle switches to Hold mode instead, centered around current position.

:::tip
The exact behavior when different failsafes are triggered can be tested with the [Failsafe State Machine Simulation](safety_simulation.md).
:::

### Налаштування режиму повернення

<!-- Propose replace section by a summary and links - return mode is complicated -->

_Return_ is a common [failsafe action](#failsafe-actions) that engages [Return mode](../flight_modes/return.md) to return the vehicle to the home position.
The default settings for each vehicle are usually suitable, though for fixed wing vehicles you will usually need to define a mission landing.

:::tip
If you want to change the configuration you should carefully read the [Return mode](../flight_modes/return.md) documentation _for your vehicle type_ to understand the options.
:::

QGC allows users to set some aspects of the return mode and landing behaviour, such as the altitude to fly back, and the loiter time if you need to deploy landing gear.

![Safety - Return Home Settings (QGC)](../../assets/qgc/setup/safety/safety_return_home.png)

### Налаштування режиму землі

_Land at the current position_ is a common [failsafe action](#failsafe-actions) (in particular for multicopters), that engages [Land Mode](../flight_modes_mc/land.md).
The default settings for each vehicle are usually suitable.

:::tip
If you want to change the configuration you should carefully read the [Land mode](../flight_modes_fw/land.md) documentation _for your vehicle type_ to understand the options.
:::

QGC allows users to set some aspects of the landing behaviour, such as the time to disarm after landing and the descent rate (for multicopters only).

![Safety - Land Mode Settings (QGC)](../../assets/qgc/setup/safety/safety_land_mode.png)

## Battery Failsafes

### Battery level failsafe

The battery level failsafe is triggered when the battery capacity drops below battery failsafe level values.
You can configure both the levels and the failsafe actions at each level in QGroundControl.

![Safety - Battery (QGC)](../../assets/qgc/setup/safety/safety_battery.png)

You should set the failsafe levels with `Warn > Failsafe > Emergency` as shown above.
Note that PX4 will warn if the battery drops to the "Warn level" for any of action settings.

The failsafe actions can then be set to one of:

- `0: Warning` — Warn only.

- `2: Land mode` — Land at the "Failsafe level".

- `3: Distance-aware return, Critical level return, Emergency level land` (recommended) — Return mode at the "Failsafe" (critical) level, Land at the "Emergency" level, plus the [distance-aware return failsafe](#distance-aware-return-failsafe).

- `4: Distance-aware return, Critical level return, Emergency level terminate`<Badge type="tip" text="main (PX4 v2.0)" /> — Return mode at the "Failsafe" (critical) level, [Flight termination](#act_term) at the "Emergency" level, plus the [distance-aware return failsafe](#distance-aware-return-failsafe).

  ::: tip
  This option may be preferred for vehicles that have a [parachute](../peripherals/parachute.md), as it enables controlled landing when there is no power at all.

  If it is not available in the setup screen, [set the parameter](../advanced_config/parameters.md) directly to [COM_LOW_BAT_ACT = 4](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT).

:::

- `5: Critical level return, Emergency level land`<Badge type="tip" text="main (PX4 v2.0)" /> — Same as `3`, but without the [distance-aware return failsafe](#distance-aware-return-failsafe) (only warns).

- `6: Critical level return, Emergency level terminate`<Badge type="tip" text="main (PX4 v2.0)" /> — Same as `4`, but without the [distance-aware return failsafe](#distance-aware-return-failsafe) (only warns).

Налаштування та вибрані параметри показані нижче.

| Налаштування                                        | Parameter                                                                                                                                   | Опис                                                                                                                                                                                                                                                                                                     |
| --------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_LOW_BAT_ACT"></a>Failsafe Action         | [COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT) | Warn, Land, or Return and then Land or Terminate when capacity drops below the trigger levels. Options `3` and `4` add distance-aware return.                                                                                                                            |
| <a id="BAT_LOW_THR"></a>Battery Warn Level          | [BAT_LOW_THR](../advanced_config/parameter_reference.md#BAT_LOW_THR)                              | Відсоткова ємність для попереджень (або інших дій).                                                                                                                                                                                                                   |
| <a id="BAT_CRIT_THR"></a>Battery Failsafe Level     | [BAT_CRIT_THR](../advanced_config/parameter_reference.md#BAT_CRIT_THR)                            | Відсоткова ємність для дії Повернення (або інших дій, якщо вибрано одну дію).                                                                                                                                                                                         |
| <a id="BAT_EMERGEN_THR"></a>Battery Emergency Level | [BAT_EMERGEN_THR](../advanced_config/parameter_reference.md#BAT_EMERGEN_THR)                      | Відсоткова ємність для спрацьовування дії Land (негайно).                                                                                                                                                                                                             |
| Minimum Armable State of Charge                     | [COM_ARM_BAT_MIN](../advanced_config/parameter_reference.md#COM_ARM_BAT_MIN) | Prevents arming if the battery state of charge is below the specified value. A negative value (default `-1`) uses `BAT_CRIT_THR`, so arming is blocked at the "Failsafe" (critical) level. `0` disables the check. |
| <a id="BAT1_CAPACITY"></a>Battery Capacity          | [BATn_CAPACITY](../advanced_config/parameter_reference.md#BAT1_CAPACITY)                                               | Capacity for each battery (e.g. `BAT1_CAPACITY`, `BAT2_CAPACITY`).                                                                                                                                                                    |

### Distance-Aware Return Failsafe

The _distance-aware return_ failsafe engages [Return mode](../flight_modes/return.md) when the estimated remaining flight time drops to the time needed to return (in aviation this point is known as "bingo fuel").
Unlike the [battery level failsafe](#battery-level-failsafe), it accounts for how far away the vehicle is: it triggers earlier when the return destination is far away, and later when it is close.

It is enabled by setting [COM_LOW_BAT_ACT](#COM_LOW_BAT_ACT) to `3` or `4`.
With all other options PX4 only warns ("Low remaining flight time, return advised").

PX4 compares:

- The time needed to return, estimated along the current Return mode path (including climb, descent and landing), with the safety margin set by [RTL_TIME_FACTOR](../advanced_config/parameter_reference.md#RTL_TIME_FACTOR) and [RTL_TIME_MARGIN](../advanced_config/parameter_reference.md#RTL_TIME_MARGIN).
- The remaining flight time of the battery with the least time left, if more than one is connected.

With the [battery-aware home priority return type](../flight_modes/return.md#rtl_type_6) (`RTL_TYPE=6`), PX4 uses the lower of the available return time estimates for home and the closest eligible rally point.
The failsafe engages when the remaining battery time reaches that estimate or falls below it.

Once Return mode has been triggered, it is not cancelled if the estimate improves again on the way back.

The remaining flight time comes from the battery:

- Batteries measured by PX4 (analog or digital power modules): computed from the state of charge, the [battery capacity](#BAT1_CAPACITY) (`BATn_CAPACITY`) and the average current.
  The average current starts from [BAT_AVRG_CURRENT](../advanced_config/parameter_reference.md#BAT_AVRG_CURRENT), which should be set to the vehicle's typical in-flight current.
- [Smart batteries](../smart_batteries/index.md): the remaining time reported by the battery (SMBus), or computed from the capacity the battery reports (DroneCAN batteries that send `BatteryInfoAux` or `CBAT`).
  Other DroneCAN batteries only have an estimate if [UAVCAN_SUB_BAT](../advanced_config/parameter_reference.md#UAVCAN_SUB_BAT) is `2` and `BATn_CAPACITY` is set.
- MAVLink batteries ([BATTERY_STATUS](https://mavlink.io/en/messages/common.html#BATTERY_STATUS) sent by another component): the `time_remaining` field of the message.

:::warning
Without a remaining flight time estimate, the distance-aware return failsafe never triggers, and there is no warning either.
This is the case if `BATn_CAPACITY` is not set (the default is `-1`), if a DroneCAN battery sends only `BatteryInfo`, or if a MAVLink battery does not fill in `time_remaining`.
This also applies when there is no valid home position or global position estimate.
It also never triggers with [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE) = 2 or 4 while a valid mission is loaded: these Return types do not estimate the time to follow the mission.
The vehicle is then only protected by the [battery level failsafe](#battery-level-failsafe).
:::

### Battery Count Failsafe

On a vehicle with several batteries, [SYS_HAS_NUM_BAT](../advanced_config/parameter_reference.md#SYS_HAS_NUM_BAT) sets how many batteries must be connected and reporting.
While fewer are present, arming is blocked with "N of M batteries connected", or "Battery N timed out" if a connected battery stopped reporting.
If a battery is lost in flight and the count was met at arming, it is reported as "Battery N timed out" or "Battery N disconnected" and a [critical battery warning](#COM_LOW_BAT_ACT) is raised.
The warning stays until the vehicle is disarmed, even if the battery reports again.

A battery counts if its `battery_status` is connected and was updated within the last 5 seconds.
Every battery publisher counts, whichever driver or link it comes from, and at most 3 batteries are tracked.

### Maximum Flight Time Failsafe

The maximum flight time failsafe ([COM_FLT_TIME_MAX](#COM_FLT_TIME_MAX)) allows you to set a maximum flight time after takeoff, at which the vehicle will automatically enter Return mode (it will also "warn" at 90% of this time).
This is intended for regulations that require a mission to be aborted if it exceeds a set time.
The feature is disabled by default.

| Налаштування                                                     | Parameter                                                                                                                                     | Опис                                                                                                                                                                     |
| ---------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="COM_FLT_TIME_MAX"></a> Maximum flight time failsafe level | [COM_FLT_TIME_MAX](../advanced_config/parameter_reference.md#COM_FLT_TIME_MAX) | Maximum allowed flight time before Return mode will be engaged, in seconds. `-1`: Disabled (default). |

### Battery Check Circuit Breaker

Setting [CBRK_BAT_CHK](../advanced_config/parameter_reference.md#CBRK_BAT_CHK) to `284953` disables the battery checks.
When it is set:

- The battery level is still sent to the ground station.
- PX4 gives no low battery warning, tune or LED indication.
- Arming isn't blocked by a low, missing or faulty battery, or by one with unknown charge.
- The [battery level](#battery-level-failsafe) and [distance-aware return](#distance-aware-return-failsafe) failsafes never trigger.
  The [maximum flight time failsafe](#COM_FLT_TIME_MAX) still works.

Only set it for bench testing without a battery or with a faulty battery monitor.
The HITL and SIH airframes set it by default.

## Manual Control Loss Failsafe

A [Manual Control Loss Failsafe](../config/safety.md#manual-control-loss-failsafe) is triggered after a [manual control loss timeout](#COM_RC_LOSS_T) in which none of the configured [Manual Controllers](../config/manual_control.md) are available.

![Safety - RC Loss (QGC)](../../assets/qgc/setup/safety/safety_rc_loss.png)

The QGCroundControl Safety UI allows you to set the [failsafe action](#failsafe-actions) and [manual control loss timeout](#COM_RC_LOSS_T).
Users that want to disable this failsafe in specific modes can do so using the parameter [COM_RCL_EXCEPT](#COM_RCL_EXCEPT).

:::info
PX4 and the receiver may also need to be configured in order to _detect RC loss_: [Radio Setup > RC Loss Detection](../config/radio.md#rc-loss-detection).
:::

Нижче наведено додаткові (і базові) налаштування параметрів.

| Parameter                                                                                                                                                            | Налаштування                                     | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_RC_LOSS_T"></a>[COM_RC_LOSS_T](../advanced_config/parameter_reference.md#COM_RC_LOSS_T)    | Аварійний режим втрати ручного керування Timeout | Час після отримання останньої встановленої точки від вибраного джерела керування вручну, після якого керування вважається втраченим. This must be kept short because the vehicle will continue to fly using the last known stick position until the timeout triggers.                                                                                                                                                                                                                                                       |
| <a id="COM_FAIL_ACT_T"></a>[COM_FAIL_ACT_T](../advanced_config/parameter_reference.md#COM_FAIL_ACT_T) | Затримка відмови від дії                         | Delay in seconds between failsafe condition being triggered (`COM_RC_LOSS_T`) and failsafe action (Return, Land, Hold). У цьому стані транспортний засіб очікує в режимі утримання на повторне підключення джерела керування вручну. Це може бути встановлено довше для довгих польотів, щоб втрата інтермітентного з'єднання не викликала негайного виклику аварійного режиму. Це може бути рівним нулю, щоб аварійний запобіжник спрацював негайно. |
| <a id="NAV_RCL_ACT"></a>[NAV_RCL_ACT](../advanced_config/parameter_reference.md#NAV_RCL_ACT)                               | Моделювання відмовостійкості                     | Disabled, Loiter, Return, Land, Disarm, Terminate, Hold mode (no failsafe).                                                                                                                                                                                                                                                                                                                                                                                                                                              |
| <a id="COM_RCL_EXCEPT"></a>[COM_RCL_EXCEPT](../advanced_config/parameter_reference.md#COM_RCL_EXCEPT)                      | Виключення втрат RC                              | Set modes in which manual control loss is ignored.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |

### Hold Mode (No Failsafe)

The `Hold mode (no failsafe)` action (`NAV_RCL_ACT = 7`) is a special case that does _not_ enter the failsafe.
Instead, if manual control is lost while actively flying a manual mode (such as Position, Altitude, or Stabilized), the vehicle switches to [Hold mode](../flight_modes_mc/hold.md) as if the user had commanded it: there is no failsafe state and no alarming failsafe notification.
This is intended for operations where a switch to Hold on manual control loss is expected and should not be surfaced as a failsafe (for example when operating multiple drones with one GCS).

If Hold cannot be entered (for example without a valid position estimate), the normal failsafe takes over and escalates from there (Return, Land, Descend, or Terminate as applicable).
Manual control loss in any non-manual (auto/offboard) mode is ignored with this setting.
If another failsafe would fall back to a manual mode while manual control is lost, for example an Offboard loss with [COM_OBL_RC_ACT](../advanced_config/parameter_reference.md#COM_OBL_RC_ACT) set to Position mode, the vehicle switches to Hold instead.

## Втрата каналу зв'язку Failsafe

The Data Link Loss failsafe is triggered if the connection to the last MAVLink ground station like QGroundControl is lost.
Users that want to disable this failsafe in specific modes can do so using the parameter [COM_DLL_EXCEPT](#COM_DLL_EXCEPT).

![Safety - Data Link Loss (QGC)](../../assets/qgc/setup/safety/safety_data_link_loss.png)

Налаштування та вибрані параметри показані нижче.

| Налаштування                                                | Parameter                                                                                                                               | Опис                                                                                  |
| ----------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------- |
| Тайм-аут втрати каналу зв'язку                              | [COM_DL_LOSS_T](../advanced_config/parameter_reference.md#COM_DL_LOSS_T) | Час після втрати з'єднання з даними перед тим, як спрацює запобіжник. |
| Моделювання відмовостійкості                                | [NAV_DLL_ACT](../advanced_config/parameter_reference.md#NAV_DLL_ACT)                          | Вимкнути, Hold mode, Return mode, Land mode, Роззброїти, Завершити.   |
| <a id="COM_DLL_EXCEPT"></a>Mode exceptions for DLL failsafe | [COM_DLL_EXCEPT](../advanced_config/parameter_reference.md#COM_DLL_EXCEPT)                    | Set modes in which data link loss is ignored.                         |

## Аварійний режим "обмеження зони політів"

The _Geofence Failsafe_ is triggered when the drone breaches a "virtual" perimeter.
У найпростішій формі периметр налаштовується як циліндр, центрований навколо домашньої позиції.
If the vehicle moves outside the radius or above the altitude the specified _Failsafe Action_ will trigger.

Note that the failsafe action will only trigger once the vehicle has already breached the geofence.
If a horizontal boundary must not be crossed, for safety or legal reasons, configure a [Contingency Geofence](#contingency-geofence).
It triggers its own action, for example `Hold`, before the vehicle reaches the geofence.

![Safety - Geofence (QGC)](../../assets/qgc/setup/safety/safety_geofence.png)

:::tip
PX4 separately supports more complicated Geofence geometries with multiple arbitrary polygonal and circular inclusion and exclusion areas: [Flying > Geofence](../flying/geofence.md).
:::

The settings and underlying [geofence parameters](../advanced_config/parameter_reference.md#geofence) are shown below.

| Налаштування                 | Parameter                                                                                                                                   | Опис                                                                                              |
| ---------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| Дії у випадку порушення      | [GF_ACTION](../advanced_config/parameter_reference.md#GF_ACTION)                                                       | None, Попередження, Режим утримання, Режим повернення, Припинити, Посадка.        |
| Максимальний радіус          | [GF_MAX_HOR_DIST](../advanced_config/parameter_reference.md#GF_MAX_HOR_DIST) | Горизонтальний радіус циліндра геозони. Геозона вимкнена, якщо 0. |
| Макс. висота | [GF_MAX_VER_DIST](../advanced_config/parameter_reference.md#GF_MAX_VER_DIST) | Висота циліндра геозони. Геозона вимкнена, якщо 0.                |

:::info
Setting `GF_ACTION` to terminate will kill the vehicle on a breach of the fence.
Due to the inherent danger of this, this function is disabled using [CBRK_FLIGHTTERM](#CBRK_FLIGHTTERM), which needs to be reset to 0 to really shut down the system.
:::

When a breach ends, for example because the vehicle is back inside, PX4 reports `Emergency geofence breach ended`.
Nothing is reported with `GF_ACTION` set to `None`, or while the vehicle is disarmed.
While the vehicle holds after a geofence breach, the breach stays active, even if a fixed-wing loiter circle crosses back inside on every orbit.
It ends once the vehicle is inside after you have switched to another mode or sent it a new target, for example with _Go to location_.

Також застосовуються наступні налаштування, але вони не відображаються в інтерфейсі QGC.

| Налаштування                                                       | Parameter                                                                                         | Опис                                                                                                        |
| ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| <a id="GF_SOURCE"></a>Geofence source                              | [GF_SOURCE](../advanced_config/parameter_reference.md#GF_SOURCE)             | Встановіть, чи джерело позиції є оціненою глобальною позицією або прямо з пристрою GPS.     |
| <a id="CBRK_FLIGHTTERM"></a>Circuit breaker for flight termination | [CBRK_FLIGHTTERM](../advanced_config/parameter_reference.md#CBRK_FLIGHTTERM) | Увімкнення/вимкнення дії припинення польоту (за замовчуванням вимкнено). |

### Contingency Geofence

<Badge type="tip" text="main (PX4 v2.0)" />

A contingency geofence is a second boundary at a horizontal margin inside the geofence, with its own failsafe action.
The vehicle reaches it first, so it can for example hold at the contingency geofence, and only terminate if it still crosses the geofence.

The two geofences are named after the volumes of the [SORA](http://jarus-rpas.org/wp-content/uploads/2024/06/SORA-v2.5-Main-Body-Release-JAR_doc_25.pdf) framework, which many countries use to approve complex operations:

- The **contingency geofence** is the horizontal boundary of the flight geography.
  A vehicle that leaves it carries out a contingency procedure, for example it holds or returns.
- The **emergency geofence** is the geofence described above, with the action `GF_ACTION`.
  It is the outer boundary of the contingency volume: a vehicle that leaves it carries out an emergency procedure, typically flight termination.

Use a contingency geofence where the emergency geofence must not be crossed, or where its action has to be severe.

#### Contingency Geofence Setup

The contingency geofence is off while the margin is 0 (the default).

| Налаштування                | Parameter                                                                                                                                     | Опис                                                                                              |
| --------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| Contingency geofence action | [GF_CONT_ACTION](../advanced_config/parameter_reference.md#GF_CONT_ACTION)                          | None, Warning, Hold mode (default), Return mode, or Land mode. |
| Contingency geofence margin | [GF_CONT_H_MARGIN](../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN) | Horizontal distance from the emergency geofence. Disabled if 0.   |

The margin applies to the maximum distance from Home ([GF_MAX_HOR_DIST](../advanced_config/parameter_reference.md#GF_MAX_HOR_DIST)) and to every inclusion and exclusion area of the [Geofence Plan](../flying/geofence.md#geofence-plan): the vehicle breaches the contingency geofence once it comes closer to one of them than `GF_CONT_H_MARGIN`.
The maximum altitude ([GF_MAX_VER_DIST](../advanced_config/parameter_reference.md#GF_MAX_VER_DIST)) has no contingency geofence.

`GF_CONT_H_MARGIN` is only available on flight controllers that [check the mission flight path](#mission-feasibility-checks) against the geofence (not on `px4_fmu-v2`, for example).
The others have no contingency geofence.

![Top view of an emergency geofence with the contingency geofence at the distance GF_CONT_H_MARGIN inside it: a fixed-wing vehicle that comes closer to the emergency geofence than the margin holds and loiters there, instead of flying on and breaching it](../../assets/config/safety/contingency_geofence_margin.svg)

The margin has to leave the vehicle enough room to stop or turn around before the emergency geofence.
It should be at least:

- Fixed-wing: The loiter radius ([NAV_LOITER_RAD](../advanced_config/parameter_reference.md#NAV_LOITER_RAD)).
- Multicopter: The nominal stopping distance (`v^2 / 2a` with `v`=[MPC_XY_VEL_MAX](../advanced_config/parameter_reference.md#MPC_XY_VEL_MAX) and `a`=[MPC_ACC_HOR](../advanced_config/parameter_reference.md#MPC_ACC_HOR)).
  Allow additional distance for the acceleration ramp ([MPC_JERK_AUTO](../advanced_config/parameter_reference.md#MPC_JERK_AUTO)).

Use a margin above these nominal values to account for possible tailwind, position uncertainty, attitude tracking delay, etc.

:::info
PX4 does not check the setup:

- The contingency geofence action should be the milder of the two.
  It has no `Terminate`, which is left to the emergency geofence.
- If the margin leaves no room inside `GF_MAX_HOR_DIST` or inside an inclusion area, the contingency geofence is breached everywhere.
- As for the emergency geofence, a mission that is already uploaded is not checked again when these parameters change, also not while it is being flown.
  It is checked again when Mission mode is activated, or when the mission or the Geofence Plan is uploaded.
- A geofence plan is not rejected because of the contingency geofence, for example when Home or the vehicle lies within the margin.
  If the vehicle is already outside the contingency geofence when the plan is uploaded or a parameter changes, the action is triggered at once.
- As for the emergency geofence, rally points are not checked against the contingency geofence.
  Keep them inside it: a vehicle that returns to a rally point within the margin triggers the contingency geofence action on the way there.

:::

#### Contingency Geofence Behaviour

When the vehicle breaches the contingency geofence:

- The contingency geofence action is triggered, in all flight modes.
  With `None` nothing is triggered and arming is not denied, as with `GF_ACTION` set to `None`.
  With `Hold` the vehicle holds where it breached the contingency geofence, in the same way as after an emergency geofence breach (a fixed-wing vehicle loiters around that position).
  A vehicle that was already loitering when it breached keeps its loiter centre.
  Switch to another mode to take over.
  The action is triggered again the next time the vehicle breaches the contingency geofence.
- Arming is denied.
- When the breach ends, PX4 reports `Contingency geofence breach ended`, in the same way as for the emergency geofence.
- If the vehicle breaches the emergency geofence as well, the more severe of the two actions is taken, as for other failsafes.
  This also applies after you have taken over.
  If both actions are `Hold`, a vehicle that is still holding after the contingency geofence breach keeps that hold position.
  Example: a fixed-wing vehicle loiters where it breached the contingency geofence, and its loiter circle crosses the emergency geofence.
  Holding again where it crosses would only move the loiter circle further out.

PX4 also keeps planned flight inside the contingency geofence:

- A mission is rejected if one of its positions, a leg between positions or a fixed-wing loiter circle comes closer to the emergency geofence than the margin.
- The target of a _Go to location_ ([reposition](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_REPOSITION)) or of an altitude change, and the centre of a fixed-wing orbit or figure-eight, is refused if it lies outside the contingency geofence (unless the action is `None` or `Warning`).
  As for the emergency geofence, only the target is checked, not the path to it or the loiter circle around it.
  An altitude change keeps the vehicle's position, so it is refused while the vehicle is outside the contingency geofence: send the vehicle back inside first.
- [Return mode](../flight_modes/return.md#geofence_awareness) plans its route around the Geofence Plan with the margin added.

## Position Estimation Failsafes

This section describes failsafes related to the quality of the vehicle's position estimate.

### Position Loss Failsafe

The _Position Loss Failsafe_ is triggered if the quality of the PX4 position estimate falls below acceptable levels (this might be caused by GPS loss) while in a mode that requires an acceptable position estimate.

### Position Loss Failsafe Trigger

The position loss failsafe triggers if the position estimate becomes _invalid_. There are two mechanisms in PX4 to invalidate the position estimate:

- A timeout since the last sensor data was fused that provides direct speed or horizontal position measurements.
  - Sensors that fall into that category are: GNSS, optical flow, airspeed, VIO, auxiliary global position.
- The estimated horizontal position inaccuracy exceeds the threshold [COM_POS_LOW_EPH](../advanced_config/parameter_reference.md#COM_POS_LOW_EPH)
  - This check is only done on hovering systems (rotary-wing vehicles or VTOLs in hover phase). For fixed-wing vehicles, refer to the [Position Accuracy Low](#position-accuracy-low-failsafe) section.

The relevant parameters shown below.

| Parameter                                                                                                                                                            | Опис                                                                                                                                                                                                                           |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="EKF2_NOAID_TOUT"></a>[EKF2_NOAID_TOUT](../advanced_config/parameter_reference.md#EKF2_NOAID_TOUT)                   | Maximum inertial dead-reckoning time, so the time after the last data sample was received of any sensor that constrains the velocity drift [microseconds]. |
| <a id="COM_POS_FS_EPH"></a>[COM_POS_FS_EPH](../advanced_config/parameter_reference.md#COM_POS_FS_EPH) | Horizontal position error threshold for hovering vehicles (Multicopters and VTOLs in hover). Fixed-wing vehicles have this value set to infinity.                           |

### Position Loss Failsafe Action

Multicopters flying in a position-dependent manual mode, such as [Position mode](../flight_modes_mc/position.md), will switch to [Altitude mode](../flight_modes_mc/altitude.md) if a height estimate is available, and otherwise [Stabilized mode](../flight_modes_mc/manual_stabilized.md).

If manual control is lost as well, or in autonomous modes, PX4 instead attempts _Return mode_ (needs a valid global position and home position), falling back to _Land mode_ (needs a local position estimate), and finally to [Descend mode (MC)](../flight_modes_mc/descend.md) if no position estimate is available at all.

Fixed-wing planes flying in a position-dependent manual mode, such as [Cruise mode](../flight_modes_fw/cruise.md), will similarly switch to [Altitude mode](../flight_modes_fw/altitude.md) if a height estimate is available, and otherwise [Stabilized mode](../flight_modes_fw/stabilized.md).
If manual control is lost as well, or in autonomous modes, PX4 again attempts _Return mode_, falling back to _Land mode_, and finally to [Descend mode (FW)](../flight_modes_fw/descend.md).
In [Descend mode (FW)](../flight_modes_fw/descend.md), the vehicle first loiters — circling with a constant roll angle ([FW_GPSF_R](../advanced_config/parameter_reference.md#FW_GPSF_R)) at the current altitude — for [FW_GPSF_LT](../advanced_config/parameter_reference.md#FW_GPSF_LT) seconds, before descending.

VTOLs follow the fixed-wing behaviour above, unless configured to land in hover ([NAV_FORCE_VT](../advanced_config/parameter_reference.md#NAV_FORCE_VT)), in which case they instead first transition to hover and then follow the multicopter behaviour.

<Badge type="tip" text="main (PX4 v2.0)" />You can set [COM_POS_FS_ACT](#COM_POS_FS_ACT) to `Terminate` to engage [Flight termination](#act_term) instead of Descend mode.
This is is intended for unpiloted vehicles that carry a parachute.

Відповідними параметрами є:

| Parameter                                                                                                                                                            | Опис                                                                                                                                                                                                                                 |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="COM_POS_FS_ACT"></a>[COM_POS_FS_ACT](../advanced_config/parameter_reference.md#COM_POS_FS_ACT) | <Badge type="tip" text="main (PX4 v2.0)" /> Action when the failsafe would otherwise Descend. `0`: Descend if possible (default), `1`: Terminate. |
| <a id="FW_GPSF_LT"></a>[FW_GPSF_LT](../advanced_config/parameter_reference.md#FW_GPSF_LT)                                  | Fixed-wing only: Loiter time (waiting at current altitude for position estimation recovery before starting to descend). Установіть значення 0 для відключення.    |
| <a id="FW_GPSF_R"></a>[FW_GPSF_R](../advanced_config/parameter_reference.md#FW_GPSF_R)                                     | Фіксований кут крену/кочення під час кілочення.                                                                                                                                                                      |
| <a id="NAV_FORCE_VT"></a>[NAV_FORCE_VT](../advanced_config/parameter_reference.md#NAV_FORCE_VT)                            | If true, force VTOL takeoff and landing, even in `Descend` failsafe.                                                                                                                                                 |

### Position Accuracy Low Failsafe

In Fixed-wing, the position estimate is never strictly invalidated as long as we have a horizontal aiding source, such as an airspeed sensor. In that case, a separate failsafe can be configured that triggers if the position estimate inacuraccy exceeds the threshold [COM_POS_LOW_EPH](../advanced_config/parameter_reference.md#COM_POS_LOW_EPH). The failsafe action is taken if the vehicle is in mission or hold mode, otherwise it is only a warning. Відповідними параметрами є:

| Parameter                                                                                                                                                               | Опис                                                                                                                                               |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_POS_LOW_EPH"></a>[COM_POS_LOW_EPH](../advanced_config/parameter_reference.md#COM_POS_LOW_EPH) | Position inaccuracy threshold above which COM_POS_LOW_ACT is taken. |
| <a id="COM_POS_LOW_ACT"></a>[COM_POS_LOW_ACT](../advanced_config/parameter_reference.md#COM_POS_LOW_ACT) | Failsafe action taken when position inaccuracy is above configured threshold.                                                      |

Note that if there is no horizontal aiding source anymore, the position estimate is invalidated after `EKF2_NOAID_TOUT`, and the standard position loss failsafe applies.

### GNSS Check Failsafe

<Badge type="tip" text="PX4 v1.18" />

Triggers on either of:

- **Count drop**: receivers with a 3D fix drop below [SYS_HAS_NUM_GNSS](#SYS_HAS_NUM_GNSS). No failsafe action when `SYS_HAS_NUM_GNSS=0` (default).
- **Position divergence**: a receiver disagrees with the selected one by more than [COM_GNSS_H_MAX](#COM_GNSS_H_MAX) horizontally or [COM_GNSS_V_MAX](#COM_GNSS_V_MAX) vertically, after their antenna positions ([SENS_GNSS0_OFFX/Y/Z](../advanced_config/parameter_reference.md#SENS_GNSS0_OFFX), [SENS_GNSS1_OFFX/Y/Z](../advanced_config/parameter_reference.md#SENS_GNSS1_OFFX)). Only triggers a failsafe action if `SYS_HAS_NUM_GNSS=2`.
  Swapped antennas are detected with a limit below twice the antenna separation and a heading that doesn't come from these two receivers.
  Until the heading is aligned, a limit that low also reports a divergence.
  Before arming a divergence is reported at once and clears after 2 s of agreement. In flight it has to persist for 2 s.

At least a warning is emitted, additional failsafe actions can be configured using [COM_GNSSLOSS_ACT](#COM_GNSSLOSS_ACT).
Loss of a single GPS when none are required is handled by other GPS health checks.

When `COM_GNSSLOSS_ACT` is set to `Warning`, both triggers produce a warning only and never block arming.
When set to `Warning, block arming`, both triggers block arming and only produce a warning in flight.
When set to `Return`, `Land`, or `Terminate`, both triggers block arming and fire the configured in-flight failsafe action (subject to the `SYS_HAS_NUM_GNSS` condition above).
If the failure clears during the [COM_FAIL_ACT_T](#COM_FAIL_ACT_T) Hold, `Return` and `Land` are skipped and the vehicle continues in its previous mode (e.g. the mission resumes).
Once `Return` or `Land` has started, it continues even if the GNSS failure clears.

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                                                                                                                                                                         |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="SYS_HAS_NUM_GNSS"></a>[SYS_HAS_NUM_GNSS](../advanced_config/parameter_reference.md#SYS_HAS_NUM_GNSS) | Number of usable GNSS receivers required. If two are required then they also need to be consistent.                                                                                                                                                                                                          |
| <a id="COM_GNSSLOSS_ACT"></a>[COM_GNSSLOSS_ACT](../advanced_config/parameter_reference.md#COM_GNSSLOSS_ACT)                      | Failsafe action when a GNSS failure is detected. `0`: Warning only (default), `1`: Return, `2`: Land, `3`: Terminate, `4`: Warning, block arming. Values above Warning also block arming. |
| <a id="COM_GNSS_H_MAX"></a>[COM_GNSS_H_MAX](../advanced_config/parameter_reference.md#COM_GNSS_H_MAX)       | Horizontal disagreement between two receivers above which they diverge (default 5 m).                                                                                                                                                                                                                     |
| <a id="COM_GNSS_V_MAX"></a>[COM_GNSS_V_MAX](../advanced_config/parameter_reference.md#COM_GNSS_V_MAX)       | Vertical disagreement between two receivers above which they diverge (default 10 m).                                                                                                                                                                                                                      |

## Аварійний режим втрати управління з пульта

The _Offboard Loss Failsafe_ is triggered if the offboard link is lost while under [Offboard control](../flight_modes/offboard.md).

Відповідні параметри наведено нижче:

| Parameter                                                                                                                                 | Опис                                                                                        |
| ----------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| [COM_OF_LOSS_T](../advanced_config/parameter_reference.md#COM_OF_LOSS_T)   | Затримка після втрати зовнішнього з'єднання перед спрацюванням запобіжника. |
| [COM_OBL_RC_ACT](../advanced_config/parameter_reference.md#COM_OBL_RC_ACT) | Flight mode to switch to if offboard control is lost.                       |

## Аварійний режим уникнення трафіку

The Traffic Avoidance Failsafe allows PX4 to respond to [cooperative traffic reports](../peripherals/adsb_flarm.md).
The action parameters depend on the conflict model selected when the firmware is built.

Відповідні параметри наведено нижче:

| Parameter                                                                                                                                     | Опис                                                         |
| --------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------ |
| [DAA_EN](../advanced_config/parameter_reference.md#DAA_EN)                                                               | Enables or disables Detect and Avoid.        |
| [NAV_TRAFF_AVOID](../advanced_config/parameter_reference.md#NAV_TRAFF_AVOID)                        | Action for the Crosstrack model.             |
| [DAA_LVL_LOW_ACT](../advanced_config/parameter_reference.md#DAA_LVL_LOW_ACT)   | F3442-mode action for a `LOW` conflict.      |
| [DAA_LVL_MED_ACT](../advanced_config/parameter_reference.md#DAA_LVL_MED_ACT)   | F3442-mode action for a `MEDIUM` conflict.   |
| [DAA_LVL_HIGH_ACT](../advanced_config/parameter_reference.md#DAA_LVL_HIGH_ACT) | F3442-mode action for a `HIGH` conflict.     |
| [DAA_LVL_CRIT_ACT](../advanced_config/parameter_reference.md#DAA_LVL_CRIT_ACT) | F3442-mode action for a `CRITICAL` conflict. |

All action parameters use `Disabled`, `Warn only`, `Return mode`, `Land mode`, `Position Hold mode`, and `Terminate`.
See [Detect and Avoid](../advanced_features/detect_and_avoid.md) for conflict-model and action-transition details.

## Remote ID Failsafe

<Badge type="tip" text="PX4 v1.18" />

The Remote ID failsafe is triggered when the [Remote ID (Open Drone ID)](../peripherals/remote_id.md) module is not detected or reports as unhealthy while the vehicle is armed.

The failsafe action and arming behaviour are both configured by the `COM_ARM_ODID` parameter:

| Parameter                                                                                                                                 | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| ----------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_ARM_ODID"></a>[COM_ARM_ODID](../advanced_config/parameter_reference.md#COM_ARM_ODID) | Remote ID arming check and in-flight failsafe. `0`: Disabled (default), `1`: Warning only, `2`: Error only (prevents arming), `3`: Return, `4`: Land, `5`: Terminate.<br><br>On failsafe:<br>- `Error`, `Return`, `Land` and `Terminate` prevent arming.<br>- `Return`, `Land` and `Terminate` start the associated action/mode when airborne. |

## Parachute Health Failsafe

<Badge type="tip" text="PX4 v1.18" />

The parachute health failsafe is triggered when a [MAVLink parachute](../peripherals/parachute.md) system is missing or unhealthy while the vehicle is armed or airborne.

| Parameter                                                                                                               | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| ----------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_PARACHUTE"></a>[COM_PARACHUTE](../advanced_config/parameter_reference.md#COM_PARACHUTE) | Parachute system monitoring and failsafe action.<br>`0`: Disabled (default), `1`: [Warning](#act_warn), `2`: Error, `3`: [Return](#act_return), `4`: [Land](#act_land).<br><br>- `Warning` warns with a failing check but does not prevent arming.<br>- `Error`, `Return` and `Land` prevent arming with a failing check.<br>- [Return](#act_return) and [Land](#act_land) start the associated action when a failure happens in-flight. |

## Запобіжник Quad-chute

Аварійний режим для випадку, коли БЛА типу VTOL більше не може летіти у режимі фіксованого крила, наприклад, через відмову тягового мотора, датчика швидкості повітря або керованої поверхні.
If the failsafe is triggered, the vehicle will immediately switch to multicopter mode and execute the action defined in parameter [COM_QC_ACT](#COM_QC_ACT).

After a quad-chute, Mission and VTOL Takeoff mode no longer command forward transitions, as the next one would likely fail too: they skip them and fly on in multicopter mode, which has much less range.
A forward transition commanded by the pilot or ground station allows them again; otherwise this lasts until the vehicle is rebooted.

:::info
The quad-chute can also be triggered by sending a MAVLINK [MAV_CMD_DO_VTOL_TRANSITION](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_VTOL_TRANSITION) message with `param2` set to `1`.
As this is not caused by a failure, it only switches to multicopter mode, without executing [COM_QC_ACT](#COM_QC_ACT) or requiring a reboot before the next arming.
:::

Параметри, які контролюють те, коли спрацює квадро-шнур, перераховані в таблиці нижче.

| Parameter                                                                                                                                                                                       | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_QC_ACT"></a>[COM_QC_ACT](../advanced_config/parameter_reference.md#COM_QC_ACT)                                                             | Дія чотирьох канатів після переходу на польот на багатокоптер. Can be set to: [Warning](#act_warn), [Return](#act_return), [Land](#act_land), [Hold](#act_hold).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| <a id="VT_FW_QC_HMAX"></a>[VT_FW_QC_HMAX](../advanced_config/parameter_reference.md#VT_FW_QC_HMAX)                               | Максимальна висота квадрокута, нижче якої не спрацьовує аварійний відпуск квадрокута. Це запобігає швидкому спуску квадрокутника на велику висоту, що може розрядити батарею (і саме це може спричинити крах). Висота є відносною до землі, дому або місцевого походження (за вподобанням, в залежності від доступності).                                                                                                                                                                                                                                                                                                                                                                                                                                      |
| <a id="VT_QC_ALT_LOSS"></a>[VT_QC_ALT_LOSS](../advanced_config/parameter_reference.md#VT_QC_ALT_LOSS)                            | Uncommanded descent quad-chute altitude threshold.<br><br>In altitude controlled modes, such as [Hold mode](../flight_modes_fw/hold.md), [Cruise mode](../flight_modes_fw/cruise.md), [Altitude mode](../flight_modes_fw/altitude.md), or [Mission mode](../flight_modes_fw/mission.md), a vehicle should track its current "commanded" altitude setpoint. Запускається аварійний парашут у випадку, якщо транспортний засіб падає надто далеко нижче заданої точки (на величину, визначену в цьому параметрі).<br><br>Зверніть увагу, що аварійний парашут запускається лише у випадку, якщо транспортний засіб постійно втрачає висоту нижче заданої точки; він не запускається, якщо задана точка висоти зростає швидше, ніж може рухатися транспортний засіб. |
| <a id="VT_QC_T_ALT_LOSS"></a>[VT_QC_T_ALT_LOSS](../advanced_config/parameter_reference.md#VT_QC_T_ALT_LOSS) | Поріг втрати висоти для спрацьовування квадропарашута під час переходу VTOL до польоту на фіксованому крилі. Quad-chute спрацьовує, якщо транспортний засіб падає на таку висоту нижче своєї початкової висоти перед завершенням переходу.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| <a id="VT_FW_MIN_ALT"></a>[VT_FW_MIN_ALT](../advanced_config/parameter_reference.md#VT_FW_MIN_ALT)                               | Minimum height above the local estimator origin for fixed-wing flight (not above Home or terrain). In fixed-wing flight, dropping below this height can trigger a quad-chute.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| <a id="VT_FW_QC_R"></a>[VT_FW_QC_R](../advanced_config/parameter_reference.md#VT_FW_QC_R)                                        | Абсолютний поріг обертання для спрацьовування квадро-шнура в режимі FW.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                              |
| <a id="VT_FW_QC_P"></a>[VT_FW_QC_P](../advanced_config/parameter_reference.md#VT_FW_QC_P)                                        | Абсолютний поріг чутливості для виклику квадро-шлюзу у режимі FW.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| <a id="VT_EF_TIME"></a>[VT_EF_TIME](../advanced_config/parameter_reference.md#VT_EF_TIME)                                                             | Pusher failure detection time for standard VTOLs using pusher assist ([VT\_FWD\_THRUST\_EN][VT_FWD_THRUST_EN]). In multicopter mode, the failure detection triggers if, for this time, the pusher assist throttle is above [VT\_EF\_THROT][VT_EF_THROT] but the forward velocity stays more than [VT\_EF\_VEL\_ERR][VT_EF_VEL_ERR] below its setpoint. It blocks front transitions until reboot. A working pusher that cannot keep up, as in a strong headwind, may be reported too. A failure is only detected once pusher assist is needed. Prior to detection, a front transition will still be executed but fail. Set to 0 to disable; in flight this allows front transitions again.                                                                                                                                                            |

[VT_FWD_THRUST_EN]: ../advanced_config/parameter_reference.md#VT_FWD_THRUST_EN
[VT_EF_THROT]: ../advanced_config/parameter_reference.md#VT_EF_THROT
[VT_EF_VEL_ERR]: ../advanced_config/parameter_reference.md#VT_EF_VEL_ERR

### Pusher Failure Detection Tuning

First estimates for the pusher failure detection parameters:

- [VT\_EF\_THROT][VT_EF_THROT]: about 80% of the highest pusher assist throttle, `VT_FWD_THRUST_SC * (sin(VT_PITCH_MIN) + sin(MPC_TILTMAX_AIR))` (at most 0.9).
  With the defaults this is `0.7 * (sin(0°) + sin(45°)) = 0.49`, which gives the default of 0.4.
- [VT\_EF\_VEL\_ERR][VT_EF_VEL_ERR]: below the speed of your multicopter legs, as a failed pusher leaves the vehicle far below its velocity setpoint.
- [VT_EF_TIME](#VT_EF_TIME): longer than the gusts and accelerations of normal flight.

To check them in flight:

1. Set [SYS_FAILURE_EN](../advanced_config/parameter_reference.md#SYS_FAILURE_EN) and [CA_FAILURE_MODE](../advanced_config/parameter_reference.md#CA_FAILURE_MODE) to 1 for the test (motor failure injection requires both), and back to 0 afterwards.
2. Fly a multicopter leg with pusher assist at your usual speed and at a safe altitude, for example in a mission.
3. Stop the pusher with `failure motor wrong -i <n>` (see [System Failure Injection](../debug/failure_injection.md)), where `<n>` is the motor number of the pusher in the [actuator configuration](../config/actuators.md).
   A pusher failure should be reported `VT_EF_TIME` after the vehicle has slowed down.
4. In the [flight log](../log/flight_log_analysis.md), check that after the failure the pusher assist throttle (`vehicle_thrust_setpoint` instance 0, `xyz[0]`) rises above `VT_EF_THROT`, and the forward velocity (along the heading) falls more than `VT_EF_VEL_ERR` below its setpoint (`vx` and `vy` of `vehicle_local_position` and `vehicle_local_position_setpoint`).
   The position controller does not always demand the full `MPC_TILTMAX_AIR` tilt, especially when it is large, so the pusher assist throttle can stay below the estimate.

In the logs of normal flights, including flights in the strongest wind you fly in, both conditions should only hold together for much less than `VT_EF_TIME`.

## High Wind Failsafe

The high wind failsafe can trigger a warning and/or other mode change when the wind speed exceeds the warning and maximum wind-speed threshold values.
The relevant parameters are listed in the table below.

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="COM_WIND_MAX"></a>[COM_WIND_MAX](../advanced_config/parameter_reference.md#COM_WIND_MAX)                                  | Wind speed threshold that triggers failsafe action, in m/s ([COM_WIND_MAX_ACT](#COM_WIND_MAX_ACT)).                                                                                                                                                                                                                                                                                |
| <a id="COM_WIND_MAX_ACT"></a>[COM_WIND_MAX_ACT](../advanced_config/parameter_reference.md#COM_WIND_MAX_ACT) | High wind failsafe action (following [COM_WIND_MAX](#COM_WIND_MAX) trigger). Can be set to: `0`: None (Default), `1`: [Warning](#act_warn), `2`: [Hold](#act_hold), `3`: [Return](#act_return), `4`: [Terminate](#act_term), `5`: [Land](#act_land). |
| <a id="COM_WIND_WARN"></a>[COM_WIND_WARN](../advanced_config/parameter_reference.md#COM_WIND_WARN)                               | Wind speed threshold that triggers periodic failsafe warning.                                                                                                                                                                                                                                                                                                                                                                                                        |

## Виявлення відмов

The failure detector allows a vehicle to take protective actions if it unexpectedly flips, detects a motor failure, or if it is notified by an external failure detection system.

During **flight**, the failure detector can be used to trigger [flight termination](../advanced_config/flight_termination.md) if failure conditions are met, which may then launch a [parachute](../peripherals/parachute.md) or perform some other action.

:::info
Acting on a detected failure during flight is deactivated by default (enable by setting the parameter: [CBRK_FLIGHTTERM=0](#CBRK_FLIGHTTERM)).
:::

During **takeoff** the failure detector [attitude trigger](#attitude-trigger) invokes the [disarm action](#act_disarm) if the vehicle flips (disarm kills the motors but, unlike flight termination, will not launch a parachute or perform other failure actions).
Note that this check is _always enabled on takeoff_, irrespective of the `CBRK_FLIGHTTERM` parameter.

Each trigger only runs in flight modes that control what it compares against, as described in the sections below.

### Altitude Loss Trigger {#altitude-loss-trigger}

<Badge type="tip" text="PX4 v1.18" /> <Badge type="tip" text="MC, VTOL only" />

The failure detector can be configured to trigger if a rotary-wing vehicle loses too much altitude while in a flight mode that controls the climb rate (such as [Position mode](../flight_modes_mc/position.md), [Altitude mode](../flight_modes_mc/altitude.md) or missions, but not [Stabilized mode](../flight_modes_mc/manual_stabilized.md) or [Acro mode](../flight_modes_mc/acro.md)).

If the vehicle descends more than [FD_ALT_LOSS](#FD_ALT_LOSS) metres below its reference altitude, [flight termination](../advanced_config/flight_termination.md) is triggered, which may deploy a [parachute](../peripherals/parachute.md).
The reference altitude depends on what the vehicle is commanded to do:

- With an altitude setpoint (for example when holding altitude or flying a mission), the reference is the highest altitude reached while below the setpoint.
- Without an altitude setpoint but with a commanded vertical speed (for example while the pilot moves the throttle stick), the reference is the highest altitude reached.
  It is only lowered at the commanded descent rate plus a 2 m/s margin, so altitude loss is detected while climbing, holding or descending manually, without triggering on a commanded descent.
  A commanded climb never raises the reference above the altitude actually reached, so a vehicle that climbs slower than commanded (or cannot climb at all) does not trigger, as long as it does not lose altitude.

| Parameter                                                                                                                                                         | Опис                                                                                                                                                                                                                                 |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="FD_ALT_LOSS"></a>[FD_ALT_LOSS](../advanced_config/parameter_reference.md#FD_ALT_LOSS)                            | Altitude loss threshold (m). Flight termination is triggered when the vehicle drops this far below the reference altitude. Установіть значення 0 для відключення. |
| <a id="FD_ALT_LOSS_T"></a>[FD_ALT_LOSS_T](../advanced_config/parameter_reference.md#FD_ALT_LOSS_T) | Time (s) the vehicle must remain below the threshold before flight termination is triggered.                                                                                                      |

### Тригер висоти

The failure detector can be configured to trigger if the vehicle tilt deviates from the attitude setpoint by more than a predefined angle, in any direction, for longer than a specified time.
Without a recent attitude setpoint, for example on rovers, the tilt away from level is checked instead.
Before arming the attitude setpoint is level, so a vehicle lying on its side or upside down cannot arm.
The check only runs in modes that control attitude, so it is not active in [Acro mode (MC)](../flight_modes_mc/acro.md), [Acro mode (FW)](../flight_modes_fw/acro.md) and [Manual mode (FW)](../flight_modes_fw/manual.md).
Because the error is relative to the setpoint, a commanded flip, for example by an external mode, does not trigger it.
It is paused for the first 5 seconds after a VTOL switches to multicopter mode without back-transition, i.e. a [quad-chute](#quad-chute-failsafe) or an aborted front transition, while the vehicle recovers from fixed-wing flight.

Відповідні параметри наведено нижче:

| Parameter                                                                                                                                                               | Опис                                                                                                                                                                                 |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="CBRK_FLIGHTTERM"></a>[CBRK_FLIGHTTERM](../advanced_config/parameter_reference.md#CBRK_FLIGHTTERM)                                           | Вимикач відключення польоту. Скасуйте з 121212 (типово), щоб увімкнути завершення польоту через виявлення відмови або втрату FMU. |
| <a id="FD_TILT_ERROR"></a>[FD_TILT_ERROR](../advanced_config/parameter_reference.md#FD_TILT_ERROR)                            | Maximum allowed tilt error (in degrees).                                                                                                          |
| <a id="FD_TILT_ERROR_T"></a>[FD_TILT_ERROR_T](../advanced_config/parameter_reference.md#FD_TILT_ERROR_T) | Time to exceed [FD_TILT_ERROR](#FD_TILT_ERROR) for failure detection (default 1s).                      |

### Rate Tracking Trigger

<Badge type="tip" text="main (PX4 v2.0)" />

The failure detector can be configured to trigger if the vehicle does not follow its roll and pitch rate setpoint.
This is the case, for example, when the vehicle has crashed and lies on the ground with the motors still running, or when it has lost a motor.
It does not require ESC telemetry, and can trigger before the vehicle reaches the limits of the [attitude trigger](#attitude-trigger).

The check triggers if the combined roll and pitch rate error stays above [FD_RATE_ERR](#FD_RATE_ERR) for longer than [FD_RATE_ERR_T](#FD_RATE_ERR_T), and then causes the same action as the attitude trigger.
Yaw is not checked, because a multicopter gives up yaw control first when its motors saturate, and many fixed-wing vehicles have little or no yaw control.

It is not checked while the vehicle is landed or in a VTOL transition.
Like the [attitude trigger](#attitude-trigger), it is paused for the first 5 seconds after a VTOL switches to multicopter mode without back-transition.
Unlike the attitude trigger it also runs in Acro mode ([MC](../flight_modes_mc/acro.md), [FW](../flight_modes_fw/acro.md)), where the rate setpoint comes directly from the sticks, so the threshold and [FD_RATE_ERR_T](#FD_RATE_ERR_T) must also tolerate the rate error of fast stick inputs.

The check is disabled by default.
The threshold must be above the rate error seen in normal aggressive flight, which can be read from the rate setpoint and angular velocity in a flight log.
It must also be below the roll and pitch rate limits to detect a vehicle that cannot rotate (for example one pinned on the ground after a crash), because the rate setpoint, and therefore the error of a vehicle that does not rotate, is limited to those values.
These are [MC_ROLLRATE_MAX](../advanced_config/parameter_reference.md#MC_ROLLRATE_MAX) and [MC_PITCHRATE_MAX](../advanced_config/parameter_reference.md#MC_PITCHRATE_MAX) for multicopters, and [FW_R_RMAX](../advanced_config/parameter_reference.md#FW_R_RMAX), [FW_P_RMAX_POS](../advanced_config/parameter_reference.md#FW_P_RMAX_POS) and [FW_P_RMAX_NEG](../advanced_config/parameter_reference.md#FW_P_RMAX_NEG) for fixed-wing flight.
In Acro mode the limits are [MC_ACRO_R_MAX](../advanced_config/parameter_reference.md#MC_ACRO_R_MAX) and [MC_ACRO_P_MAX](../advanced_config/parameter_reference.md#MC_ACRO_P_MAX), or [FW_ACRO_X_MAX](../advanced_config/parameter_reference.md#FW_ACRO_X_MAX) and [FW_ACRO_Y_MAX](../advanced_config/parameter_reference.md#FW_ACRO_Y_MAX).
On a VTOL the threshold must be below the smallest of them to cover both flight phases.
A vehicle that rotates when it should not, such as after losing a motor, is detected regardless of these limits.

| Parameter                                                                                                                                                         | Опис                                                                                                                                            |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="FD_RATE_ERR"></a>[FD_RATE_ERR](../advanced_config/parameter_reference.md#FD_RATE_ERR)                            | Roll and pitch rate tracking error threshold (deg/s). Установіть значення 0 для відключення. |
| <a id="FD_RATE_ERR_T"></a>[FD_RATE_ERR_T](../advanced_config/parameter_reference.md#FD_RATE_ERR_T) | Time (s) the error must stay above the threshold before the failure is declared.                             |

### Motor Failure Trigger

The failure detector can be configured to detect a failed motor (or a lost or broken propeller, a seized bearing, a rubbing blade, and so on).
More specifically, it detects a motor that has stopped producing the thrust it was commanded, by comparing the current each ESC reports against the current expected for that motor's command.
A motor whose current stays too far below or above that expectation for long enough is flagged as failed, and stays flagged until the vehicle disarms, because the reaction to a failure may stop the motor and thereby make it look healthy again.

The trigger needs ESC that report per-motor current, and thresholds calibrated for the specific airframe.
For how the check works, and how to set the `MOTFAIL_*` thresholds, see [Motor Failure Detection](../config/motor_failure_detection.md).

The action on motor failure is set with [COM_ACT_FAIL_ACT](../advanced_config/parameter_reference.md#COM_ACT_FAIL_ACT) and [CA_FAILURE_MODE](#CA_FAILURE_MODE).
Actions depend on the vehicle type, and might include warning the user, running a failsafe, removing failed motors from control allocation, disabling symmetrically opposite motors, and so on.
For more information see [Motor Failure Recovery](motor_failure_recovery.md).

| Parameter                                                                                                                                          | Опис                                                                                                   |
| -------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------ |
| <a id="FD_ACT_EN"></a>[FD_ACT_EN](../advanced_config/parameter_reference.md#FD_ACT_EN)                   | Enable/disable the motor failure trigger completely.                                   |
| <a id="CA_FAILURE_MODE"></a>[CA_FAILURE_MODE](../advanced_config/parameter_reference.md#CA_FAILURE_MODE) | Failure mode. See [Motor Failure Recovery](motor_failure_recovery.md). |

### Motor Not Spinning After Arming

<Badge type="tip" text="main (PX4 v2.0)" />

Rotary-wing vehicles (multicopters and VTOL in MC mode) can also check that every commanded motor starts spinning after arming, before takeoff.
The check needs per-motor RPM telemetry and is enabled by [COM_ARM_CHK_ESCS](#COM_ARM_CHK_ESCS) (it does not depend on [FD_ACT_EN](#FD_ACT_EN)).

It only runs while the vehicle is still landed and within the spool-up time ([COM_SPOOLUP_TIME](#COM_SPOOLUP_TIME)) after arming:

- For the first 50% of the spool-up time, the motors are given time to start and nothing is evaluated.
- From 50% to 80% of the spool-up time, a motor that is never seen spinning (that is, never reports non-zero RPM without a motor-stuck fault from its ESC) is considered stuck.
  The decision is made at 80% of the spool-up time.

If any motor is considered stuck, the vehicle disarms.
Motors that are not commanded to run (such as stopped motors) are ignored, and the check stops once takeoff is detected.

:::warning
The check assumes that the minimum motor output spins the motors while armed.
For DShot, set [DSHOT_MIN](#DSHOT_MIN) high enough, and do not use DShot 3D mode.
Otherwise, healthy motors report zero RPM and the vehicle disarms.
ESCs that report no RPM for a motor (for example, a DShot output with neither bidirectional DShot nor serial telemetry enabled) also cause a disarm.
:::

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                         |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_ARM_CHK_ESCS"></a>[COM_ARM_CHK_ESCS](../advanced_config/parameter_reference.md#COM_ARM_CHK_ESCS) | Enable the check (along with the other checks on ESCs that report telemetry).                                                                             |
| <a id="COM_SPOOLUP_TIME"></a>[COM_SPOOLUP_TIME](../advanced_config/parameter_reference.md#COM_SPOOLUP_TIME)                      | Spool-up time after arming. Motors are evaluated from 50% of this time, and the decision is made at 80%. If set to 0, the check is disabled. |
| <a id="DSHOT_MIN"></a>[DSHOT_MIN](../advanced_config/parameter_reference.md#DSHOT_MIN)                                                                | Minimum DShot motor output. Set it high enough that the motors spin while armed.                                                                             |

### External Automatic Trigger System (ATS)

The [failure detector](#failure-detector), if [enabled](#CBRK_FLIGHTTERM), can also be triggered by an external ATS system.
The trigger does not depend on any setpoint, so it is checked in all flight modes, and also prevents arming while it is active.
The external trigger system must be connected to flight controller port AUX5 (or MAIN5 on boards that do not have AUX ports), and is configured using the parameters below.

:::info
External ATS is required by [ASTM F3322-18](https://webstore.ansi.org/standards/astm/ASTMF332218).
One example of an ATS device is the [FruityChutes Sentinel Automatic Trigger System (SATS-MINI)](https://fruitychutes.com/uav_rpv_drone_recovery_parachutes/sentinel-automatic-trigger-system).
:::

| Parameter                                                                                                                                                               | Опис                                                                                                                                                                                                                                   |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="FD_EXT_ATS_EN"></a>[FD_EXT_ATS_EN](../advanced_config/parameter_reference.md#FD_EXT_ATS_EN)       | Enable PWM input on AUX5 or MAIN5 (depending on board) for engaging failsafe from an external automatic trigger system (ATS). Default: Disabled. |
| <a id="FD_EXT_ATS_TRIG"></a>[FD_EXT_ATS_TRIG](../advanced_config/parameter_reference.md#FD_EXT_ATS_TRIG) | The PWM threshold from external automatic trigger system for engaging failsafe. Default: 1900 ms.                                                                                      |

## Перевірки можливостей місії

A number of checks are run to ensure that a mission can only be started if it is _feasible_.
For example, the checks ensures that the first waypoint isn't too far away, and that the mission flight path doesn't conflict with any geofences.

As these are not strictly speaking "failsafes" they are documented in [Mission Mode (FW) > Mission Feasibility Checks](../flight_modes_fw/mission.md#mission-feasibility-checks) and [Mission Mode (MC) > Mission Feasibility Checks](../flight_modes_mc/mission.md#mission-feasibility-checks).

## Emergency Switches

Remote control switches can be configured (as part of _QGroundControl_ [Flight Mode Setup](../config/flight_mode.md)) to allow you to take rapid corrective action in the event of a problem or emergency; for example, to stop all motors, or activate [Return mode](#return-switch).

This section lists the available emergency switches.

### Kill Switch

A kill switch immediately stops all motor outputs — if flying, the vehicle will start to fall!

The motors will restart if the switch is reverted within 5 seconds, after which the vehicle will automatically disarm, and you will need to arm it again in order to start the motors.

:::info
There is also a [Kill Gesture](#kill-gesture), which cannot be reverted.
:::

### Arm/Disarm Switch

The arm/disarm switch is a _direct replacement_ for the default stick-based arming/disarming mechanism (and serves the same purpose: making sure there is an intentional step involved before the motors start/stop).
It might be used in preference to the default mechanism because:

- Of a preference of a switch over a stick motion.
- It avoids accidentally triggering arming/disarming in-air with a certain stick motion.
- There is no delay (it reacts immediately).

The arm/disarm switch immediately disarms (stop) motors for those [flight modes](../flight_modes/index.md#flight-modes) that _support disarming in flight_.
This includes:

- _Manual mode_
- _Acro mode_
- _Stabilized_

For modes that do not support disarming in flight, the switch is ignored during flight, but may be used after landing is detected.
This includes _Position mode_ and autonomous modes (e.g. _Mission_, _Land_ etc.).

:::info
[Auto disarm timeouts](#auto-disarming-timeouts) (e.g. via [COM_DISARM_LAND](#COM_DISARM_LAND)) are independent of the arm/disarm switch - ie even if the switch is armed the timeouts will still work.
:::

<!--
**Note** This can also be done by [manually setting](../advanced_config/parameters.md) the [RC_MAP_ARM_SW](../advanced_config/parameter_reference.md#RC_MAP_ARM_SW) parameter to the corresponding switch RC channel.
  If the switch positions are reversed, change the sign of the parameter [RC_ARMSWITCH_TH](../advanced_config/parameter_reference.md#RC_ARMSWITCH_TH) (or also change its value to alter the threshold value).
-->

### Return Switch

A return switch can be used to immediately engage [Return mode](../flight_modes/return.md).

## Kill Gesture

A kill gesture immediately stops all motor outputs — if flying, the vehicle will start to fall!

The action cannot be reverted without a reboot (this differs from a [Kill Switch](#kill-switch), where the operation can be reverted within 5 seconds).

| Parameter                                                                                                                                                               | Опис                                                                                                                                                                    |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="MAN_KILL_GEST_T"></a>[MAN_KILL_GEST_T](../advanced_config/parameter_reference.md#MAN_KILL_GEST_T) | Time to hold sticks in gesture position before killing the motors. Default: `-1` seconds (Disabled). |

## Arming/Disarming Settings

The [commander module](../advanced_config/parameter_reference.md#commander) has a number of parameters prefixed with `COM_ARM` that configure whether the vehicle can arm at all, and under what conditions (note that some parameters named with the prefix `COM_ARM` are used to arm other systems).
Parameters prefixed with `COM_DISARM_` affect disarming behaviour.

### Auto-Disarming Timeouts

You can set timeouts to automatically disarm a vehicle if it is too slow to takeoff, and/or after landing (disarming the vehicle removes power to the motors, so the propellers won't spin).

The [relevant parameters](../advanced_config/parameters.md) are shown below:

| Parameter                                                                                                                                             | Опис                                                                       |
| ----------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| <a id="COM_DISARM_LAND"></a>[COM_DISARM_LAND](../advanced_config/parameter_reference.md#COM_DISARM_LAND)    | Timeout for auto-disarm after landing.                     |
| <a id="COM_DISARM_PRFLT"></a>[COM_DISARM_PRFLT](../advanced_config/parameter_reference.md#COM_DISARM_PRFLT) | Timeout for auto disarm if vehicle is too slow to takeoff. |

### Arming Pre-Conditions

These parameters can be used to set conditions that prevent arming.

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                                                                                                                                                                                                  |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="COM_ARMABLE"></a>[COM_ARMABLE](../advanced_config/parameter_reference.md#COM_ARMABLE)                                                          | Enable arming (at all). `0`: Disabled, `1`: Enabled (default).                                                                                                                                                                                                  |
| <a id="COM_ARM_BAT_MIN"></a>[COM_ARM_BAT_MIN](../advanced_config/parameter_reference.md#COM_ARM_BAT_MIN)    | Minimum battery level for arming. A negative value (default `-1`) uses `BAT_CRIT_THR`, so arming is blocked at the "Failsafe" (critical) level. `0`: Disabled. Values: `-1`-`0.9`,                                                              |
| <a id="COM_ARM_WO_GPS"></a>[COM_ARM_WO_GPS](../advanced_config/parameter_reference.md#COM_ARM_WO_GPS)       | Enable arming without GPS. `0`: Disabled, `1`: Enabled (default).                                                                                                                                                                                                                  |
| <a id="COM_ARM_MIS_REQ"></a>[COM_ARM_MIS_REQ](../advanced_config/parameter_reference.md#COM_ARM_MIS_REQ)    | Require valid mission to arm. `0`: Disabled (default), `1`: Enabled .                                                                                                                                                                                                              |
| <a id="COM_ARM_RTL_REQ"></a>[COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ)    | `RTL_TYPE=5` requires a rally point. `RTL_TYPE=7` requires a multicopter, firmware with the mission route cache and a usable route. `0`: Warning only, `1`: Deny arming (default).                                                                                 |
| <a id="COM_ARM_AUTH_REQ"></a>[COM_ARM_AUTH_REQ](../advanced_config/parameter_reference.md#COM_ARM_AUTH_REQ) | Requires arm authorisation from an external (MAVLink) system. Flag to allow arming (at all). `1`: Enabled, `0`: Disabled (default). Associated configuration parameters are prefixed with `COM_ARM_AUTH_`.   |
| <a id="COM_ARM_ODID"></a>[COM_ARM_ODID](../advanced_config/parameter_reference.md#COM_ARM_ODID)                                  | Remote ID arming check and in-flight failsafe. `0`: Disabled (default), `1`: Warning only, `2`: Error only, `3`: Return, `4`: Land, `5`: Terminate. See [Remote ID Failsafe](#remote-id-failsafe). |
| <a id="CBRK_SUPPLY_CHK"></a>[CBRK_SUPPLY_CHK](../advanced_config/parameter_reference.md#CBRK_SUPPLY_CHK)                         | Disables flight controller power supply checks (5V rail, power module, [COM_POWER_COUNT](../advanced_config/parameter_reference.md#COM_POWER_COUNT)). Only set for bench testing.                                                                                        |
| <a id="CBRK_BAT_CHK"></a>[CBRK_BAT_CHK](../advanced_config/parameter_reference.md#CBRK_BAT_CHK)                                  | Disables the battery checks and failsafes. See [Battery Check Circuit Breaker](#battery-check-circuit-breaker).                                                                                                                                                                                                                       |

In addition there are a number of parameters that configure system and sensor limits that make prevent arming if exceeded: [COM_CPU_MAX](../advanced_config/parameter_reference.md#COM_CPU_MAX), [COM_ARM_IMU_ACC](../advanced_config/parameter_reference.md#COM_ARM_IMU_ACC), [COM_ARM_IMU_GYR](../advanced_config/parameter_reference.md#COM_ARM_IMU_GYR), [COM_ARM_MAG_ANG](../advanced_config/parameter_reference.md#COM_ARM_MAG_ANG), [COM_ARM_MAG_STR](../advanced_config/parameter_reference.md#COM_ARM_MAG_STR).

## Подальша інформація

- [QGroundControl User Guide > Failsafes (PX4)](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/px4/failsafes.html)
- [QGroundControl User Guide > Return & Land (PX4)](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/px4/return_land.html)
