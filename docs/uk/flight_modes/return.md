# Режим повернення (типовий транспорт)

<img src="../../assets/site/position_fixed.svg" title="Position fix required (e.g. GPS)" width="30px" />

The _Return_ flight mode is used to _fly a vehicle to safety_ on an unobstructed path to a safe destination, where it should land.

Each vehicle has a **default** return mode behavior which is described in the linked topics (read those first if you plan on using the defaults):

- [Multicopter](../flight_modes_mc/return.md) — Home/rally point return
- [Fixed-wing (Plane)](../flight_modes_fw/return.md) — Mission landing/Rally point return
- [VTOL](../flight_modes_vtol/return.md) — Mission landing/Rally point return

::: info

- Режим автоматичний - для керування апаратом не потрібно втручання користувача.
- Режим вимагає глобальної оцінки 3D-позиції (з GPS або виведеної з [локальної позиції](../ros/external_position_estimation.md#enabling-auto-modes-with-a-local-position)).
  - Літаючі транспортні засоби не можуть переключатися на цей режим без глобального положення.
  - Літаючі транспортні засоби перейдуть в режим аварійної безпеки, якщо втратять оцінку положення.
- Режим вимагає встановленої домашньої позиції.
- Mode prevents arming (vehicle cannot be armed while this mode is selected).
- RC switches can be used to change flight modes on any vehicle.
- Stick movement in a multicopter (or VTOL in hover) will [by default](#MAN_OVERRIDE_SPD) change the vehicle to [Position mode](../flight_modes_mc/position.md) unless prevented by the active failsafe state.
- VTOL повернеться як MC або FW на основі свого режиму в точці, коли режим повернення було запущено.
  У режимі багтороторного літання він буде дотримуватися параметрів багтороторного літання, таких як "конус" посадки.
  У режимі ФПВ він буде дотримуватися параметрів фіксованого крила (ігнорувати конус), але, якщо не використовується місійна посадка, перейде в режим багтороторного літання та посадиться у пункт призначення після нависання на висоті спуску.

<!-- https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/commander/ModeUtil/mode_requirements.cpp -->

:::

## Загальний огляд

PX4 надає кілька механізмів для вибору безпечного шляху повернення, пункту призначення та посадки, включаючи використання домашнього місця, точок ралі ("безпечні"), шляхів місії та послідовностей посадки, визначених у місії.

All vehicles _nominally_ support all of these mechanisms, but not all of them make as much sense for particular vehicles.
Наприклад, багатокоптер може приземлитися практично будь-де, тому використання послідовності посадки для нього не має сенсу, крім випадків, які трапляються рідко.
Так само, фіксований крилообразний транспортний засіб повинен пролетіти безпечний шлях до посадки: він може використовувати домашнє місце як точку повернення, але за замовчуванням не буде намагатися приземлитися на ньому.

This topic covers all the possible return types that any vehicle _might_ be configured to use — the vehicle-specific return mode topics cover the default/recommended return type and configuration for each vehicle.

The following sections explain how to configure the [return type](#return_types), [minimum return altitude](#minimum-return-altitude) and [landing/arrival behaviour](#loiter-landing-at-destination).

## Return Types (RTL_TYPE) {#return_types}

PX4 provides a number of alternative approaches for finding an unobstructed path to a safe destination and/or landing, which are set using the [RTL_TYPE](#RTL_TYPE) parameter.

На високому рівні є:

- [Home/rally point return](#rtl_type_0) (`RTL_TYPE=0`): Ascend to safe altitude and return via a direct path to the closest rally point or home location.
- [Mission landing/rally point return](#rtl_type_1) (`RTL_TYPE=1`): Ascend to a safe altitude, fly direct to the closest destination _other than home_: rally point or start of mission landing.
  Якщо не визначено пунктів посадки або збору місії, поверніться додому прямим шляхом.
- [Mission path return](#rtl_type_2) (`RTL_TYPE=2`): Use mission path and fast-continue to mission landing (if defined).
  If no mission _landing_ defined, fast-reverse mission to home.
  If no _mission_ defined, return direct to home (rally points are ignored).
- [Closest safe destination return](#rtl_type_3) (`RTL_TYPE=3`): Ascend to a safe altitude and return via direct path to closest destination: home, start of mission landing pattern, or rally point.
  Якщо пунктом призначення є схема приземлення, дотримуйтеся цієї схеми, щоб приземлитися.
- [Closest mission landing or reverse mission return](#rtl_type_4) (`RTL_TYPE=4`): Like `RTL_TYPE=2`, but chooses between mission landing and reverse mission path based on which requires fewer waypoints to traverse.
  Rally points are not considered.
- [Rally point return](#rtl_type_5) (`RTL_TYPE=5`): Return directly to the closest rally point, ignoring home and mission landing.
  If no rally point is defined, hold at the current position.
- [Battery-aware home priority return](#rtl_type_6) (`RTL_TYPE=6`): Return to home if the estimated flight time is within the remaining battery time, otherwise return to the closest rally point if it is closer than home.
  Falls back to the closest safe point (home or rally) if the remaining battery time is unknown/unavailable.
- [Route-following return](#rtl_type_7) (`RTL_TYPE=7`): A multicopter follows the uploaded mission route to a rally point.
  Without a usable rally point it follows the route to the mission landing, or back to the start of the route and then to Home.

Більш детальні пояснення щодо кожного з типів наведено в наступних розділах.

### Home/Rally Point Return Type (RTL_TYPE=0) {#rtl_type_0}

This is the default return type for a [multicopter](../flight_modes_mc/return.md) (see topic for more information).

У цьому типі повернення транспортний засіб:

- Ascends to a safe [minimum return altitude](#minimum-return-altitude) (above any expected obstacles).
- Flies to the home position or a rally point (whichever is closest), preferring a [geofence-aware](#geofence_awareness) horizontal path over a direct path where possible.
  For a VTOL in fixed-wing flight with [RTL_APPR_FORCE](#RTL_APPR_FORCE) enabled, PX4 chooses the closest destination with a VTOL landing approach among Home and the rally points.
  If none has an approach, it uses the mission landing if available, otherwise Home.
- On [arrival](#loiter-landing-at-destination) descends to "descent altitude" and waits for a configurable time (a multicopter with the default time of 0 lands directly).
  Цей час можна використати для розгортання шасі для посадки.
- Lands or waits (this depends on landing parameters),
  By default an MC or VTOL in MC mode will land and a fixed-wing vehicle circles at the descent altitude.
  ВТОЛ у режимі FW вирівнює свою орієнтацію на точку призначення, переходить у режим МБ і потім приземлюється.

:::info
Without rally points, the vehicle returns Home, except in the VTOL case above.
:::

### Mission Landing/Rally Point Return Type (RTL_TYPE=1) {#rtl_type_1}

This is the default return type for a [fixed-wing](../flight_modes_fw/return.md) or [VTOL](../flight_modes_vtol/return.md) vehicle (see topics for more information).

У цьому типі повернення транспортний засіб:

- Ascends to a safe [minimum return altitude](#minimum-return-altitude) (above any expected obstacles) if needed.
  Транспортний засіб підтримує свою початкову висоту, якщо вона вище, ніж мінімальна висота повернення.
- Flies at constant-altitude to a rally point or the start of a [mission landing pattern](#mission-landing-pattern) (whichever is closest), preferring a [geofence-aware](#geofence_awareness) horizontal path over a direct path where possible.
  Якщо місця посадки або збору не визначені, транспортний засіб повертається додому прямим шляхом.
- Якщо призначенням є місійний маршрут посадки, апарат буде дотримуватися маршруту для посадки.
- If the destination is a rally point or home it will [land or wait](#loiter-landing-at-destination) at descent altitude (depending on landing parameters).
  За замовчуванням багатороторні квадрокоптери або вертикально-взлітно-посадкові літаки в режимі багатороторника приземлюються, а фіксованокрилі літаки обертаються на висоті спуску.

  A VTOL in FW mode can first fly a _VTOL approach loiter_ associated with that destination.
  A _VTOL approach loiter_ is a [MAV_CMD_NAV_LOITER_TO_ALT](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_TO_ALT) item that the vehicle uses to descend to the approach altitude.
  For upload details, see [VTOL Fixed-wing Mode Return](../flight_modes_vtol/return.md#fixed-wing-mode-fw-return).
  If several approach loiters are defined for the destination, PX4 chooses the most wind-aligned one. It then flies from the approach loiter to the destination point, transitions to MC mode at the destination, and lands.

:::info
Fixed wing vehicles commonly also set [MIS_TKO_LAND_REQ](#MIS_TKO_LAND_REQ) to _require_ a mission landing pattern.
:::

### Mission Path Return Type (RTL_TYPE=2) {#rtl_type_2}

This return type uses the mission (if defined) to provide a safe return _path_, and the [mission landing pattern](#mission-landing-pattern) (if defined) to provide landing behaviour.
If there is a mission but no mission landing pattern, the mission is flown _in reverse_.
Точки ралі, якщо вони є, ігноруються.

:::info
The behaviour is fairly complex because it depends on the flight mode, and whether a mission and mission landing are defined.
:::

:::warning
This return type does not have [geofence awareness](#geofence_awareness) (at any stage).
:::

Mission _with_ landing pattern:

- **Mission mode:**
  - Mission is continued in "fast-forward mode" and then lands.
    - DO_JUMP commands, delays and other non-position mission items are ignored, and loiter and other position waypoints are converted to simple waypoints.
- **Auto mode other than mission mode:**
  - Ascend to a safe [minimum return altitude](#minimum-return-altitude) above any expected obstacles.
  - Летіть безпосередньо до найближчої точки маршруту (для FW - не посадкової точки) і знижуйтеся до висоти точки маршруту.
  - Continue mission in fast forward mode from that waypoint, using the same traversal rules as above.
- **Manual modes:**
  - Ascend to a safe [minimum return altitude](#minimum-return-altitude) above any expected obstacles.
  - Прямий польот до позиції послідовності посадки та спуск до висоти позначеної точки
  - Приземлення з використанням місійного шаблону посадки

Mission _without_ landing pattern defined:

- **Mission mode:**
  - Місія виконується "швидко назад" (у зворотному напрямку) починаючи з попередньої точки маршруту
    - DO_JUMP commands, delays and other non-position mission items are ignored, and loiter and other position waypoints are converted to simple waypoints.
    - Транспортні засоби VTOL переходять у режим FW (за потреби) перед тим, як летіти місію задом наперед.
  - On reaching waypoint 1, the vehicle ascends to the [minimum return altitude](#minimum-return-altitude) and flies to the home position (where it [lands or waits](#loiter-landing-at-destination)).
- **Auto mode other than mission mode:**
  - Летіть безпосередньо до найближчої точки маршруту (для FW - не посадкової точки) і знижуйтеся до висоти точки маршруту.
  - Продовжуйте місію у зворотному напрямку, точно так само, як буде активовано режим Повернення у режимі місії (див. вище)
- **Manual modes:** Fly directly to home location and land.

Якщо місія не визначена, PX4 буде летіти безпосередньо до домашньої локації та приземлиться (точки ралі ігноруються).

Якщо місія змінюється під час режиму повернення, тоді поведінка повторно оцінюється на основі нової місії за тими ж правилами, що й вище (наприклад, якщо нова місія не має послідовності приземлення, а ви в місії, місія змінюється).

:::info
For `RTL_TYPE=4`, PX4 currently chooses between continuing to a mission landing and reversing toward home by comparing raw mission item indices.
This is only an approximation of the flown path length, because the number if mission items is not indicative of the distance remaining and non-position items are also counted.
:::

### Closest Safe Destination Return Type (RTL_TYPE=3) {#rtl_type_3}

In this return type, the vehicle:

- Ascends to a safe [minimum return altitude](#minimum-return-altitude) (above any expected obstacles).
- Летить прямо до найближчої точки призначення: домашньої локації, шаблону посадки місії або точки ралі.
- If the destination is a [mission landing pattern](#mission-landing-pattern) the vehicle will follow the pattern to land.
- If the destination is a home location or rally point, the vehicle will descend to the descent altitude ([RTL_DESCEND_ALT](#RTL_DESCEND_ALT)) and then [lands or waits](#loiter-landing-at-destination).
  За замовчуванням багатороторні квадрокоптери або вертикально-взлітно-посадкові літаки в режимі багатороторника приземлюються, а фіксованокрилі літаки обертаються на висоті спуску.
  ВТОЛ у режимі FW вирівнює свою орієнтацію на точку призначення, переходить у режим МБ і потім приземлюється.

### Closest of Mission Landing or Reverse Mission Return Type (RTL_TYPE=4) {#rtl_type_4}

This return type is similar to [Mission Path Return (RTL_TYPE=2)](#mission-path-return-type-rtl-type-2), but selects between the forward mission landing and the reverse mission path based on
which requires fewer waypoints to traverse from the current position (instead of always preferring the forward mission landing).

In this return type, the vehicle:

- If valid mission landing is defined:
  - Flies fast-forward through the remaining mission waypoints to land if the start of the landing sequence is closer than the start of the mission (by waypoint count).
  - Otherwise, fast-reverses the mission path back to home.
- If no mission is defined the vehicle flies directly to home.
- Rally points are not considered.
- Landing behaviour at the destination follows the same rules as RTL_TYPE=2.

### Rally Point Return Type (RTL_TYPE=5) {#rtl_type_5}

In this return type, the vehicle ignores home and mission landing patterns entirely and returns only to rally points:

- Ascends to a safe minimum return altitude (above any expected obstacles).
- Flies via direct path to the closest rally point.
- Lands or waits at the rally point destination.

:::info
Without a rally point, Return is not available: a switch to it is denied, and a failsafe with the Return action switches to Hold mode at the current position and altitude instead.
Arming is denied too, or only warned about with [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) `0`.
The battery failsafe with a return action, [COM_LOW_BAT_ACT](../advanced_config/parameter_reference.md#COM_LOW_BAT_ACT) `3` to `6`, therefore holds at the critical level and still lands or terminates at the emergency level.
Should Return still start without a rally point, it holds above its position instead of landing, whatever [RTL_LAND_DELAY](#RTL_LAND_DELAY) is: a fixed-wing, and a multicopter with [RTL_CONE_ANG](#RTL_CONE_ANG) `0`, at [RTL_DESCEND_ALT](#RTL_DESCEND_ALT) after climbing to [RTL_RETURN_ALT](#RTL_RETURN_ALT), a multicopter with the default cone at its current altitude.
This return type needs no Home position; a rally point with an altitude relative to Home is skipped while Home is not set.
It is intended for use cases where only pre-approved rally points are acceptable landing destinations.
:::

### Battery-Aware Home Priority Return Type (RTL_TYPE=6) {#rtl_type_6}

In this return type, the vehicle uses the estimated flight time to home compared against the remaining battery time to decide the return destination.

The vehicle:

- Computes the estimated time to fly home, including a safety factor and margin ([RTL_TIME_FACTOR](#RTL_TIME_FACTOR) and [RTL_TIME_MARGIN](#RTL_TIME_MARGIN)).
- If the estimated flight time to home is less than the remaining battery time (`time_remaining_s`): returns to home via a direct path.
- If home is not within battery reach: returns to the closest rally point via a direct path.
- If no rally point is closer than home, or no rally points are defined, falls back to home.
- If the battery time remaining estimate is unavailable (e.g. no current sensor, battery capacity not
  configured): falls back to returning to the closest safe point — whichever of home or the defined rally
  points is nearest.

The [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) engages Return mode only when both home and its fallback rally point drop out of battery reach.

### Route-Following Return Type (RTL_TYPE=7) {#rtl_type_7}

<Badge type="tip" text="main (PX4 v2.0)" />

In [route-following Return](../concept/mission_route_planning.md#route-following-return), a multicopter uses the uploaded mission as its return path.
The vehicle:

- Joins the mission route using [vehicle projection](../concept/mission_route_planning.md#vehicle-projection).
  [MIS_MC_SEG_DIST](../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST) sets how strongly it keeps to the leg it was flying.
  `MIS_ROUTE_JOIN` does not need to be set.
- Follows the route forwards or backwards to the rally point with the shortest total flight, including the leg from the route to the rally point.
  Without a usable rally point, it flies to the mission landing or to Home, whichever is the shorter flight.
- Flies the [final leg](../concept/mission_route_planning.md#route-following-altitude) level from the branch-off point to the rally point, or from the mission's first position item to Home.
  A vehicle already on that leg or near the selected goal can take a [shortcut](../concept/mission_route_planning.md#route-skip-shortcuts).
- [Lands or waits](#loiter-landing-at-destination) at the rally point or Home as the other return types do.
  At the mission landing it lands as Mission mode does, without the landing delay.

Multicopters can use a rally point without a landing approach.
A rally point is not used if the geofence blocks the flight from the route to `RTL_DESCEND_ALT` above it.
Home is not used if the geofence blocks the leg from the first position item to Home.
See [Goals](../concept/mission_route_planning.md#route-following-goals) for the rules.

The route sets the altitude: the vehicle does not climb to [RTL_RETURN_ALT](#RTL_RETURN_ALT).
It flies at the default cruise speed ([MPC_XY_CRUISE](../advanced_config/parameter_reference.md#MPC_XY_CRUISE)): speed changes, camera and gimbal commands of the mission are not applied again.

::: warning

- Route following requires a multicopter and firmware built with the [mission route cache](../advanced/mission_route_cache.md).
  SITL builds include the cache, while most flight controller builds omit it.
  On other configurations the preflight checks report `RTL_TYPE 7 unavailable` and deny arming by default.
  With [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) set to `0`, or once armed, the checks only warn and Return uses the [Home/rally point rules (`RTL_TYPE=0`)](#rtl_type_0).
- On a multicopter with the cache, the checks report `No mission route for Return` when PX4 cannot plan along the route, for example before the first position fix or while a mission upload is loading.
  By default this denies arming in every mode.
  Set `COM_ARM_RTL_REQ` to `0` to allow arming in another mode despite the missing plan.
- In flight, a pilot request or a failsafe configured for Return, such as RC or data link loss, can start Return even if the last route check failed.
  Return plans from the current position.
  If it [cannot find a plan](../concept/mission_route_planning.md#route-following-no-route) on entry or loses its plan later, the vehicle brakes and holds in Return until it can continue.
  It reports `Return: no mission route, holding` if it still cannot plan two seconds later.
  It does not land on its own there: configure a [battery failsafe](../config/safety.md#battery-level-failsafe) that lands.

:::

See the [Quick Start](../concept/mission_route_planning.md#quick-start-return) for setup and tuning.

## Geofence Awareness {#geofence_awareness}

<Badge type="tip" text="main (PX4 v1.20)" />

For most of the return types (including the default home/rally point return type) the return path is chosen to avoid breaching any geofence.
Planning is purely horizontal: the altitude profile is unaffected, and only the lateral path is adjusted to avoid the fence.
If no geofence is set, the vehicle flies a direct path to the destination.

While the return mode is inactive, the autopilot constantly recalculates a [shortest horizontal return path](#shortest-path-calculation) that does not enter any exclusion zones and does not exit any inclusion zones.

If the return mode is triggered while the vehicle is violating any geofence, then the vehicle will first fly directly to the most recent recorded location at which it was not violating the geofence.
If no such point exists, or if the autopilot fails to plan a feasible path (e.g. the destination is located in an exclusion zone), then the vehicle falls back to flying directly to the destination.

:::info
The estimated time for return is based on the current shortest horizontal path to the destination and may change if the geofence is updated.
:::

:::warning
There is no absolute guarantee that the vehicle will not breach a geofence on the return path.
Things like path tracking error, wind and other disturbances may cause temporary violation of the geofence, while some of the [geofence limitations](#geofence-limitations) below may disable geofence-aware return altogether.
It is therefore very important to consider this possibility and especially to review the geofence breach action (e.g. [GF_ACTION](../advanced_config/parameter_reference.md#GF_ACTION)).
:::

### Return Types with Geofence Awareness

The following table shows which return types currently support geofence awareness:

| Return Type (RTL_TYPE) | Geofence Awareness |
| -------------------------------------------------------------- | ------------------ |
| 0 (home/rally point)                        | Так                |
| 1 (mission landing)                         | Так                |
| 2 (mission path)                            | Ні                 |
| 3 (closest safe dest.)      | Так                |
| 4 (mission path)                            | Ні                 |
| 5 (rally point only)                        | Так                |
| 6 (battery-aware home)                      | Так                |
| 7 (mission route)                           | Partial            |

Route-following return (`RTL_TYPE=7`) rejects legs off the mission that cross the geofence, but it does not plan a way around the geofence.

### Shortest-Path Calculation

For the construction of the shortest path between the starting location and the destination, the autopilot uses the vertices of the geofence polygons as intermediate waypoints.
In order to avoid the path being too close to the polygon boundaries, the autopilot constructs a corresponding set of polygons, which are either enlarged (for exclusion zones) or shrunk (for inclusion zones).
The margin in both images below is 10m.
The figures below show an exclusion zone and an inclusion zone.

![Exclusion Zone](../../assets/flight_modes/rtl_geofence_exclusion.jpg)

![Inclusion Zone](../../assets/flight_modes/rtl_geofence_inclusion.jpg)

If a [contingency geofence margin](../config/safety.md#contingency-geofence) is set ([GF_CONT_H_MARGIN](../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN)), the polygons are enlarged or shrunk by that distance as well, so that the route keeps out of the margin.

### Geofence Limitations

- The size of geofence that can be handled is limited by [GF_AVOID_NODES](../advanced_config/parameter_reference.md#GF_AVOID_NODES) (default 100, maximum 200, reboot required).
  Each circle counts as 8 nodes, and each polygon counts as its number of vertices plus extra nodes for sharp corners.
  If the geofence needs more nodes than configured, the autopilot falls back to a direct path as described above.
  Setting the parameter to 0 disables geofence awareness in Return entirely.
  The exception is [route-following return](#rtl_type_7), which checks its legs against the geofence independently of this setting.
- The autopilot does not check at upload time whether every part of the allowed area is still reachable once the [safety margin](#shortest-path-calculation) has been applied.
  A region can be "cut off" by the margin — for example where several exclusion zones overlap — without any error being reported when the geofence is uploaded.
  The error is only reported when a return is triggered and no feasible path can be found, at which point the vehicle falls back to flying directly to the destination.
  As a result you may believe that every region is reachable when in fact some are not.
- If the autopilot falls back to a direct path (for any of the reasons described above), a configured geofence breach action ([GF_ACTION](../advanced_config/parameter_reference.md#GF_ACTION)) still applies.
  For example, if the direct path breaches a geofence, the configured action (such as flight termination) will be carried out.
- The safety margin in the [Shortest-path Calculation](#shortest-path-calculation) above may not be appropriate for all vehicles.
  It is derived from [NAV_LOITER_RAD](../advanced_config/parameter_reference.md#NAV_LOITER_RAD) for fixed-wing and VTOL vehicles, and from twice [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) for multicopters.
  It is not directly configurable.
- A wide [contingency geofence margin](../config/safety.md#contingency-geofence) makes it more likely that a region is cut off, or that the destination lies within the margin.
  Keep Home and the rally points further from the fence than both margins together, because the autopilot otherwise falls back to a direct path.

### Geofence Awareness Messages

The following messages are reported to the ground station and stored in the flight log, and can help you understand how a return was flown:

- `Return: avoiding geofence` (info): The return started on a geofence-aware path.
- `Return: no geofence avoidance path; flying directly` (critical): The return started, but no feasible geofence-aware path was found, so the vehicle flies directly to the destination.
- `Geofence too large for Return avoidance (needs N of M nodes), Return will fly directly` (warning): Reported when the geofence is uploaded or the safety margin changes, if the geofence needs more nodes than [GF_AVOID_NODES](../advanced_config/parameter_reference.md#GF_AVOID_NODES) allows.

## Мінімальна висота повернення

For most [return types](#return_types) a vehicle will ascend to a _minimum safe altitude_ before returning (unless already above that altitude), in order to avoid any obstacles between it and the destination.

:::info
One exception is when executing a [mission path return](#rtl_type_2) from _within a mission_.
У цьому випадку транспортний засіб слідує точкам маршруту місії, які ми припускаємо, що сплановані таким чином, щоб уникнути будь-яких перешкод.
Another is [route-following return](#rtl_type_7): the mission route sets the altitude, also when Return starts outside Mission mode.
:::

The return altitude for a fixed-wing vehicle or a VTOL in fixed-wing mode is configured using the parameter [RTL_RETURN_ALT](#RTL_RETURN_ALT) (does not use the code described in the next paragraph).

The return altitude for a multicopter (or VTOL vehicle in MC mode) is configured using the parameters [RTL_RETURN_ALT](#RTL_RETURN_ALT), [RTL_CONE_ANG](#RTL_CONE_ANG), and [RTL_MIN_DIST](#RTL_MIN_DIST), which together define a half cone centered around the destination (home location or safety point).

![Режим повернення конуса](../../assets/flying/rtl_cone.jpg)

<!-- Original draw.io diagram can be found here: https://drive.google.com/file/d/1W72XeZYSOkRlBSbPXCCiam9NMAyAWSg-/view?usp=sharing -->

Якщо транспорт є:

- Above [RTL_RETURN_ALT](#RTL_RETURN_ALT) (1) it will return at its current altitude.
- Outside of the radius defined [RTL_MIN_DIST](#RTL_MIN_DIST) (3) it will first climb until it reaches [RTL_RETURN_ALT](#RTL_RETURN_ALT).
- Below the cone and within [RTL_MIN_DIST](#RTL_MIN_DIST) it will climb to return at the cone intersection altitude (2), up to [RTL_RETURN_ALT](#RTL_RETURN_ALT).
- Inside the cone (4, 5) it will return at its current altitude.

Примітка:

- If [RTL_CONE_ANG](#RTL_CONE_ANG) is 0 degrees there is no "cone":
  - the vehicle returns at `RTL_RETURN_ALT` (or above).
- If [RTL_CONE_ANG](#RTL_CONE_ANG) is 90 degrees the vehicle will generally return at its current altitude when close to the destination. The return altitude may still be constrained to avoid flying too low while approaching the destination.

## Посадка в пункті призначення

Unless executing a [mission landing pattern](#mission-landing-pattern) as part of the return mode, the vehicle will arrive at its destination, and rapidly descend to the [RTL_DESCEND_ALT](#RTL_DESCEND_ALT) altitude (if above that altitude), where it will loiter for [RTL_LAND_DELAY](#RTL_LAND_DELAY) before landing.
If `RTL_LAND_DELAY=-1` it will loiter indefinitely.

Конфігурація за замовчуванням для посадки залежить від типу транспортного засобу:

- Multicopters are configured to land without waiting at the descent altitude.
- Fixed-wing vehicles use a return mode with a [mission landing pattern](#mission-landing-pattern), as this enables automated landing.
  Якщо не використовується посадка за допомогою місії, конфігурація за замовчуванням полягає в нескінченному обертанні, щоб користувач міг взяти керування власноруч і виконати посадку.
- VTOLи в режимі MC літають і сідають точно так само, як багтороторний вертоліт.
- VTOLs in FW mode head towards the landing point, transition to MC mode, and then land on the destination.
  If a VTOL approach loiter is defined for a rally point or home location, the vehicle uses that loiter to reach the approach altitude, then flies to the destination before back-transitioning.

## Схема посадки місії

Шаблон посадки місії - це шаблон посадки, визначений як частина плану місії.
This consists of a [MAV_CMD_DO_LAND_START](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_LAND_START), one or more position waypoints, and a [MAV_CMD_NAV_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND) (or [MAV_CMD_NAV_VTOL_LAND](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_VTOL_LAND) for a VTOL Vehicle).

For every return type, selecting Return while Mission is already executing a recognised landing pattern lets Mission finish the approach.
For example, if Mission has passed the first position waypoint after `DO_LAND_START` and is flying to `LAND`, the vehicle continues to touchdown and stays there.
If the vehicle leaves the recognised pattern while still airborne and Return is still selected, Navigator starts Return at that point.
Selecting Return before Mission reaches the recognised part of the pattern starts Return immediately.

Landing patterns defined in missions are the safest way to automatically land a _fixed-wing_ vehicle on PX4.
For this reason fixed-wing vehicles are configured to use [Mission landing/really point return](#rtl_type_1) by default.

## Параметри

The Return parameters are listed in [Parameter Reference > Return Mode](../advanced_config/parameter_reference.md#return-mode) (and summarised below).

| Parameter                                                                                                                                                                  | Опис                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="RTL_TYPE"></a>[RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE)                                                                   | Return mechanism (path and destination).<br>`0`: Return to a rally point or home (whichever is closest) via direct path.<br>`1`: Return to a rally point or the mission landing pattern start point (whichever is closest), via direct path. Якщо не визначено ні місійної посадки, ні точок ралі, повертайтеся додому через прямий шлях. If the destination is a mission landing pattern, follow the pattern to land.<br>`2`: Use the mission path to landing while skipping DO_JUMP and other non-position mission items if a landing pattern is defined, otherwise fast-reverse to home with the same traversal rules. Ігноруємо точки ралі. Fly direct to home if no mission plan is defined.<br>`3`: Return via direct path to closest destination: home, start of mission landing pattern or safe point. If the destination is a mission landing pattern, follow the pattern to land.<br>`4`: Like type 2, but selects between mission landing (fast-forward) and reverse mission path based on which requires fewer waypoints from the current position. Rally points not considered. Fly direct to home if no mission is defined.<br>`5`: Return via direct path to closest rally point. If no rally points are defined, hold at the current position.<br>`6`: Return to home if estimated flight time to home is less than remaining battery time, otherwise return to closest rally point if it is closer than home. Falls back to closest safe point (home or rally) if battery time remaining is unavailable.<br>`7`: A multicopter follows the uploaded mission route, see [route-following return](#rtl_type_7). |
| <a id="RTL_RETURN_ALT"></a>[RTL_RETURN_ALT](../advanced_config/parameter_reference.md#RTL_RETURN_ALT)                            | Повернути висоту в метрах (за замовчуванням: 60м), коли [RTL_CONE_ANG](../advanced_config/parameter_reference.md#RTL_CONE_ANG) дорівнює 0. Якщо вже вище цієї величини, транспортний засіб повернеться на поточну висоту.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| <a id="RTL_DESCEND_ALT"></a>[RTL_DESCEND_ALT](../advanced_config/parameter_reference.md#RTL_DESCEND_ALT)                         | Altitude above the destination used for the final descent before landing or loitering (default: 30m).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| <a id="RTL_LAND_DELAY"></a>[RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY)                            | Time to wait at `RTL_DESCEND_ALT` before landing (default: 0 s, -1 on fixed-wing airframes). Якщо встановлено значення -1, система буде кружляти на висоті `RTL_DESCEND_ALT` замість посадки. Затримка надається для того, щоб ви могли налаштувати час для розгортання шасі для посадки (автоматично спрацьовує).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| <a id="RTL_MIN_DIST"></a>[RTL_MIN_DIST](../advanced_config/parameter_reference.md#RTL_MIN_DIST)                                  | Within this distance from the return destination, the return altitude is calculated from the "cone" rather than directly from `RTL_RETURN_ALT`.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| <a id="RTL_CONE_ANG"></a>[RTL_CONE_ANG](../advanced_config/parameter_reference.md#RTL_CONE_ANG)                                  | Half-angle of the cone that defines the vehicle return altitude. Values (in degrees): `0`, `25`, `45`, `65`, `80`, `90`. Note that `0` is "no cone" (always return at `RTL_RETURN_ALT` or higher), while `90` indicates an almost vertical cone, so the vehicle generally returns at its current altitude when close to the destination. The return altitude may still be constrained to avoid flying too low while approaching the destination.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| <a id="RTL_APPR_FORCE"></a>[RTL_APPR_FORCE](../advanced_config/parameter_reference.md#RTL_APPR_FORCE)                            | [VTOL FW only] Requires a valid VTOL approach loiter at a rally point. See [Home/rally point return](#rtl_type_0) for Home eligibility and fallback destinations. Mission landing patterns are unaffected.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| <a id="MAN_OVERRIDE_SPD"></a>[MAN_OVERRIDE_SPD](../advanced_config/parameter_reference.md#MAN_OVERRIDE_SPD)                      | Speed (normalized stick travel per second) above which moving the sticks controlling a multicopter (or VTOL in hover) gives control back to the pilot by switching to [Position mode](../flight_modes_mc/position.md) (or Altitude mode if position is unavailable). At the default 1 a half-stick movement in ~0.5 s triggers it; lower is more sensitive. A stick held statically has zero speed and will not trigger. Set to -1 to disable. <Badge type="tip" text="PX4 v1.18" />                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      |
| <a id="RTL_LOITER_RAD"></a>[RTL_LOITER_RAD](../advanced_config/parameter_reference.md#RTL_LOITER_RAD)                            | [Тільки фіксоване крило] Радіус круга обертання (у значенні [RTL_LAND_DELAY](#RTL_LAND_DELAY)).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| <a id="MIS_TKO_LAND_REQ"></a>[MIS_TKO_LAND_REQ](../advanced_config/parameter_reference.md#MIS_TKO_LAND_REQ) | Вказує, чи _необхідний_ місійний маршрут посадки або зльоту. Зазвичай літаки з фіксованим крилом встановлюють це для вимоги до посадкового маршруту, але VTOL - ні.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                |
| <a id="RTL_TIME_FACTOR"></a>[RTL_TIME_FACTOR](../advanced_config/parameter_reference.md#RTL_TIME_FACTOR)                         | Return time estimate safety factor.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                |
| <a id="RTL_TIME_MARGIN"></a>[RTL_TIME_MARGIN](../advanced_config/parameter_reference.md#RTL_TIME_MARGIN)                         | Return time estimate safety margin.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                |
