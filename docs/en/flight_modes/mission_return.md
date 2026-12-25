# Mission Return Mode

<Badge type="tip" text="main (PX4 v2.0)" />

<img src="../../assets/site/position_fixed.svg" title="Position fix required (e.g. GPS)" width="30px" />

_Mission Return_ mode flies the vehicle back along the path of its mission.
It ends at Home, or also at the mission landing if you [allow it](#where-it-ends).

Use it when the operator has to know where the vehicle goes.
[Return mode](../flight_modes/return.md) brings the vehicle to a safe place instead: depending on [RTL_TYPE](../flight_modes/return.md#RTL_TYPE) this is Home, a rally point or the mission landing.

::: info

- Mode is automatic - no user intervention is _required_ to control the vehicle.
- Mode requires a mission: flying vehicles can't switch to this mode without one.
- Mode requires a global 3d position estimate, and that the home position is set.
- Mode prevents arming (vehicle cannot be armed while this mode is selected).
- RC switches can be used to change flight modes on any vehicle.
- Stick movement in a multicopter (or VTOL in hover) will [by default](../advanced_config/parameter_reference.md#MAN_OVERRIDE_SPD) change the vehicle to [Position mode](../flight_modes_mc/position.md).

<!-- https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/commander/ModeUtil/mode_requirements.cpp -->

:::

## Where It Ends {#where-it-ends}

[MIS_RTN_GOAL](../advanced_config/parameter_reference.md#MIS_RTN_GOAL) sets the goal:

| Value         | Goal                                                                    |
| ------------- | ----------------------------------------------------------------------- |
| `0` (default) | Home                                                                    |
| `1`           | Home or the mission landing, whichever is closer along the mission path |

For example, a vehicle has flown 4 km of a 5 km mission that ends with a landing.
With `0` it flies 4 km back and lands at Home.
With `1` it flies the last 1 km and lands at the mission landing.

If the mission lands where it started, use `1`: the vehicle then takes the shorter way there.

If the mission also lands on the way, for example for a delivery, use `0`: the vehicle flies over that landing on its way back.
With `1` it can end there: it lands at the customer and stays on the ground.
If no other landing follows, it can also fly on to the last waypoint and hold there.

Mission Return never goes to a rally point, and `RTL_TYPE` has no effect on it.
PX4 reports the goal when the mode starts: `Mission Return: flying to Home` or `Mission Return: flying to the mission landing`.

If the vehicle is already flying the [mission landing pattern](../flight_modes/return.md#mission-landing-pattern) in Mission mode:

- With `0`, it leaves the landing and flies back to Home.
  A fixed-wing vehicle completes the landing.
- With `1`, it completes the landing.

There is no message when the vehicle completes the landing.

## How It Flies {#how-it-flies}

1. The vehicle flies to a waypoint of the mission.
   - From Mission mode, also after a pause in Hold or Land mode, this is the last waypoint it passed if it flies back to Home, or the next one if it flies on to the landing.
     On the leg after a `DO_JUMP`, the last waypoint is the one before the jump target.
   - After a pause of Mission Return, or a short loss of the position, it goes on to the same waypoint.
   - From another mode, or after an upload during the pause, it is the closest waypoint.
     On the way back to Home, waypoints after the current item of the mission don't count, unless it is the first item.

   The vehicle flies straight to this waypoint.
   If it flies back to Home and hovers below the waypoint, it climbs first.

   If the vehicle has not passed a waypoint yet, it turns back at the first one.
   If it flies back to Home and hovers above it, for example during the takeoff, it lands there at once.

2. It follows the waypoints as [Return along the mission path (`RTL_TYPE=4`)](../flight_modes/return.md#rtl_type_4) does: without hold times, `DO_JUMP` loops and other commands of the mission.
   On the way back it does not fly lower than the mission did: it flies over a landing on the way, and climbs on the way to a loiter that descended.
   A VTOL vehicle stays in hover or in forward flight for the whole path.
3. At Home it lands.
   If [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) is negative, it waits above Home instead, for example a fixed-wing vehicle on a circle.
   At the mission landing it lands.

With `MIS_RTN_GOAL=1`, the closer end is the one with fewer mission items on the way, counted from the current item of the mission.
If you have flown the vehicle somewhere else since then, this can be the longer way.

::: warning

- Don't upload a mission during Mission Return: the vehicle flies straight to the first waypoint of the new mission.
- If you take over near the end of the way back, land by hand or use Return mode.
  Once the vehicle has turned to the first waypoint, a new Mission Return can start at the last waypoint and fly the whole mission backwards.
  The same is true after a failsafe Return, an aborted fixed-wing landing, or a takeover during the takeoff.

:::

### Multicopters with the Route Cache

A multicopter with the [mission route cache](../advanced/mission_route_cache.md) follows the mission as [route-following Return (`RTL_TYPE=7`)](../concept/mission_route_planning.md#route-following-return) does.
The differences to the steps above are:

- It joins the nearest leg of the mission instead of flying to a waypoint.
  The mission path ends at the first landing item: after a delivery, the vehicle flies straight to the nearest leg before it.
- Next to a loiter that changes the altitude, it can fly lower than the mission did: it climbs only at the loiter, or after it.
- The closer end is the one with the shorter flight.
- It waits [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) above Home before it lands.
- If it [can't plan a flight to the goal](../concept/mission_route_planning.md#route-following-no-route), it holds.
- After an upload it follows the new mission.

## Failsafes

A failsafe with the Return action ends Mission Return: the vehicle then returns as `RTL_TYPE` sets, for example to a rally point.
The same happens if the mission is deleted.

Without the route cache, there is no time estimate for the flight along the mission.
The [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) then does not trigger in this mode, only the [battery level failsafe](../config/safety.md#battery-level-failsafe).

To continue Mission Return without an RC or data link, set the _Auto modes_ bit in [COM_RCL_EXCEPT](../advanced_config/parameter_reference.md#COM_RCL_EXCEPT) or [COM_DLL_EXCEPT](../advanced_config/parameter_reference.md#COM_DLL_EXCEPT).

<!-- AUTO-GENERATED: mode_requirements_fixed_wing_auto_mission_return -->

### Mode Requirements — Fixed-Wing

The following requirements must be met to arm in this mode, or to switch to this mode when it is armed.

- [`mode_req_angular_velocity`](../flight_modes/mode_requirements.md#mode_req_angular_velocity) — Angular velocity
- [`mode_req_attitude`](../flight_modes/mode_requirements.md#mode_req_attitude) — Attitude/pose
- [`mode_req_global_position_relaxed`](../flight_modes/mode_requirements.md#mode_req_global_position_relaxed) — Position measurement updates in a global coordinate frame but accepts poor accuracy
- [`mode_req_home_position`](../flight_modes/mode_requirements.md#mode_req_home_position) — Global home reference must be set
- [`mode_req_local_alt`](../flight_modes/mode_requirements.md#mode_req_local_alt) — Local altitude relative to EKF2 origin ('0') position
- [`mode_req_local_position_relaxed`](../flight_modes/mode_requirements.md#mode_req_local_position_relaxed) — Position relative to EKF2 origin ('0') point but accepts poor accuracy
- [`mode_req_mission`](../flight_modes/mode_requirements.md#mode_req_mission) — Valid mission in autopilot's storage
- [`mode_req_prevent_arming`](../flight_modes/mode_requirements.md#mode_req_prevent_arming) — Mode prevents arming

<!-- END AUTO-GENERATED: mode_requirements_fixed_wing_auto_mission_return -->
<!-- AUTO-GENERATED: mode_requirements_rotary_wing_auto_mission_return -->

### Mode Requirements — Multicopter

The following requirements must be met to arm in this mode, or to switch to this mode when it is armed.

- [`mode_req_angular_velocity`](../flight_modes/mode_requirements.md#mode_req_angular_velocity) — Angular velocity
- [`mode_req_attitude`](../flight_modes/mode_requirements.md#mode_req_attitude) — Attitude/pose
- [`mode_req_global_position`](../flight_modes/mode_requirements.md#mode_req_global_position) — Position measurement updates in a global coordinate frame
- [`mode_req_home_position`](../flight_modes/mode_requirements.md#mode_req_home_position) — Global home reference must be set
- [`mode_req_local_alt`](../flight_modes/mode_requirements.md#mode_req_local_alt) — Local altitude relative to EKF2 origin ('0') position
- [`mode_req_local_position`](../flight_modes/mode_requirements.md#mode_req_local_position) — Position relative to EKF2 origin ('0') point
- [`mode_req_mission`](../flight_modes/mode_requirements.md#mode_req_mission) — Valid mission in autopilot's storage
- [`mode_req_prevent_arming`](../flight_modes/mode_requirements.md#mode_req_prevent_arming) — Mode prevents arming

<!-- END AUTO-GENERATED: mode_requirements_rotary_wing_auto_mission_return -->

## See Also

- [Return Mode](../flight_modes/return.md)
- [Mission Route Planning](../concept/mission_route_planning.md)
