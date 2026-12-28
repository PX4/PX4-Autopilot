# Mission Return Mode

<Badge type="tip" text="main (PX4 v2.0)" />

<img src="../../assets/site/position_fixed.svg" alt="Position fix required (e.g. GPS)" width="30px" />

Select **Mission Return** to end a mission early and follow its path back to Home.
For example, you can bring a cancelled delivery back to the launch site while keeping [Return mode](../flight_modes/return.md) configured to use rally points in an emergency.

Mission Return skips mission delays, `DO_JUMP` loops and camera commands.
It never selects a rally point.
It requires a valid mission, a global position estimate and a Home position.
You cannot arm in this mode.
You can assign Mission Return to an [RC mode switch](../config/flight_mode.md).

## Destination

[MIS_RTN_GOAL](../advanced_config/parameter_reference.md#MIS_RTN_GOAL) controls the destination independently of [RTL_TYPE](../advanced_config/parameter_reference.md#RTL_TYPE).

- `0` (default) follows the mission backwards to Home.
- `1` also allows the vehicle to continue forwards to the mission landing if it is closer.

For example, with the [mission route cache](../advanced/mission_route_cache.md), an aircraft 4 km along a 5 km mission flies 4 km back to Home with `0` or 1 km forwards to the landing with `1`.
On a waypoint-based return, PX4 compares mission item counts, which can favour the longer flight.

::: warning
A delivery landing can be the end of Mission Return with `MIS_RTN_GOAL=1`.
The vehicle lands there and stays on the ground.
If it has already passed the only landing, it can fly on to the last waypoint and hold there on a waypoint-based return.
Use `0` to fly home over intermediate landings.
:::

If Mission mode is already flying the [landing pattern](../flight_modes/return.md#mission-landing-pattern), a fixed-wing finishes the landing.
A multicopter or VTOL leaves the pattern for Home with `0` and completes it with `1`.

## Flight Path

### With the Mission Route Cache

Multicopters, fixed-wings and VTOLs with the cache use the [route-following Return planner](../concept/mission_route_planning.md#route-following-return).
They join a nearby mission leg and follow the route up to the first landing item.
After a delivery, the vehicle can therefore fly directly to a leg before the delivery.
Near a descending loiter it can fly below the outbound path, climbing only at the loiter or after it.

With `MIS_RTN_GOAL=1`, the planner compares horizontal distances along the route from the join point, including the final leg to Home.
The mission landing wins a tie.
A fixed-wing or VTOL still plans a [U-turn](../concept/mission_route_planning.md#u-turn) when needed, but the turn penalty does not affect this choice.

A VTOL follows the [flight mode of each leg](../concept/mission_route_planning.md#route-following-vtol), even in reverse.
It can complete a front transition already in progress when joining a forward-flight leg.

The vehicle [holds if it cannot plan a route](../concept/mission_route_planning.md#route-following-no-route), including when the mission exceeds the cache capacity.
It replans after a mission or geofence upload or a horizontal change to Home.
A fixed-wing already on final descent completes its landing.
Updating rally points does not interrupt Mission Return.

### Without the Mission Route Cache

Rovers and aircraft without the full cache follow the waypoints as in [Return type 4](../flight_modes/return.md#rtl_type_4).

- From Mission mode, the vehicle turns back to the previous waypoint or flies on to the next waypoint towards the landing.
  If it has yet to pass a waypoint, it turns at the first one.
- After a pause in Hold, it continues to the same waypoint.
  From another mode or after replacing the mission during the pause, it can fly directly to the closest eligible waypoint.
- A hovering vehicle below the path climbs before flying back.
  If already above Home, it can land there immediately.
- A VTOL skips the mission's transition commands along the way and transitions to hover for landing at Home.

::: warning
Avoid uploading a new mission during waypoint-based Mission Return.
The vehicle can fly straight to the first waypoint of the new mission.
After a takeover near the end of the flight back, selecting Mission Return again can send the vehicle to the last waypoint and back through the entire mission.
:::

### Arrival

At Home a negative [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) keeps the aircraft waiting above Home.
This is the default for fixed-wings, which circle there.
Otherwise the aircraft lands, waiting for the configured delay on a cached route.
A rover stops at its last waypoint.

## Failsafes

A failsafe that commands Return replaces Mission Return and uses the destination rules in `RTL_TYPE`.
Deleting the mission also triggers a switch to Return if available.
The [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) continues to use the estimate for the configured Return whenever available.
That estimate can describe a different destination from the one the vehicle is flying to.

The _Auto modes_ bit of [COM_RCL_EXCEPT](../advanced_config/parameter_reference.md#COM_RCL_EXCEPT) or [COM_DLL_EXCEPT](../advanced_config/parameter_reference.md#COM_DLL_EXCEPT) lets Mission Return continue after loss of the corresponding link.

## Mode Requirements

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
