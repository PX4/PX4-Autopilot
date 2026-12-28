# Mission Route Planning

<Badge type="tip" text="main (PX4 v2.0)" />

Mission route planning lets a vehicle use the uploaded mission as a _route_: the path through the position items of the mission, up to the first landing item.
Three features use the route.

- [Smart mission rejoin](#smart-mission-rejoin), for multicopters, fixed-wings and VTOL vehicles: rejoin the mission after leaving it, for example after manual repositioning or a GoTo.
  Enable it with [MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN) (off by default).
- [Route-following Return](#route-following-return), for multicopters, fixed-wings and VTOL vehicles: follow the mission route to a [rally point](../flying/plan_safety_points.md), to the mission landing, or back to Home.
  Select it with [RTL_TYPE=7](../flight_modes/return.md#rtl_type_7).
- [Mission Return](../flight_modes/mission_return.md) follows the route back to Home or on to the mission landing, independently of `RTL_TYPE`.

## Quick Start {#quick-start}

### Smart Mission Rejoin {#quick-start-rejoin}

Smart mission rejoin changes where a vehicle continues when Mission mode starts or resumes in the air.
Without it, the vehicle flies straight to the current mission item: the one it was flying to when it left the mission.
With it, the vehicle flies to a point on a nearby mission leg, the _branch-in point_, and continues the mission from there.

For example, a GoTo takes the vehicle next to a later leg of the mission.
When Mission resumes, the vehicle joins that later leg and skips the legs in between.

#### Enable

1. Check that the firmware is built with the [mission route cache](#parameters-and-build-configuration).
   SITL builds include it, but most flight controller builds do not: without it the parameters below do not exist.
2. Set [MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN) to `1`.

Multicopters, including helicopters and coaxials, fixed-wings and VTOL vehicles rejoin.
Other vehicles resume the mission as they do without smart rejoin.

#### Tune

[MIS_MC_SEG_DIST](../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST) (default 30 m) sets how strongly the vehicle keeps to the leg it was flying.
A leg is a candidate when it is at most this much farther from the vehicle than the nearest leg, and the leg the vehicle was flying wins among the candidates.

A fixed-wing, and a VTOL in fixed-wing mode, use [MIS_FW_SEG_DIST] (default 150 m) instead.
Set it above [NAV_LOITER_RAD]: otherwise a vehicle on a circle can join another leg than the one it was flying.
After an aborted landing it could then repeat a part of the mission instead of the landing.

- Larger: the vehicle keeps to the leg it was flying, even when another leg is closer.
- Smaller: the vehicle joins the nearest leg; `0` always joins the nearest leg.

In the figure the nearest leg is 15 m away.
With 30 m, the legs up to 45 m away are kept: if the vehicle was flying leg 1-2, 35 m away, it rejoins that leg.
With 10 m, only the legs up to 25 m away are kept, so it joins the nearest leg, 2-3.

![The vehicle projects onto four legs, 15, 35, 60 and 85 m away. With MIS_MC_SEG_DIST at 30 m the legs up to 15 + 30 = 45 m away are kept; with 10 m only the nearest leg, up to 25 m away](../../assets/mission_route_planner/mission_route_join_search_margin.svg)

These parameters also act on the rejoin:

| Parameter          | Effect on the rejoin                                                                                           |
| ------------------ | -------------------------------------------------------------------------------------------------------------- |
| [NAV_ACC_RAD]      | A multicopter closer than this to the landing it joins lands directly, without climbing back first.            |
| [NAV_MC_ALT_RAD]   | A multicopter more than this below the branch-in point climbs in place first.                                  |
| [NAV_FW_ALT_RAD]   | The same for a fixed-wing, which climbs on a circle.                                                           |
| [MIS_FW_UTURN_PEN] | Penalty for turning back on a `DO_JUMP` leg with no repeats left. See [Fixed-Wing](#rejoin-fixed-wing).        |
| [NAV_LOITER_RAD]   | The radius of the circle on which a fixed-wing, or a VTOL in fixed-wing mode, [turns around](#u-turn).         |
| [MIS_UTURN_TYPE]   | Whether a VTOL in fixed-wing mode turns around on a circle or [in hover](#u-turn-hover).                       |
| [GF_CONT_H_MARGIN] | The leg to the branch-in point keeps this distance from the geofence; see [Geofence Checks](#geofence-checks). |

[NAV_ACC_RAD]: ../advanced_config/parameter_reference.md#NAV_ACC_RAD
[NAV_MC_ALT_RAD]: ../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD
[NAV_FW_ALT_RAD]: ../advanced_config/parameter_reference.md#NAV_FW_ALT_RAD
[NAV_LOITER_RAD]: ../advanced_config/parameter_reference.md#NAV_LOITER_RAD
[MIS_UTURN_TYPE]: ../advanced_config/parameter_reference.md#MIS_UTURN_TYPE
[GF_CONT_H_MARGIN]: ../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN

#### When to Keep It Off

- Camera surveys: the rest of a paused survey leg has no images; see [Camera Surveys](#camera-surveys).
- Missions where no command may be skipped: joining a later leg skips the items in between.
- Flights near obstacles: the leg to the branch-in point is only checked against the geofence.

#### Messages

- `Rejoining mission route`: the vehicle flies to the branch-in point.
- `Route rejoin unavailable, holding`: the vehicle holds in Mission mode.
  A hold that ends within two seconds has no message, as in Return.

### Route-Following Return {#quick-start-return}

Route-following Return makes a multicopter, a fixed-wing or a VTOL return along the mission route instead of in a straight line.
The vehicle joins the route as with smart rejoin, follows it, and leaves it for a [rally point](../flying/plan_safety_points.md).
Without a usable rally point it follows the route to the mission landing, or back to the start of the route and then to [Home](#route-following-goals).

#### Enable {#return-enable}

1. Check that the firmware is built with the [mission route cache](#parameters-and-build-configuration), as for smart rejoin.
2. Set [RTL_TYPE] to `7`.
   `MIS_ROUTE_JOIN` does not need to be set.
3. Upload the mission, and the rally points Return may land at, before takeoff.
   Until Navigator reports a usable [plan](#route-following-return), the preflight checks show `No mission route for Return` and deny arming in every mode by default.
   A plan needs a global position and Home, so arming also waits for the first position fix.
   Setting [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` allows arming in another mode while the plan is unavailable.

#### Tune {#return-tune}

| Parameter          | Effect on the Return                                                                                                                                            |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [MIS_MC_SEG_DIST]  | Which leg a multicopter, or a VTOL in multicopter mode, joins, as for the rejoin.                                                                               |
| [MIS_FW_SEG_DIST]  | The same for a fixed-wing, and a VTOL in fixed-wing mode.                                                                                                       |
| [MIS_FW_UTURN_PEN] | How much extra route a fixed-wing, or a VTOL in fixed-wing mode, flies to avoid a U-turn. See [Fixed-Wing](#route-following-fixed-wing).                        |
| [MIS_UTURN_TYPE]   | Whether a VTOL in fixed-wing mode turns around on a circle or [in hover](#u-turn-hover), as for the rejoin.                                                     |
| [RTL_RP_SEG_DIST]  | Which legs the vehicle can leave for a rally point: the leg nearest to the rally point, and legs at most this much farther from the rally point.                |
| [RTL_DESCEND_ALT]  | When the vehicle leaves the route for a rally point, it flies at least this high above the rally point. It waits at most this high above a rally point or Home. |
| [RTL_LAND_DELAY]   | The wait above a rally point or Home before landing. A negative value holds there without landing. Not used at the mission landing.                             |
| [RTL_LOITER_RAD]   | The radius of the circle that a fixed-wing, or a VTOL in fixed-wing mode, flies around a rally point or Home.                                                   |
| [RTL_APPR_FORCE]   | A VTOL only uses rally points with a landing approach. See [VTOL](#route-following-vtol).                                                                       |

[MIS_FW_SEG_DIST]: ../advanced_config/parameter_reference.md#MIS_FW_SEG_DIST
[MIS_FW_UTURN_PEN]: ../advanced_config/parameter_reference.md#MIS_FW_UTURN_PEN
[RTL_DESCEND_ALT]: ../advanced_config/parameter_reference.md#RTL_DESCEND_ALT
[RTL_LAND_DELAY]: ../advanced_config/parameter_reference.md#RTL_LAND_DELAY
[RTL_LOITER_RAD]: ../advanced_config/parameter_reference.md#RTL_LOITER_RAD
[RTL_APPR_FORCE]: ../advanced_config/parameter_reference.md#RTL_APPR_FORCE

#### Keep in Mind {#return-keep-in-mind}

- The route sets the altitude: the vehicle does not climb to `RTL_RETURN_ALT`.
- The legs to and from the route are only checked against the geofence, not against obstacles.
- In flight, both a pilot request and a failsafe can start Return even if the last plan failed.
  If Return cannot find a plan from the current position, the vehicle [holds in Return and retries](#route-following-no-route).
  It does not land on its own there, so configure a [battery failsafe](../config/safety.md#battery-level-failsafe) that lands.

#### Messages {#return-messages}

- `No mission route for Return` is a preflight check based on Navigator's latest route report.
- `Return: no mission route, holding` comes from Navigator during an active Return.
  The vehicle brakes and holds immediately, and reports the hold only if its first timed retry fails about two seconds later.
- `Return: mission route found`: after the message above, Return has a plan again and continues.
- `Return: out of memory for mission route, holding` means Return could not allocate its route follower on activation.
  It uses the current position as the direct Return destination and may climb before holding there if `RTL_CONE_ANG` is zero.
- `RTL_TYPE 7 unavailable` means the vehicle is not a multicopter, fixed-wing or VTOL, or its firmware lacks the mission route cache.
  With the default `COM_ARM_RTL_REQ=1`, this blocks arming in every mode.
  With `COM_ARM_RTL_REQ=0` or once armed, the check only warns and Return uses the [type 0 destination rules](../flight_modes/return.md#rtl_type_0).

### Details

The rest of this page explains each rule:

- [Smart Mission Rejoin](#smart-mission-rejoin): what the vehicle flies, where the mission continues, `DO_JUMP` loops, selections and landings.
- [U-Turn](#u-turn): how a fixed-wing, or a VTOL in fixed-wing mode, turns around before it joins the route.
- [Geofence Checks](#geofence-checks): which legs are checked, and how a vehicle outside the geofence gets back in.
- [Vehicle Projection](#vehicle-projection) and [Point Projection](#point-projection): how the branch-in point is chosen.
- [Route-Following Return](#route-following-return), [Safe-Point Scoring](#safe-point-scoring) and [Route-Skip Shortcuts](#route-skip-shortcuts): the Return along the mission route (`RTL_TYPE=7`).
- [Parameters and Build Configuration](#parameters-and-build-configuration): adding the route cache to a flight controller build.

## Smart Mission Rejoin {#smart-mission-rejoin}

This section describes a multicopter; [Fixed-Wing](#rejoin-fixed-wing) and [VTOL](#rejoin-vtol) list what those vehicles do differently.

When Mission mode resumes a mission in flight with smart rejoin enabled, the vehicle:

1. Selects the _branch-in point_: the point on the route where it joins, with its altitude.
   See [Vehicle Projection](#vehicle-projection).
2. If it is more than [NAV_MC_ALT_RAD](../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD) below the branch-in altitude, it first climbs in place until it is within that distance.
3. Flies towards the branch-in point.
   From below, it gains the remaining height on the way.
   From above, it descends on the way.
   At the branch-in altitude, it flies level.
4. Continues along the mission leg, climbing or descending to the next item's altitude as needed.

![Side views of the approach to the branch-in point. Far below it, the vehicle climbs in place first. Within tolerance from below it climbs on the way, from above it descends on the way, and at the same altitude it flies level.](../../assets/mission_route_planner/mission_route_approach_altitude.svg)

Without smart rejoin, Mission applies the same climb-in-place rule using the altitude of its current mission item.

If a valid mission has no reachable branch-in point, the vehicle brakes and holds in Mission mode until it finds one.
This can happen while the mission or geofence is loading, or when the geofence blocks every candidate leg to the route.
A mission with a single waypoint has no leg to join, so the vehicle holds too.
While holding, Mission retries every two seconds.
It also retries as soon as the mission and its geofence have loaded and the mission has passed its feasibility check.
A finished mission is not rejoined: Mission mode holds, as it does without smart rejoin.

### Where the Mission Continues

When a vehicle rejoins a leg from waypoint A to waypoint B, it flies to the branch-in point first.
Mission normally continues to B.

If the current mission item is a command between A and B, the branch-in point determines whether it runs.

- If the branch-in point is within A's acceptance radius, Mission resumes at A and runs the commands there.
  This can repeat earlier commands at A.
- Otherwise, Mission skips the command and continues to B.

The acceptance radius is [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) in multicopter mode and can be larger in fixed-wing mode.
A command can be the current item if you selected it or paused while it was running.
Examples include a delay, a VTOL transition, or a gripper, winch or gimbal command with [MIS_COMMAND_TOUT](../advanced_config/parameter_reference.md#MIS_COMMAND_TOUT) set.

Skipped items do not run, but their speed, camera and gimbal settings still apply, as on any Mission resume.
If the joined leg is before the current item, the legs from there are flown again, with their commands.

Example: the mission has waypoint 6, a gripper release 7 and waypoint 8.

- Flying from waypoint 5 to 6, the vehicle is sent with a GoTo next to leg 6-8, far from leg 5-6: it continues to 8, and 6 and the release are skipped.
- Paused during the release and resumed from Hold near waypoint 6: it releases at 6, then flies to 8.
- Paused during the release, then sent 100 m along leg 6-8: it continues to 8 without the release.

### DO_JUMP Loops {#do-jump-loops}

The vehicle can branch in on the jump edge of the loop it is flying: the leg from the waypoint before the `DO_JUMP` back to the jump target.
Mission counts a repeat when it takes the jump, and the rejoin keeps that count:

- While repeats remain, the vehicle flies forward along the jump edge to the jump target, and flies the loop again.
- Once no repeats remain, the vehicle compares continuing around the loop with returning to the waypoint before the `DO_JUMP`.
  It takes the shorter route, including the [U-turn penalty](#rejoin-fixed-wing) in fixed-wing flight.

![A multicopter rejoins a DO_JUMP leg. With repeats left, it flies to the jump target. With no repeats left, it returns to the waypoint before the jump and continues after the loop.](../../assets/mission_route_planner/mission_route_join_loop_exit.svg)

If you pause on the jump edge of the last repeat, the counter already shows no repeats left.
Returning to the waypoint before the jump skips that last pass and can repeat commands at the waypoint.

If you pause during a command just before a `DO_JUMP`, the vehicle has not taken the jump yet.
Rejoining the jump leg can skip that command.
On the leg that leaves the loop, the [usual rule for interrupted commands](#where-the-mission-continues) applies.
Outside the preceding waypoint's acceptance radius, Mission skips both the command and the `DO_JUMP`.

### Starting and Uploading

With smart rejoin enabled, starting or continuing Mission while airborne attempts to join the route, including the first start after an upload or reboot and a new flight after disarming.
The join may skip earlier mission items, even on the first start.
Starting Mission on the ground follows the mission normally; a later airborne resume can use smart rejoin.

Uploading a new mission while the vehicle is following the existing one replaces it using normal mission handling.
If the vehicle is holding for a rejoin, the next attempt uses the latest mission and selected item.

### Selecting an Item

Selecting a mission item while Mission mode is paused makes it the current item of the next resume, like any other current item.
This includes `MAV_CMD_MISSION_START` with a first item, sent while Mission mode is not active.
The rejoin then flies the leg to that item if the leg is within the search margin; otherwise it may branch in before or after the item.
Selecting another item while Mission is following the route flies to it directly, as without smart rejoin.
Resetting the jump counters while the vehicle is flying to its branch-in point ends that join and sends the vehicle to the current item.

The rejoin branches in on a leg near the vehicle, and Mission continues the mission in order from there, also when the current item is in the landing sequence (from the `DO_LAND_START` item, or the landing item if there is none).
If `MAV_CMD_DO_LAND_START` is sent before entering Mission or while holding for a join, the vehicle may therefore rejoin an earlier leg before landing.
Once the vehicle is following the mission, the same command sends it directly to the landing sequence.

### Landing {#landing}

::: warning
If takeoff and landing share a pad, switching to Mission while airborne above it can cause the vehicle to land immediately.
Smart rejoin can select the landing leg even when the next mission waypoint is `TAKEOFF` or `VTOL_TAKEOFF`.
:::

If the rejoin would continue with a landing item, and the vehicle is horizontally within [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) of it, Mission lands directly.
This lets a paused descent continue without first climbing back to the approach altitude.
Outside that radius, for example after a GoTo during a paused descent, Mission [rejoins at the planned branch-in altitude](#smart-mission-rejoin).

### Camera Surveys {#camera-surveys}

We recommend leaving smart rejoin off for camera surveys because resuming a paused survey can leave gaps in the images.
With smart rejoin enabled, the vehicle skips the flight back to the previous survey waypoint.
The camera starts taking photos again only when the vehicle reaches the mission item it rejoins.

### Fixed-Wing {#rejoin-fixed-wing}

A fixed-wing rejoins like a multicopter, with these differences:

- If it flies away from the route, it first makes a [U-turn](#u-turn).
- It climbs, descends and holds on a circle, which is not checked against the geofence.
  It climbs first if it is more than [NAV_FW_ALT_RAD] below the branch-in point.
  If it arrives there more than [NAV_FW_ALT_RAD] too high, it circles down first.
- Near the `TAKEOFF` item it joins at the altitude of that item: from above it descends to it, from below it first climbs on a circle where it is.
  Gain a safe height before you switch to Mission.
- A fixed-wing needs the full landing sequence to line up and descend.
  The sequence starts at `DO_LAND_START`.
  Without that marker, it starts at the landing item.
  If the rejoin would target an item in the sequence, the aircraft flies to the current mission item instead.
- It does not join a mission with a [terrain-relative](../flight_modes_fw/mission.md#terrain-relative-altitude) item, because the altitude of that item is not known in advance.
  The vehicle flies to the current mission item, as without smart rejoin.
- [MIS_FW_UTURN_PEN] affects smart rejoin only on the [jump leg of a `DO_JUMP` loop](#do-jump-loops) with no repeats left.
  The aircraft compares flying the loop again with returning to the waypoint before the jump.
  It adds the penalty to the distance for the direction that requires a U-turn.
  For example, if returning requires a U-turn and flying the loop adds 400 m, the default penalty of 4000 m favours the loop.
  The penalty does not affect the choice of direction when the distance to the route exceeds the largest of the waypoint acceptance radius, `NAV_LOITER_RAD`, and 5 m.
- It does not join during the climbout of [Takeoff mode](../flight_modes_fw/takeoff.md): Mission then starts as without smart rejoin.

### VTOL {#rejoin-vtol}

A VTOL rejoins like a multicopter in multicopter mode and like a fixed-wing in fixed-wing mode, with these differences:

- It flies to the branch-in point in its current flight mode, and changes there to the flight mode of the joined leg.
  The `VTOL_TAKEOFF` and `DO_VTOL_TRANSITION` items of the mission set the flight mode of each leg.
  In a mission without these items, the vehicle keeps its current flight mode.
  After a [U-turn in hover](#u-turn-hover) it already changes to fixed-wing mode on the way to the branch-in point.
- To change to fixed-wing mode, it stops at the branch-in point, turns towards the next waypoint, and then transitions.
  If that waypoint is within `NAV_ACC_RAD`, it turns towards the one after it, so that the transition goes along the route.
  On a short leg, the VTOL may overshoot the next back transition point or landing site during the front transition.
  After a [quad-chute](../config/safety.md#quad-chute-failsafe) it stays in multicopter mode.
- To change to multicopter mode, it starts the transition before the branch-in point, so that it slows down near it.
- When [Mission resumes at the start of a leg](#where-the-mission-continues), the VTOL uses the flight mode planned for arrival at that waypoint.
  For example, if you pause during a front transition just after a winch operation, the VTOL may repeat the winch operation in hover.
- On a [`DO_JUMP` leg](#do-jump-loops), the [U-turn penalty](#rejoin-fixed-wing) applies in fixed-wing mode and during a front transition.
  It does not apply if the mission calls for multicopter mode on that leg.
- A transition resets the speed, so the vehicle flies at its default speed until the next speed item.
- A VTOL can rejoin the landing sequence if it stays in multicopter mode or the mission uses `VTOL_LAND`.
  With [NAV_FORCE_VT](../advanced_config/parameter_reference.md#NAV_FORCE_VT) enabled (the default), it can also rejoin in forward flight for a regular `LAND` command.
  Otherwise it flies to the current mission item, like a fixed-wing.

## Route-Following Return {#route-following-return}

With `RTL_TYPE=7`, Return uses the mission route as its return path.
Like smart rejoin, it needs firmware built with the [mission route cache](#parameters-and-build-configuration).
It supports multicopters, fixed-wings and VTOL vehicles.
On other configurations, [the preflight check](#return-messages) reports that type 7 is unavailable.
The rules below describe a multicopter; [Fixed-Wing](#route-following-fixed-wing) and [VTOL](#route-following-vtol) list what those vehicles do differently.

The _plan_ describes where the vehicle joins the route from its current position, which part of the route it follows, and where it lands or waits.

![The vehicle joins at the branch-in point and leaves at the selected branch-off. The other projection is closer to the rally point but requires following two more mission legs.](../../assets/mission_route_planner/mission_route_return_overview.svg)

In the figure, leaving on the upper leg gives the shorter total flight even though the lower leg passes closer to the rally point.
Return makes the plan in steps 1 to 3, then flies it in steps 4 to 7.

1. It selects the _branch-in point_, where the vehicle joins the route.
   It uses [vehicle projection](#vehicle-projection) with the current mission item as its reference.
2. For each [rally point](../flying/plan_safety_points.md), it finds candidate _branch-off points_: points on the route where the vehicle could leave it to fly to that rally point.
   See [Safe-Point Scoring](#safe-point-scoring).
3. It selects the rally point and branch-off point with the shortest flight from the branch-in point: along the route to the branch-off point, then from there to the rally point.
   That rally point is the _goal_.
   Without a usable rally point, the goal is the mission landing or Home.
   See [Goals](#route-following-goals).
   If a [shortcut](#route-skip-shortcuts) is available, the vehicle skips the route and continues at step 7 after reaching the goal.
4. The vehicle flies to the branch-in point as in [Smart Mission Rejoin](#smart-mission-rejoin).
5. It follows the route, forwards or backwards, to the branch-off point, or to the landing item.
6. For a rally point or Home, it flies the [final leg](#route-following-altitude) to the goal.
7. It lands at the goal, or holds above it.
   See [Landing](#route-following-landing).

Before Return starts, Navigator plans every two seconds, including on the ground.
While disarmed, it also plans right after an upload or a mission clear.
The preflight checks use its latest report, and the [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) uses its time estimate.
In flight, the time estimate can still reflect the previous plan for up to two seconds after an upload or a mission clear.
Each time Return starts, it plans again from the current position.
During Return it plans again only after an [upload or a new Home](#route-following-uploads), and every two seconds while it has [no plan](#route-following-no-route).
The time estimate during Return counts only the legs that are left.

The legs that Return adds to the route are checked against the loaded geofence, not against obstacles.
A vehicle outside the geofence gets back in by the same rules as for smart rejoin.
See [Geofence Checks](#geofence-checks).

### Goals {#route-following-goals}

When the route planner selects a goal, a usable rally point always wins over the mission landing and Home, even if one of them is closer.
For example, selecting Return on the way to a tight mission landing site can send the vehicle to a rally point with more room.

A rally point is not used if:

- It is outside the geofence.
- The point [RTL_DESCEND_ALT](../advanced_config/parameter_reference.md#RTL_DESCEND_ALT) above it is outside the geofence, for example more than [GF_MAX_VER_DIST](../advanced_config/parameter_reference.md#GF_MAX_VER_DIST) above Home.
- [GF_MAX_HOR_DIST](../advanced_config/parameter_reference.md#GF_MAX_HOR_DIST) is set (not 0), and the rally point is farther from Home than that distance minus [GF_CONT_H_MARGIN].
- Every leg from the route to it fails the [Geofence Checks](#geofence-checks).

Without a usable rally point, the goal is the mission landing or Home, whichever is the shorter flight from the branch-in point.

The distance to Home includes both the route back to the first position item (often `TAKEOFF`) and the horizontal leg from that item to Home.
For example, if the first item is 150 m back along the route and Home is another 300 m from it, a mission landing 250 m ahead wins.
The mission landing also wins a tie.

[Mission Return](../flight_modes/mission_return.md) skips the rally point search.
Its default goal is Home.
With [MIS_RTN_GOAL](../advanced_config/parameter_reference.md#MIS_RTN_GOAL) set to `1`, it compares the two route distances without adding the fixed-wing U-turn penalty.

### Altitude {#route-following-altitude}

When following the mission route to a rally point or Home, Return flies the final leg level and descends above the goal.
The route sets the altitude independently of [RTL_RETURN_ALT](../advanced_config/parameter_reference.md#RTL_RETURN_ALT).

- For a rally point, use the higher of the route altitude at the branch-off point and `RTL_DESCEND_ALT` above the rally point.
  The vehicle reaches that altitude before leaving the route.
- For Home, use the altitude of the mission's first position item, the last route item before Home when flying in reverse.

For example, a rally point 20 m above Home with `RTL_DESCEND_ALT` set to 30 m requires an arrival at least 50 m above Home.
Return climbs to 50 m before leaving a 30 m route and stays level on a 100 m route.

### Landing {#route-following-landing}

#### At a Rally Point or Home

- The vehicle waits [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) above the goal, then lands.
  It waits at most `RTL_DESCEND_ALT` above the goal.
  If it arrives higher, it first descends to that height.
- A negative delay holds above the goal without landing.
- Switching to another mode, such as [Hold](../flight_modes_mc/hold.md), cancels the wait.
  If the pilot switches back to Return and it selects the same goal, the full delay starts again when the vehicle reaches the wait point.
- The landing uses [RTL_PLD_MD](../advanced_config/parameter_reference.md#RTL_PLD_MD) for precision landing.

#### At a Mission Landing

Return flies the landing item as Mission mode does, using that item's precision landing setting.
The landing starts without an `RTL_LAND_DELAY` wait.
If Return is selected while Mission is already flying a [recognised landing pattern](../flight_modes/return.md#mission-landing-pattern), Mission continues the landing.

### Along the Route

- Waypoint hold times and loiter times are skipped; a `LOITER_TO_ALT` item still changes altitude.
- Return ignores `DO_JUMP` items: after the last item of a loop it flies on to the item after the jump, and the repeat counts do not change.
- Speed changes, camera and gimbal commands of the mission are not applied again: Return flies at the default cruise speed, [MPC_XY_CRUISE](../advanced_config/parameter_reference.md#MPC_XY_CRUISE) or, on a fixed-wing, [FW_AIRSPD_TRIM](../advanced_config/parameter_reference.md#FW_AIRSPD_TRIM), which its time estimate also assumes.
- The current mission item moves along with the route.
  Return reports reached items for positions it flies on the route and for touchdown at the uploaded mission landing.
  Landing at a rally point or Home completes Return and leaves the current item and jump counts unchanged at touchdown.
  After disarming, a previously active mission can restart from the beginning if its final item was current.
- Selecting a mission item while Return is active does not change the plan.
  The next route item Return reaches replaces the selection.

### Without a Plan {#route-following-no-route}

Return has no plan when:

- The vehicle has no global position or no Home position yet: Mission checks the mission only once it has both.
- No mission is uploaded, or Mission has not checked it against the current geofence yet, or rejected it.
- The mission or the rally points are still loading into the route cache, or the mission does not fit in the cache.
- The mission has an item with a [terrain-relative altitude](../flight_modes_fw/mission.md#terrain-relative-altitude), which only fixed-wings support: the altitude of that item is not known in advance.
- The geofence is loading or unavailable.
- No goal can be reached through the route, for example because every leg to the route crosses the geofence.
- No rally point is usable, the mission has no landing, and Home is not used, for example because the first position item is not higher than Home.

Without a plan:

- Before arming, the preflight checks show `No mission route for Return` until Navigator reports a usable plan.
  Right after an upload, Navigator reports no plan until it has planned with the loaded upload.
  By default arming is denied in every mode.
  Setting [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` allows arming in another mode.
- In flight, a pilot or failsafe can start Return regardless of the previous route report, provided the [usual Return requirements](../flight_modes/return.md) are met, including a global position and Home.
  Return plans from the current position on entry.
  If it cannot find a plan on entry or loses its plan later, the vehicle brakes and holds where it stops, at its altitude.
  The mission is not marked finished.
  It does not land there on its own, so configure a [battery failsafe](../config/safety.md#battery-level-failsafe) that lands.
- While airborne, Return plans again every two seconds, and after each [upload](#route-following-uploads).
  It continues once it has a plan.
  A failed attempt keeps the hold point.
- A hold that ends within two seconds has no message.
  If Return still has no plan after two seconds, it reports `Return: no mission route, holding`, and `Return: mission route found` once it has a plan again.
- A touchdown does not end the hold, as in Hold mode.
  If [COM_DISARM_LAND](../advanced_config/parameter_reference.md#COM_DISARM_LAND) is above 0 (default 2 s), the vehicle disarms after that time on the ground.
- A Return started on the ground stays there, with or without a plan, and reports itself complete, as the other return types do.
  It stays there also if the land detector then reports a takeoff, for example when the vehicle is lifted by hand.

### Uploads During Return {#route-following-uploads}

While the vehicle is airborne, Return responds to two kinds of change, including during the final descent or a precision landing.

- Uploading a mission, rally points or a geofence invalidates the plan.
  The vehicle brakes and [holds](#route-following-no-route) while the upload loads and is checked, then replans from its current position.
  Uploading in parts can interrupt flight once per part.
  Clearing the mission leaves the vehicle holding.
- Moving Home horizontally, for example with `MAV_CMD_DO_SET_HOME`, triggers an immediate replan.
  An altitude-only correction to Home, such as the one PX4 can make after takeoff, preserves the plan.

Return scores the goals again from its current position using the updated data.
If Return was waiting above a rally point or Home and selects it again, the full wait starts again on arrival.
For example, moving Home during the descent can send the vehicle to the new Home if that goal wins again.
Once the vehicle touches down, an update does not start another flight.

### Fixed-Wing {#route-following-fixed-wing}

A fixed-wing follows the rules above, with these differences:

- It circles where a multicopter climbs in place or holds without a plan.
  It also circles at the branch-in point to lose height, if it arrives there more than [NAV_FW_ALT_RAD](../advanced_config/parameter_reference.md#NAV_FW_ALT_RAD) too high.
  The radius is [NAV_LOITER_RAD](../advanced_config/parameter_reference.md#NAV_LOITER_RAD), and these circles are not checked against the geofence.
- Return penalises U-turns by adding [MIS_FW_UTURN_PEN](../advanced_config/parameter_reference.md#MIS_FW_UTURN_PEN) to the distance it uses to compare routes.
  For example, with the default penalty of 4000 m, Return chooses a rally point 3 km ahead over one 1 km behind.
  The penalty does not affect the choice of direction when the distance to the route exceeds the largest of the waypoint acceptance radius, `NAV_LOITER_RAD`, and 5 m.
- If it has to turn back anyway, it first makes a [U-turn](#u-turn).
- It flies the final leg to a rally point or Home at least `RTL_DESCEND_ALT` above the goal (a multicopter flies to Home at the altitude of the mission's first position item).
- At a rally point or Home, it flies to a circle with the radius [RTL_LOITER_RAD](../advanced_config/parameter_reference.md#RTL_LOITER_RAD) around the goal.
  On this circle it descends to `RTL_DESCEND_ALT` above the goal, waits for `RTL_LAND_DELAY`, and lands as in [Land mode](../flight_modes_fw/land.md).
  Fixed-wing airframes set `RTL_LAND_DELAY` to -1 by default: the vehicle then keeps circling and does not land.
  A rally point or Home is not used if this circle leaves the geofence.
  If you change `RTL_LOITER_RAD` during Return, switch to another mode and back to Return, so that the new circle is checked.
- If Return starts within `RTL_LOITER_RAD` plus the waypoint acceptance radius of the rally point or Home, the vehicle is already on the circle and continues from there.
  Below `RTL_DESCEND_ALT` above the goal, it climbs on the circle first.
- If Return joins the leg to the mission landing, it uses the approach waypoint (the last position item before `LAND`) as the start of the planned descent.
  If the join is more than one waypoint acceptance radius past that waypoint, Return warns the operator and flies back along the leg before turning towards the landing point.
  Allow room for the turn at the waypoint, as the geofence check only covers the straight legs.
- If an upload or a new Home arrives during its final descent, it finishes the landing instead of holding near the ground.
  At a mission landing, the final descent is the whole leg to the landing item.

### VTOL {#route-following-vtol}

A VTOL flies each leg in the mode specified by the mission, either multicopter (MC) or fixed-wing (FW).
At the branch-in point and at waypoints, Return uses the [same transition steps as Mission mode](#rejoin-vtol) if the next leg requires a different mode.

- If route-following Return or Mission Return starts during a front transition, the VTOL can finish the transition on a fixed-wing leg.
  It brakes for a multicopter leg, a turn in hover, a climb in place, a direct landing or a hold.
- If a front transition is skipped or interrupted, Return continues in multicopter mode.
- When switching from MC to FW at the branch-in point, the VTOL may skip the first waypoint in the return plan to avoid turning back.
- At Home or a rally point, the VTOL lands vertically.
  In fixed-wing mode it circles before transitioning to multicopter mode. In multicopter mode it waits above the goal.
  Return checks that the circle fits inside the geofence even when the VTOL starts in multicopter mode, since it may arrive in fixed-wing mode.
- If a rally point has [landing approaches](../flight_modes_vtol/return.md#vtol-rally-point-approach-loiters), PX4 uses the wind to choose where to circle in fixed-wing mode.
  If the geofence blocks that circle or either connecting leg, the VTOL circles around the rally point instead.
  With [RTL_APPR_FORCE] enabled, Return requires a configured approach for rally points, except after a quad-chute.
  Home needs no approach. If no rally point qualifies, Return [compares Home and the mission landing](#route-following-goals).
- At a mission landing, the VTOL can land in fixed-wing mode if it arrives in that mode at a `LAND` item and [NAV_FORCE_VT](../advanced_config/parameter_reference.md#NAV_FORCE_VT) is disabled.
  A `VTOL_LAND` item always calls for a vertical landing.
- After a [quad-chute](../config/safety.md#quad-chute-failsafe), the VTOL stays in multicopter mode and no longer needs room for a circle.
  If already flying towards a landing approach, it reaches the approach before returning to the rally point.

## U-Turn {#u-turn}

A fixed-wing, or a VTOL in fixed-wing mode, needs room to turn around.
If it joins the route while it flies away from it, it first makes a U-turn at a place that the planner has checked against the geofence.
Then it flies to the branch-in point.
Smart mission rejoin and route-following Return do this in the same way.

The vehicle makes a U-turn if its course over ground points more than 90° away from:

- The direction in which it will follow the joined leg, if the leg is within [NAV_LOITER_RAD] or, if larger, the waypoint acceptance radius.
- The direction to the branch-in point, if the leg is farther away, or if the vehicle [already circles](#u-turn-hold).

For example, a fixed-wing flies from waypoint 4 to waypoint 5 when Return starts.
To return to a rally point near waypoint 3, it has to fly back along the leg, so it makes a U-turn.
To return to a rally point near waypoint 6, it flies on along the leg without a U-turn.

### On a Circle {#u-turn-circle}

By default the vehicle turns on a circle with the radius `NAV_LOITER_RAD`:

1. It flies clockwise around a point straight ahead of it, 1.2 times the radius away.
2. If the branch-in point is higher, it climbs to that altitude on the circle.
3. It leaves the circle when its course is within 45° of the line from the centre of the circle to the branch-in point, and follows that line.

If the branch-in point is inside the circle, it moves along the leg to where the leg leaves the circle.

The planner checks a new circle, and the line on which the vehicle leaves any circle, against the geofence.
A new circle is checked with a radius of at least twice the smallest turn radius of the vehicle, V² / (9.81 × tan([FW_R_LIM](../advanced_config/parameter_reference.md#FW_R_LIM))).
A fast vehicle needs this space, because it flies towards the centre and then has to swing onto the circle.
For example, 29 m/s and a roll limit of 35° need a radius of 245 m.
Wind of 15 m/s or more, or unknown wind, doubles the radius of the circle in this check.
Weaker wind adds less, and the circle also moves downwind by the added length.
For example, with a radius of 80 m and a wind of 6 m/s, the check uses a radius of 112 m and moves the circle 32 m downwind.

If there is no room inside the geofence, a VTOL [turns in hover](#u-turn-hover).
A fixed-wing then flies straight to the branch-in point, and turns where it is.

### From Hold {#u-turn-hold}

In Hold, a fixed-wing, or a VTOL in fixed-wing mode, already flies on a circle.
From there it joins the route where the route leaves the circle, also if it needs no U-turn.
If it needs one, it stays on the Hold circle until its course fits, as in step 3 above.
Every failsafe Return starts like this, because the vehicle first holds for a few seconds ([COM_FAIL_ACT_T](../advanced_config/parameter_reference.md#COM_FAIL_ACT_T)).

If there is a waypoint inside the circle, Return goes past it and joins the leg after it.
In these cases the route is joined inside the circle, and for a U-turn the vehicle flies a new circle ahead:

- Mission has a waypoint inside the circle, because its commands have to run.
- Return leaves the route inside the circle, or only has the landing leg left after it.
- The mission changes the flight mode of a VTOL at a waypoint inside the circle.

### In Hover {#u-turn-hover}

A VTOL turns in hover if there is no room for the circle, or always if [MIS_UTURN_TYPE] is `1`.
It also turns in hover if it is still in the transition to fixed-wing mode.

1. It transitions to multicopter mode and brakes straight ahead.
2. It stops, and climbs if the branch-in point is higher.
3. It turns towards the branch-in point and transitions to fixed-wing mode on the way there.
   Within the waypoint acceptance radius of the branch-in point, it turns along the route instead.

### Limits {#u-turn-limits}

- The vehicle does not descend during the turn, except within the waypoint acceptance radius of the branch-in point.
  After a circle it loses the remaining height where it joins the route, and after a transition along the route.
- After a turn in hover beside the route, the transition can take the vehicle across the route.
  In simulation it flew up to 60 m past it at 15 m/s, and 210 m at 29 m/s.
- These are not checked against the geofence:
  - A circle that the vehicle is already on, or that it flies to after a GoTo.
  - The turn of a fixed-wing that has no room for the circle.
  - A turn in hover: the distance that the VTOL needs to brake, the way from there to the branch-in point, and the transition.
  - Any turn that starts outside the geofence.
- The time estimate of Return does not include the turn.

## Geofence Checks {#geofence-checks}

Before selecting a branch-in point, the planner checks the leg from the vehicle to that point against the polygons and circles of the loaded geofence.
For Return it also checks the segment from each branch-off point to its rally point, the segment from the first position item to Home, and the direct segment of a [route-skip shortcut](#route-skip-shortcuts).
A leg that touches or crosses a fence boundary is rejected.
With a [contingency geofence](../config/safety.md#contingency-geofence), the leg must also stay [GF_CONT_H_MARGIN](../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN) away from these boundaries, like a mission leg.
Mission legs passed the altitude and distance-from-home limits in the mission check, so points on them are not checked against those limits again.
Rally points and Home are checked against every limit.
For a fixed-wing or a VTOL, so is the circle it flies around them.

The circle of a [U-turn](#u-turn) is checked before the vehicle flies it: the way to a new circle, the circle, and the line from there to the branch-in point.
If there is no room inside the geofence, the vehicle turns in another way.

The other checks cover straight segments.
Leave clearance around exclusion zones because the vehicle can start turning within the waypoint acceptance radius.
A VTOL also flies straight on during a front transition, past a waypoint that is close.

The check depends on where the vehicle is, relative to these polygons and circles:

| Vehicle                                                  | Leg to the branch-in point                                        |
| -------------------------------------------------------- | ----------------------------------------------------------------- |
| Inside, more than `GF_CONT_H_MARGIN` from every boundary | Keeps `GF_CONT_H_MARGIN` from the boundaries.                     |
| Inside, but within `GF_CONT_H_MARGIN` of a boundary      | Must not touch a boundary, but may run within the margin.         |
| Outside an inclusion area, or inside an exclusion area   | Not checked, so that the vehicle can fly back in along the route. |

A vehicle that only breaches `GF_MAX_HOR_DIST` or `GF_MAX_VER_DIST` gets no exemption: its leg is checked as in the first two rows.
With `GF_CONT_H_MARGIN` at 0 (the default), the leg must only not touch a boundary.
Segments that start at a rally point or Home always keep `GF_CONT_H_MARGIN`, also while the vehicle flies back in.
The same rules apply to the direct flight to a landing within its acceptance radius (see [Landing](#landing)).

The planner checks the candidates kept by [Point Projection](#point-projection), up to four, once the route has been scanned.
A candidate that fails is removed before the search margin is applied, so it cannot hide a farther candidate among the four.

While the fence is loading, [Smart Mission Rejoin](#smart-mission-rejoin) and [route-following Return](#route-following-no-route) hold and retry.
The planner does not find detours around fences.

## Vehicle Projection

To rejoin the route, the planner projects the current vehicle position onto the mission path and chooses a "branch-in" point.
The vehicle may have left the route (for example with a GoTo), so the planner picks the point that best preserves mission continuity.

The branch-in point is chosen in three phases:

**Phase 1: Identifying valid candidates:**

The vehicle is projected onto the route as described in [Point Projection](#point-projection).
Candidates must pass the [Geofence Checks](#geofence-checks) before selection.

**Phase 2: Selecting the best branch-in point:**

The best candidate is chosen with a priority system:

- Priority 1: a candidate is selected immediately if it lies on the segment the vehicle is expected to be flying.
  Return takes this leg from the order of items in the uploaded mission.
  For example, with waypoints 4, 5 and 6 and waypoint 5 as the current target, Return gives leg 4-5 priority even when it was flying from 6 towards 5 before replanning.
  Smart mission rejoin can also identify the `DO_JUMP` segment Mission was flying.
  This includes the vertical segment being flown at takeoff or landing (see [Stacked Waypoints](#stacked-waypoints)).
- Priority 2: if no candidate matches Priority 1, the planner scores each candidate by summing the following distances, and keeps the lowest:
  - Cross-track distance: from the vehicle to the projection on the route.
  - Distance along the route to the last-flown segment: from the projection, following the mission path to whichever end of the last-flown segment is closer.
    This selects the candidate that gets the vehicle back to where it was last flying if available, or the best match for a close in-sequence segment if it is not.

**Example 1:**

The outbound and inbound legs of this mission run close to each other.
While on the outbound leg, the vehicle deviates east to a GoTo location (e.g. due to incoming traffic).
The GoTo location is closer to the inbound leg, but both legs are within the margin, so the projection step returns one candidate on each.
The outbound leg is the segment the vehicle is expected to fly, so it wins on Priority 1.
It would also win on Priority 2: from the inbound projection, the route back to the outbound leg covers almost the whole mission.
The vehicle rejoins the outbound leg and continues the mission.

![Branch-in selection on a mission with outbound and inbound close segments](../../assets/mission_route_planner/mission_route_planner_segment_selection.png)

**Example 2:**

The vehicle is flying north and deviates to a GoTo location that has two valid branch-in candidates.
Neither projection lies on the current segment, so each candidate is scored by summing its cross-track distance and the distance along the route to the last-flown segment.
Take the candidate projected onto the east segment.
Its score is the cross-track distance (166.95 m) plus the distance along the route back to the last-flown segment (the red lines).
The distance labels in the image add up along this path, so the last label (541.02 m) is the score.
The closer end of the last-flown segment is used, and the along-route distance is the sum of the straight lines between waypoints.
The other candidate, projected onto the south segment, wins because its total distance is smaller.

![Branch-in scoring when no candidate lies on the current segment](../../assets/mission_route_planner/mission_route_planner_segment_selection_2.png)

**Phase 3: Determining the branch-in altitude:**

- Linear interpolation: by default the altitude is interpolated between the start and end waypoint altitudes of the segment (for example, rejoining on segment 2-3 interpolates between waypoint 2 and waypoint 3).
- Special case (land): if the branch-in point falls on a land segment, the previous waypoint altitude is used.
- Special case (vertical segments): if both waypoints of the segment share the same latitude and longitude ([stacked waypoints](#stacked-waypoints)), the segment end waypoint altitude is used.
- If the next position item is a [landing](#landing) or a `TAKEOFF` approached in reverse, the branch-in uses the vehicle's current altitude when it is within `NAV_ACC_RAD` horizontally of that item.

**`DO_JUMP` loop segments:** the vehicle can also branch-in on a loop edge.
A loop edge is projected and scored like any other segment, so it competes as an ordinary candidate.
This matters because the loop edge might be the only valid candidate, for example after a GoTo close to the loop edge.

What happens after joining a loop is described in [DO_JUMP Loops](#do-jump-loops).

## Safe-Point Scoring {#safe-point-scoring}

For route-following Return, the planner projects each rally point onto the route as described in [Point Projection](#point-projection), with the margin [RTL_RP_SEG_DIST](../advanced_config/parameter_reference.md#RTL_RP_SEG_DIST).
Each projection is a candidate branch-off point, where the vehicle would leave the route for that rally point.
Branch-off segments must pass the [Geofence Checks](#geofence-checks).

The planner scores each candidate by the distance along the route from the branch-in point to the branch-off point, plus the distance from the branch-off point to the rally point.
The candidate with the lowest score wins, and the vehicle follows the route in the direction of the shorter path.

![Two projections qualify. Leaving the upper leg costs 60 m along the route plus 40 m to the rally point. Leaving the lower leg costs 300 m plus 20 m. The 100 m route wins.](../../assets/mission_route_planner/mission_route_return_scoring.svg)

A rally point projected onto a `DO_JUMP` loop edge is only usable when the vehicle joins the route on that same loop edge.
This keeps a Return from entering a loop just to reach a branch-off point.

## Route-Skip Shortcuts {#route-skip-shortcuts}

Each time Return plans, it checks for a shortcut only to the goal it has selected.
It keeps flying that plan even if the vehicle later passes over Home.
Every shortcut must pass the [geofence checks](#geofence-checks).
If the direct flight to a rally point or Home is blocked, Return follows the route to it.
A blocked direct flight to the mission landing leaves Return [without a plan](#route-following-no-route).

### Near the Goal

Within [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) horizontally of the selected goal, the following rules take priority at any altitude.

- At a rally point or Home, start the configured [wait or landing](#route-following-landing) regardless of which mission item is next.
  For example, Return can land back at Home during the takeoff climb above it.
- At a mission landing, start landing if the landing item is next on the planned route, as when resuming a descent after switching to Hold.
  If an earlier leg passes over the site, fly the remaining waypoints first.

![The final leg from the first position item to Home, viewed from above. Within NAV_ACC_RAD of Home, Return starts the wait or landing from any altitude. Farther away but within NAV_ACC_RAD of the leg, it flies to the point above Home at the planned leg altitude.](../../assets/mission_route_planner/mission_route_return_shortcuts.svg)

### On the Final Leg to a Rally Point or Home

The final leg runs from the branch-off point to the rally point, or from the mission's first position item to Home.
Outside the goal radius, a vehicle within `NAV_ACC_RAD` horizontally of that segment can aim directly for the point above the goal at the [planned leg altitude](#route-following-altitude).
Return follows the [branch-in altitude rules](#smart-mission-rejoin), even above the geofence ceiling or below its floor.
The [horizontal geofence checks](#geofence-checks) still apply.

For example, `TAKEOFF` is 200 m from Home and 50 m above it, and `NAV_MC_ALT_RAD` is 20 m.
Halfway Home, the pilot switches to Hold, changes altitude with GoTo and selects Return again with Home still the goal.

- From 80 m above Home, the vehicle descends towards 50 m as it flies the remaining 100 m.
- From 20 m above Home, the vehicle is 30 m below the leg and first climbs in place.
  At 30 m above Home it is within tolerance and can start flying towards Home while climbing towards 50 m.

![Side views of the approach to the point above Home or the rally point. Far below the planned leg altitude, Return climbs in place first. Within tolerance from below it climbs on the way, from above it descends on the way, and at the same altitude it flies level.](../../assets/mission_route_planner/mission_route_approach_altitude.svg)

## Point Projection

This is the projection step of the [Vehicle Projection](#vehicle-projection) and the [Safe-Point Scoring](#safe-point-scoring) above.

The planner draws a perpendicular projection from the point onto every route segment and keeps the four closest as candidates.
After the [Geofence Checks](#geofence-checks), a candidate is kept only if its cross-track distance is within a search margin of the closest candidate left.
The search margin is [MIS_MC_SEG_DIST](../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST) for a multicopter, [MIS_FW_SEG_DIST](../advanced_config/parameter_reference.md#MIS_FW_SEG_DIST) for a fixed-wing, and [RTL_RP_SEG_DIST](../advanced_config/parameter_reference.md#RTL_RP_SEG_DIST) for rally points.
Projections beyond the four closest are dropped, even inside the margin.
They are never checked against the geofence either, which limits the planner in two cases:

- If the four closest projections all fail the geofence check, the rejoin cannot be planned, even when a farther leg has a clear path.
- If only some of them fail, the branch-in point is selected among the ones left.
  A leg beyond the four closest is not considered, even when it would win the selection in Phase 2 of [Vehicle Projection](#vehicle-projection).

The mission route planner supports [`DO_JUMP`](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_JUMP) mission loop commands.
The active jump segment is the segment running from the waypoint before the jump command to the first position waypoint at the jump target.
A point projects onto a loop segment using the same cross-track and margin rule as any other segment.

::: details Click here for more detail on how projections land on segments and corners

A projection is normally perpendicular to the point on a segment, but it is only kept if it is a _local minimum_ of the distance to the route.
This rule decides what happens at a waypoint, where two segments meet:

- An interior projection, one that lands part-way along a segment, is always kept.
- A projection that lands exactly on a waypoint (a corner) is kept only at the end of the route, or when the previous segment and the current segment both project onto that same shared corner.
  This happens when two consecutive segments form a V-shape and the point is closest to the apex:

```text
 A \      / C
    \    /          P projects onto corner B from both segments.
     \  /           Both projections land on B, so the shared
    B \/            corner is kept as a single candidate.

       ^
       P
```

This is why some projections in the images below land on a waypoint instead of perpendicular to a segment.
:::

The example below uses a large margin.
The mission route is drawn in white and projections in green.
The images also show rally points (`R`) and their projections, which route-following Return uses.

![Point projection with a large search margin](../../assets/mission_route_planner/mission_route_planner_large_search_margin.png)

Here is the same route with a smaller margin.
Some projections are dropped because their cross-track distance is greater than the closest projection's cross-track distance plus the margin.

![Point projection with a small search margin](../../assets/mission_route_planner/mission_route_planner_small_search_margin.png)

With a margin of zero, each point keeps only its single closest projection.

<a id="stacked-waypoints"></a>

::: details Click here to see how stacked waypoints (same latitude and longitude) are handled

Two consecutive waypoints that share latitude and longitude form a vertical segment, for example a climb waypoint above `TAKEOFF` or a descent waypoint above `LAND`.
Every point projects onto such a segment at the same spot.
The vehicle keeps the vertical segment as a candidate when it matches the current mission index, at both `LAND` and `TAKEOFF`.
A vehicle that drifts during a landing therefore keeps `LAND` as its first target.
This exception is disabled during an active `DO_JUMP`.

**Limitation**: after a distant GoTo while targeting `LAND`, the vertical segment at `LAND` can still be selected.
The vehicle may then fly a diagonal path back to the route end instead of joining a closer leg.
It flies that path at the approach altitude.

:::

## Parameters and Build Configuration

| Setting            | Purpose                                                            | Default |
| ------------------ | ------------------------------------------------------------------ | ------- |
| [MIS_ROUTE_JOIN]   | Enable smart rejoin when Mission resumes a mission in flight.      | `0`     |
| [MIS_MC_SEG_DIST]  | Multicopter: search margin for the leg to rejoin, also for Return. | 30 m    |
| [MIS_FW_SEG_DIST]  | Fixed-wing: search margin for the leg to rejoin, also for Return.  | 150 m   |
| [MIS_FW_UTURN_PEN] | Fixed-wing: extra route length accepted to avoid a U-turn.         | 4000 m  |
| [MIS_UTURN_TYPE]   | `1`: a VTOL makes its [U-turns](#u-turn) in hover.                 | `0`     |
| [RTL_TYPE]         | `7` selects route-following Return.                                | `0`     |
| [RTL_RP_SEG_DIST]  | Search margin for the leg next to each rally point.                | 30 m    |

[MIS_ROUTE_JOIN]: ../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN
[MIS_MC_SEG_DIST]: ../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST
[RTL_TYPE]: ../advanced_config/parameter_reference.md#RTL_TYPE
[RTL_RP_SEG_DIST]: ../advanced_config/parameter_reference.md#RTL_RP_SEG_DIST

`CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE` must be greater than zero and large enough for the entire uploaded mission.
The parameters above, except `RTL_TYPE`, only exist in firmware built with a non-zero cache size.
POSIX builds (SITL and Linux boards) default to 500 mission items and other boards to 0; `px4_fmu-v6c_visionTargetEstStatic` sets 300.
To use smart rejoin on a NuttX board, set the cache size in the board configuration and check that the RAM fits; see the [mission route cache](../advanced/mission_route_cache.md) for its memory use.
Builds with the cache also raise the Navigator task stack, and the route planner reserves 312 bytes of static RAM per slot of `CONFIG_NAVIGATOR_SAFE_POINT_BATCH_SIZE` (16 by default; `px4_fmu-v6c_visionTargetEstStatic` sets 32, about 10 KB; smart rejoin uses one slot, route-following Return all of them for the rally points):

```ini
CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE=300
```

Mission can fly an oversized mission with smart rejoin disabled.
A vehicle attempting a smart rejoin or route-following Return in flight holds if the mission exceeds the cache capacity.
