# Mission Route Planning

<Badge type="tip" text="main (PX4 v2.0)" />

Mission route planning lets a multicopter use the uploaded mission as a _route_: the path through the position items of the mission, up to the first landing item.
Two features use the route:

- [Smart mission rejoin](#smart-mission-rejoin): rejoin the mission after leaving it, for example after manual repositioning or a GoTo.
  Enable it with [MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN) (off by default).
- [Route-following Return](#route-following-return): follow the mission route to a [rally point](../flying/plan_safety_points.md), to the mission landing, or back to Home.
  Select it with [RTL_TYPE=7](../flight_modes/return.md#rtl_type_7).

## Quick Start {#quick-start}

### Smart Mission Rejoin {#quick-start-rejoin}

Smart mission rejoin changes where a multicopter continues when Mission mode starts or resumes in the air.
Without it, the vehicle flies straight to the current mission item: the one it was flying to when it left the mission.
With it, the vehicle flies to a point on a nearby mission leg, the _branch-in point_, and continues the mission from there.

For example, a GoTo takes the vehicle next to a later leg of the mission.
When Mission resumes, the vehicle joins that later leg and skips the legs in between.

#### Enable

1. Check that the firmware is built with the [mission route cache](#parameters-and-build-configuration).
   SITL builds include it, but most flight controller builds do not: without it the parameters below do not exist.
2. Set [MIS_ROUTE_JOIN](../advanced_config/parameter_reference.md#MIS_ROUTE_JOIN) to `1`.

Only multicopters rejoin, including helicopters and coaxials, which report as rotary wing.
Other vehicles, including VTOL vehicles in hover, resume the mission as they do without smart rejoin.

#### Tune

[MIS_MC_SEG_DIST](../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST) (default 30 m) sets how strongly the vehicle keeps to the leg it was flying.
A leg is a candidate when it is at most this much farther from the vehicle than the nearest leg, and the leg the vehicle was flying wins among the candidates.

- Larger: the vehicle keeps to the leg it was flying, even when another leg is closer.
- Smaller: the vehicle joins the nearest leg; `0` always joins the nearest leg.

In the figure the nearest leg is 15 m away.
With 30 m, the legs up to 45 m away are kept: if the vehicle was flying leg 1-2, 35 m away, it rejoins that leg.
With 10 m, only the legs up to 25 m away are kept, so it joins the nearest leg, 2-3.

![The vehicle projects onto four legs, 15, 35, 60 and 85 m away. With MIS_MC_SEG_DIST at 30 m the legs up to 15 + 30 = 45 m away are kept; with 10 m only the nearest leg, up to 25 m away](../../assets/mission_route_planner/mission_route_join_search_margin.svg)

These parameters also act on the rejoin:

| Parameter          | Effect on the rejoin                                                                                           |
| ------------------ | -------------------------------------------------------------------------------------------------------------- |
| [NAV_ACC_RAD]      | A vehicle closer than this to the landing it joins lands directly, without climbing back first.                |
| [NAV_MC_ALT_RAD]   | A vehicle more than this below the branch-in point climbs in place first.                                      |
| [GF_CONT_H_MARGIN] | The leg to the branch-in point keeps this distance from the geofence; see [Geofence Checks](#geofence-checks). |

[NAV_ACC_RAD]: ../advanced_config/parameter_reference.md#NAV_ACC_RAD
[NAV_MC_ALT_RAD]: ../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD
[GF_CONT_H_MARGIN]: ../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN

#### When to Keep It Off

- Camera surveys: the rest of a paused survey leg has no images; see [Camera Surveys](#camera-surveys).
- Missions where no command may be skipped: joining a later leg skips the items in between.
- Flights near obstacles: the leg to the branch-in point is only checked against the geofence.

#### Messages

- `Rejoining mission route`: the vehicle flies to the branch-in point.
- `Route rejoin unavailable`: Mission resumes as it does without smart rejoin, for example while the mission or the geofence is still loading, or when the geofence blocks the legs back to the route.

### Route-Following Return {#quick-start-return}

Route-following Return makes a multicopter return along the mission route instead of in a straight line.
The vehicle joins the route as with smart rejoin, follows it, and leaves it for a [rally point](../flying/plan_safety_points.md).
Without a usable rally point it follows the route to the mission landing, or back to the start of the route and then to [Home](#route-following-goals).

#### Enable {#return-enable}

1. Check that the firmware is built with the [mission route cache](#parameters-and-build-configuration), as for smart rejoin.
2. Set [RTL_TYPE] to `7`.
   `MIS_ROUTE_JOIN` does not need to be set.
3. Upload the mission, and the rally points Return may land at, before takeoff.
   Until Return has a [plan](#route-following-return), the preflight checks show `No mission route for Return` and deny arming in every mode.
   A plan needs a global position and Home, so arming also waits for the first position fix.
   Set [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` to only warn.

#### Tune {#return-tune}

| Parameter         | Effect on the Return                                                                                                                                            |
| ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [MIS_MC_SEG_DIST] | Which leg the vehicle joins, as for the rejoin.                                                                                                                 |
| [RTL_RP_SEG_DIST] | Which legs the vehicle can leave for a rally point: the leg nearest to the rally point, and legs at most this much farther from the rally point.                |
| [RTL_DESCEND_ALT] | When the vehicle leaves the route for a rally point, it flies at least this high above the rally point. It waits at most this high above a rally point or Home. |
| [RTL_LAND_DELAY]  | The wait above a rally point or Home before landing. A negative value holds there without landing. Not used at the mission landing.                             |

[RTL_DESCEND_ALT]: ../advanced_config/parameter_reference.md#RTL_DESCEND_ALT
[RTL_LAND_DELAY]: ../advanced_config/parameter_reference.md#RTL_LAND_DELAY

#### Keep in Mind {#return-keep-in-mind}

- The route sets the altitude: the vehicle does not climb to `RTL_RETURN_ALT`.
- The legs to and from the route are only checked against the geofence, not against obstacles.
- Without a plan, a switch to Return is denied and a failsafe that would return lands instead.
  A Return that loses its plan holds, so configure a [battery failsafe](../config/safety.md#battery-level-failsafe) that lands.

#### Messages {#return-messages}

- `No mission route for Return`: a preflight check, shown while Return is not active and has no plan.
- `Return: no mission route, holding`: Return holds, and still has no plan after two seconds.
- `Return: mission route found`: after the message above, Return has a plan again and continues.
- `RTL_TYPE 7 unavailable, using direct Return`: the vehicle is not a multicopter, or the firmware has no route cache.

### Details

The rest of this page explains each rule:

- [Smart Mission Rejoin](#smart-mission-rejoin): what the vehicle flies, where the mission continues, `DO_JUMP` loops, selections and landings.
- [Geofence Checks](#geofence-checks): which legs are checked, and how a vehicle outside the geofence gets back in.
- [Vehicle Projection](#vehicle-projection) and [Point Projection](#point-projection): how the branch-in point is chosen.
- [Route-Following Return](#route-following-return), [Safe-Point Scoring](#safe-point-scoring) and [Route-Skip Shortcuts](#route-skip-shortcuts): the Return along the mission route (`RTL_TYPE=7`).
- [Parameters and Build Configuration](#parameters-and-build-configuration): adding the route cache to a flight controller build.

## Smart Mission Rejoin {#smart-mission-rejoin}

When Mission mode resumes a mission in flight with smart rejoin enabled, the vehicle:

1. Selects the _branch-in point_: the point on the route where it joins, with its altitude.
   See [Vehicle Projection](#vehicle-projection).
2. Climbs in place to the branch-in altitude if it is more than [NAV_MC_ALT_RAD](../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD) below it.
   Without smart rejoin, Mission climbs in place the same way, to the altitude of its current mission item.
   With smart rejoin the climb ends at the branch-in altitude: if the next mission item is higher, the vehicle climbs to it along the route.
3. Flies straight to the branch-in point.
   From above, it descends on the way.
4. Continues the mission from there, as described below.

If a rejoin cannot be planned, Mission mode resumes without smart rejoin and reports a warning.
This can happen while the mission is still loading into the route cache, or while the geofence is loading.
A finished mission is not rejoined: Mission mode holds, as it does without smart rejoin.

### Where the Mission Continues

After the branch-in point:

- Mission continues with the waypoint at the end of the joined leg.
- Exception: if the current item is a command on the joined leg and the branch-in point is within [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) of the waypoint at the start of the leg, Mission continues with that waypoint, so the command runs where it was planned.
  Farther along the leg the command is skipped: the vehicle never flies back along a leg.
- Skipped items do not run, but their speed, camera and gimbal settings still apply, as on any Mission resume.
- If the joined leg is before the current item, the legs from there are flown again, with their commands.

The current item is a command only when it was selected, or when Mission paused while it ran: during a delay item, or during a gripper, winch or gimbal command while [MIS_COMMAND_TOUT](../advanced_config/parameter_reference.md#MIS_COMMAND_TOUT) is set.

Example: the mission has waypoint 6, a gripper release 7 and waypoint 8.

- Flying from waypoint 5 to 6, the vehicle is sent with a GoTo next to leg 6-8, far from leg 5-6: it continues to 8, and 6 and the release are skipped.
- Paused during the release and resumed from Hold near waypoint 6: it releases at 6, then flies to 8.
- Paused during the release, then sent 100 m along leg 6-8: it continues to 8 without the release.

### DO_JUMP Loops {#do-jump-loops}

The vehicle can branch in on the jump edge of the loop it is flying: the leg from the waypoint before the `DO_JUMP` back to the jump target.
Mission counts a repeat when it takes the jump, and the rejoin keeps that count:

- While repeats remain, the vehicle flies forward along the jump edge to the jump target, and flies the loop again.
- Once no repeats remain, it flies back along the jump edge to the waypoint before the `DO_JUMP`, and continues after the loop.
  Going forward would fly the loop once more.

![Rejoin on the jump edge of a DO_JUMP loop: with repeats left the vehicle flies forward to the jump target and flies the loop again; with no repeats left it flies back to the waypoint before the jump and continues after the loop](../../assets/mission_route_planner/mission_route_join_loop_exit.svg)

A pause on the jump edge of the last repeat therefore finds no repeats left, and the rejoin skips that last pass.
A pause while Mission runs the commands just before a `DO_JUMP` is not on the loop yet.
A rejoin on the leg that leaves the loop runs these commands and the `DO_JUMP` again only within `NAV_ACC_RAD` of the waypoint before them; farther along that leg it skips them, so the remaining loop passes are not flown.

### Starting and Uploading

With smart rejoin enabled, starting or continuing Mission while airborne attempts to join the route, including the first start after an upload or reboot and a new flight after disarming.
The join may skip earlier mission items, even on the first start.
Starting Mission on the ground follows the mission normally; a later airborne resume can use smart rejoin.

An upload while Mission is active replaces the mission using normal mission handling; it does not immediately plan a join.
Smart rejoin is tried the next time Mission starts in the air.
If the route cache has not loaded the new mission by then, Mission resumes without it and reports `Route rejoin unavailable`.

### Selecting an Item

Selecting a mission item while Mission mode is paused makes it the current item of the next resume, like any other current item.
This includes `MAV_CMD_MISSION_START` with a first item, sent while Mission mode is not active.
The rejoin then flies the leg to that item if the leg is within the search margin; otherwise it may branch in before or after the item.
Selecting another item while Mission mode is active flies to it directly, as without smart rejoin.
Resetting the jump counters while Mission mode is active also ends a join in progress: the vehicle flies to the current item.

The rejoin branches in on a leg near the vehicle, and Mission continues the mission in order from there, also when the current item is in the landing sequence (from the `DO_LAND_START` item, or the landing item if there is none).
A `MAV_CMD_DO_LAND_START` sent while Mission mode is not active can therefore fly earlier mission legs before the landing; sent while Mission mode is active, it flies to the landing directly.

### Landing {#landing}

If the rejoin would continue with a landing item, and the vehicle is horizontally within [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) of it, Mission lands directly.
This lets a paused descent continue without first climbing back to the approach altitude.
Outside that radius, for example after a GoTo during a paused descent, Mission rejoins as usual: the vehicle climbs in place back to the route altitude, then flies to the branch-in point.

### Camera Surveys {#camera-surveys}

A camera survey paused while triggering is joined too: the vehicle does not fly back to the previous survey waypoint, as it does without smart rejoin.
The camera restarts only when the vehicle reaches the joined mission item, so the rest of the paused survey leg has no images.
Keep smart rejoin off for camera surveys.

## Route-Following Return {#route-following-return}

With `RTL_TYPE=7`, Return uses the mission route as its return path: the vehicle joins the route, follows it, and leaves it for a [rally point](../flying/plan_safety_points.md).
Without a usable rally point it follows the route to the mission landing, or back to the start of the route and then to Home.

The _plan_ is what Return makes on the route from where the vehicle is: where the vehicle joins the route, which part of the route it follows, and the goal.

Like smart rejoin, it needs firmware built with the [mission route cache](#parameters-and-build-configuration) and supports multicopters only.
With `RTL_TYPE=7` other vehicles return to the closest rally point or Home, as with `RTL_TYPE=0`.
One VTOL case differs; see [Return Mode](../flight_modes/return.md#rtl_type_7).

Return makes the plan (steps 1 to 3), then flies it (steps 4 to 7):

1. It selects the _branch-in point_, where the vehicle joins the route.
   This is the same selection as for [smart mission rejoin](#smart-mission-rejoin).
2. For each rally point, it finds candidate _branch-off points_: points on the route where the vehicle could leave it to fly to that rally point.
   See [Safe-Point Scoring](#safe-point-scoring).
3. It selects the rally point and branch-off point with the shortest flight from the branch-in point: along the route to the branch-off point, then from there to the rally point.
   That rally point is the _goal_.
   Without a usable rally point, the goal is the mission landing or Home.
   See [Goals](#route-following-goals).
4. The vehicle climbs in place if it is more than [NAV_MC_ALT_RAD](../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD) below the branch-in point, then flies to the branch-in point.
5. It follows the route, forwards or backwards, to the branch-off point, or to the landing item.
6. If the goal is a rally point or Home, it flies from the branch-off point to the goal.
   See [Altitude](#route-following-altitude).
7. It lands at the goal, or holds above it.
   See [Landing](#route-following-landing).

If the vehicle is already next to the goal, or on the leg from the branch-off point to it, it can fly straight to the goal; see [Route-Skip Shortcuts](#route-skip-shortcuts).

Before Return starts, it plans every two seconds, also on the ground: the preflight checks and the [distance-aware return failsafe](../config/safety.md#distance-aware-return-failsafe) use that plan and its time estimate.
When Return starts, also after a pause, it plans again from where the vehicle is.
During Return it plans again only after an [upload or a new Home](#route-following-uploads), and every two seconds while it has [no plan](#route-following-no-route).
The time estimate during Return counts only the legs that are left.

The legs that Return adds to the route are checked against the loaded geofence, not against obstacles.
A vehicle outside the geofence gets back in by the same rules as for smart rejoin.
See [Geofence Checks](#geofence-checks).

### Goals {#route-following-goals}

A usable rally point always wins over the mission landing and Home, even when one of them is closer.
Rally points are the places set up for a Return.
For example, a mission ends with a landing on a tight spot, and a rally point nearby is the alternative if that landing does not go well.
Return then goes to the rally point, not to the tight spot.

A rally point is not used if:

- It is outside the geofence.
- The point [RTL_DESCEND_ALT](../advanced_config/parameter_reference.md#RTL_DESCEND_ALT) above it is outside the geofence, for example more than [GF_MAX_VER_DIST](../advanced_config/parameter_reference.md#GF_MAX_VER_DIST) above Home.
- [GF_MAX_HOR_DIST](../advanced_config/parameter_reference.md#GF_MAX_HOR_DIST) is set (not 0), and the rally point is farther from Home than that distance minus [GF_CONT_H_MARGIN].
- Every leg from the route to it fails the [Geofence Checks](#geofence-checks).

Without a usable rally point, the goal is the mission landing or Home, whichever is the shorter flight from the branch-in point.

The route starts at the first position item of the mission, usually the `TAKEOFF` item.
To Home, the vehicle follows the route back to that item and leaves the route there: that item is the branch-off point for Home.
This is the same path as with `RTL_TYPE=2` and `4`.
Mission climbs where the vehicle took off and then flies to the `TAKEOFF` item, so that item can be far from Home, for example over water.
The flight to Home includes the leg from the first position item to Home.

Home is not used if:

- The vehicle has no valid Home position.
- The first position item is not above Home, for example a first waypoint in a valley below Home.
- Home, or the point above Home at the altitude of the first position item, is outside the geofence.
- The leg from the first position item to Home fails the [Geofence Checks](#geofence-checks).

### Altitude {#route-following-altitude}

The route sets the altitude: Return does not climb to [RTL_RETURN_ALT](../advanced_config/parameter_reference.md#RTL_RETURN_ALT).

To a rally point:

- The vehicle leaves the route at the route altitude, or at `RTL_DESCEND_ALT` above the rally point if that is higher.
  It reaches that altitude along its last route leg.
- It flies level from the branch-off point to the rally point, and descends only above the rally point.

Example with `RTL_DESCEND_ALT` 30 m and a rally point at 20 m: on a route at 30 m the vehicle climbs to 50 m before it leaves the route; on a route at 100 m it stays at 100 m until it is above the rally point.

To Home, the vehicle flies level from the first position item to Home, at the altitude of that item, and descends only above Home.

### Landing {#route-following-landing}

At a rally point or Home:

- The vehicle waits [RTL_LAND_DELAY](../advanced_config/parameter_reference.md#RTL_LAND_DELAY) above the goal, then lands.
  It waits at most `RTL_DESCEND_ALT` above the goal.
  If it arrives higher, it first descends to that height.
- A negative delay holds above the goal without landing.
- After a pause during the wait, the vehicle waits the whole delay again when Return continues.
- The landing uses [RTL_PLD_MD](../advanced_config/parameter_reference.md#RTL_PLD_MD) for precision landing.

If the goal is the mission landing, Return flies the landing item as Mission mode does.
It uses the precision landing setting of that item and does not wait `RTL_LAND_DELAY`.

### Along the Route

- Waypoint hold times and loiter times are skipped; a `LOITER_TO_ALT` item still changes altitude.
- Return ignores `DO_JUMP` items: after the last item of a loop it flies on to the item after the jump, and the repeat counts do not change.
- Speed changes, camera and gimbal commands of the mission are not applied again: Return flies at the default cruise speed, [MPC_XY_CRUISE](../advanced_config/parameter_reference.md#MPC_XY_CRUISE), which its time estimate also assumes.
- The current mission item moves along with the route, so a later Mission resume continues from the last route item of the Return.
  Return reports reached items for positions it flies on the route and for touchdown at the uploaded mission landing.
  Touchdown completes Return even when the landing item has auto-continue disabled.
- Selecting a mission item while Return is active does not change the plan.
  The next route item Return reaches replaces the selection.

### Without a Plan {#route-following-no-route}

Return has no plan when:

- The vehicle has no global position or no Home position yet: Mission checks the mission only once it has both.
- No mission is uploaded, or Mission has not checked it against the current geofence yet, or rejected it.
- The mission or the rally points are still loading into the route cache, or the mission does not fit in the cache.
- The geofence is loading or unavailable.
- No goal can be reached through the route, for example because every leg to the route crosses the geofence.
- No rally point is usable, the mission has no landing, and Home is not used; see [Goals](#route-following-goals).
- Next to the landing, the straight leg to it crosses the geofence.

Without a plan:

- Before Return starts, the preflight checks show `No mission route for Return`.
  A switch to Return is denied, and a failsafe that would return lands instead.
  Arming is denied too, in every mode; set [COM_ARM_RTL_REQ](../advanced_config/parameter_reference.md#COM_ARM_RTL_REQ) to `0` to only warn.
- A Return that is already flying brakes and holds where the vehicle stops, at its altitude.
  The mission is not marked finished.
  It does not land there on its own, so configure a [battery failsafe](../config/safety.md#battery-level-failsafe) that lands.
- While airborne, Return plans again every two seconds, and as soon as an upload is loaded and checked.
  It continues once it has a plan.
  A failed attempt keeps the hold point.
- A hold that ends within two seconds has no message.
  If Return still has no plan after two seconds, it reports `Return: no mission route, holding`, and `Return: mission route found` once it has a plan again.
- After touchdown Return no longer plans.
- A Return started on the ground stays there, with or without a plan, and reports itself complete, as the other return types do.
  It stays there also if the land detector then reports a takeoff, for example when the vehicle is lifted by hand.

### Uploads During Return {#route-following-uploads}

An upload of a mission, rally points or a geofence makes the plan outdated.
Return drops the plan at once, also when the vehicle is already above the goal: the vehicle brakes and holds as [without a plan](#route-following-no-route).
Return plans again from where the vehicle is as soon as the upload is loaded and checked.
A short mission or a few rally points usually load in well under a second, so the vehicle only slows down.
An upload in parts, for example a mission, then a geofence, then rally points, can brake the vehicle once for each part.
An upload during the landing itself does not replan: the vehicle keeps landing.
An upload during the descent to the wait height still replans.
A new Home position, for example from `MAV_CMD_DO_SET_HOME`, makes the plan outdated in the same way.
There is nothing to load, so Return plans again at once.
A change of the Home altitude alone does not, for example when PX4 corrects it after takeoff.

With the new plan the vehicle can fly to another goal, or wait above the same goal again from the start.
After a mission clear it has no plan and keeps holding.
If loading takes longer than two seconds, for example for a geofence with many vertices, Return reports the hold.

## Geofence Checks {#geofence-checks}

Before selecting a branch-in point, the planner checks the leg from the vehicle to that point against the polygons and circles of the loaded geofence.
For Return it also checks the segment from each branch-off point to its rally point, the segment from the first position item to Home, and the direct segment of a [route-skip shortcut](#route-skip-shortcuts).
A leg that touches or crosses a fence boundary is rejected.
With a [contingency geofence](../config/safety.md#contingency-geofence), the leg must also stay [GF_CONT_H_MARGIN](../advanced_config/parameter_reference.md#GF_CONT_H_MARGIN) away from these boundaries, like a mission leg.
Mission legs passed the altitude and distance-from-home limits in the mission check, so points on them are not checked against those limits again.
Rally points and Home are checked against every limit.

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

If the fence is unavailable or still loading, smart rejoin is skipped with a warning and is not retried during that activation, and Return has [no plan](#route-following-no-route) until the fence is ready.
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

- Priority 1: a candidate is selected immediately if it lies on the segment the vehicle is currently expected to be flying (the last targeted waypoint index, or the last flown `DO_JUMP` segment when known).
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
- Special case (landing): when the first item to fly is `LAND` and the vehicle is already inside its horizontal acceptance radius, the join keeps the vehicle's current altitude.
  `LAND` sits at ground level, and without this rule a vehicle already descending onto it would first be sent back up to the approach altitude.
  Outside the acceptance radius the rules above apply as usual.
- Special case (`TAKEOFF` flown backwards): when Return flies the route backwards and the first item to fly is `TAKEOFF`, the same rule keeps the vehicle's current altitude.
  Example: a Return during the climb above `TAKEOFF` does not first climb to the next stacked waypoint.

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
The mission landing and Home are goals only without a usable rally point; see [Goals](#route-following-goals).

A rally point projected onto a `DO_JUMP` loop edge is only usable when the vehicle joins the route on that same loop edge.
This keeps a Return from entering a loop just to reach a branch-off point.

## Route-Skip Shortcuts {#route-skip-shortcuts}

Following the route can take the vehicle away from a goal that it has almost reached, and then back.
A shortcut avoids that: the vehicle flies straight to the goal from where it is, at its current altitude.
A shortcut only changes how the vehicle gets to the goal, not which goal Return selects.

When Return plans, it first selects the goal.
Then it takes a shortcut in three cases:

- **Next to a rally point or Home**: the goal is a rally point or Home, and the vehicle is within [NAV_ACC_RAD](../advanced_config/parameter_reference.md#NAV_ACC_RAD) of it, at any altitude.
  Example with Home as the goal: a Return during the takeoff climb above Home lands at Home, without first flying to the altitude of the `TAKEOFF` item.
- **On the leg to a rally point or Home**: the goal is a rally point or Home, the vehicle is within `NAV_ACC_RAD` of the leg from the branch-off point to the goal, and within [NAV_MC_ALT_RAD](../advanced_config/parameter_reference.md#NAV_MC_ALT_RAD) of the altitude of that leg.
  Example with Home as the goal: a Return on the way from Home to a distant `TAKEOFF` item turns back to Home, without flying to the item first.
- **Next to the mission landing**: the goal is the mission landing, Return would continue with the landing item, and the vehicle is within `NAV_ACC_RAD` of it, at any altitude.
  Example with the mission landing as the goal: a Return during the descent onto the landing item continues the descent, without climbing back to the approach altitude.

Return looks for a shortcut only when it plans, not while it flies the plan.
Example with Home as the goal: the vehicle does not stop where the route back to the `TAKEOFF` item passes over Home.

Only the leg shortcut checks the altitude:

- Next to the goal, the vehicle does not climb back to the route: it descends, or waits at its altitude; see [Landing](#route-following-landing).
  Example: after landing at a rally point, the vehicle takes off again and climbs above it.
  A Return that selects that rally point again lands there without first climbing back to the route.
- On the leg, the shortcut flies level at the vehicle's altitude.
  That altitude must already be the one planned for the leg; see [Altitude](#route-following-altitude).
  Otherwise the vehicle follows the route.
  Example: the leg to a rally point on a hill is flown `RTL_DESCEND_ALT` above the rally point, and a vehicle lower on that leg could hit the hill.

The direct flight must pass the [Geofence Checks](#geofence-checks).
If it fails next to a rally point or Home, or on the leg, the vehicle follows the route instead.
Next to the mission landing the direct flight is the only way to it, so Return then has no plan.

## Point Projection

This is the projection step of the [Vehicle Projection](#vehicle-projection) and the [Safe-Point Scoring](#safe-point-scoring) above.

The planner draws a perpendicular projection from the point onto every route segment and keeps the four closest as candidates.
After the [Geofence Checks](#geofence-checks), a candidate is kept only if its cross-track distance is within a search margin of the closest candidate left.
The search margin is [MIS_MC_SEG_DIST](../advanced_config/parameter_reference.md#MIS_MC_SEG_DIST) for the vehicle and [RTL_RP_SEG_DIST](../advanced_config/parameter_reference.md#RTL_RP_SEG_DIST) for rally points.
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

| Setting           | Purpose                                                       | Default |
| ----------------- | ------------------------------------------------------------- | ------- |
| [MIS_ROUTE_JOIN]  | Enable smart rejoin when Mission resumes a mission in flight. | `0`     |
| [MIS_MC_SEG_DIST] | Search margin for the leg to rejoin, also for Return.         | 30 m    |
| [RTL_TYPE]        | `7` selects route-following Return.                           | `0`     |
| [RTL_RP_SEG_DIST] | Search margin for the leg next to each rally point.           | 30 m    |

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

An oversized mission can still be flown in Mission mode, but smart rejoin and route-following Return cannot use it.
