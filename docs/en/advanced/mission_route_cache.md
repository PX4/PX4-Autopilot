# Mission Route Cache

Normal mission execution keeps a small sliding window of mission items in RAM.
Route-aware features may instead need random, non-blocking access to the complete route.

The mission route cache provides this data without reading Dataman or the SD card during planning:

```text
MissionRouteCache
|-- full mission route (optional) [0, ..., CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE - 1]
|-- safe points                  [all uploaded safe points]
`-- published mission-land item  [one item]
```

The cache is infrastructure for Navigator features.
It does not change normal mission execution by itself.
[Smart mission rejoin](../concept/mission_route_planning.md#smart-mission-rejoin) is the first feature that uses it.

## Availability

The full route is loaded into RAM asynchronously.
It becomes available only after every mission item has loaded successfully. A partial route is never exposed.

When the cached mission identity changes, the old route becomes unavailable immediately and the replacement is loaded as a new generation.
Failed reads keep the successfully loaded prefix and retry with a capped backoff.

::: info
If the full cache is disabled, Smart Mission Rejoin is unavailable and Return type 7 uses the [type 0 destination rules](../flight_modes/return.md#rtl_type_0).
If the cache is enabled but the mission exceeds its capacity, an airborne multicopter attempting a [Smart Mission Rejoin](../concept/mission_route_planning.md#smart-mission-rejoin) or [route-following Return](../concept/mission_route_planning.md#route-following-no-route) holds until it can plan a route.
The independent safe-point and mission-land caches remain available.
:::

## Configuration

`CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE` sets the maximum number of items in the full route cache.
It defaults to `500` on POSIX platforms such as SITL, and `0` on embedded targets unless a board overrides it.

A value of `0` removes the full-mission buffer and its Dataman client from the build.
Boards that enable full-route planning must choose a capacity that fits their RAM budget.

The buffer is allocated once when Navigator starts and uses one `mission_item_s` entry per configured item.
An entry is currently 56 bytes, so 500 items use 28 kB.

### Optional Rally Point Projections

[Route-following Return](../concept/mission_route_planning.md#route-following-return) (`RTL_TYPE=7`) regularly checks which rally point offers the shortest flight along the mission route.
For each rally point, the planner searches the route for places where the vehicle could branch off towards it.
Caching these positions reduces the CPU time needed for repeated checks, especially on long missions with many rally points.

If these checks take too long on your flight controller, enable `CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE=y` in the board configuration and check that the firmware fits in flash and RAM.
This option requires the full mission cache and is off by default; `px4_fmu-v6c_visionTargetEstStatic` enables it.
It reserves about 8.3 KiB of extra static RAM even when no rally points are loaded.
Leave it off if you do not use route-following Return with rally points.

The planner searches for these branch-off positions only on the first check and after changes to the mission, rally points, Dataman bank or Home altitude.
Any in-place mission write, including a `DO_JUMP` counter increment or reset, also invalidates the cached projections.
Later checks reuse up to four candidate positions per rally point, with space for 32 records regardless of the configured batch size.
Each check still uses the current vehicle position, geofence and search margin to choose the route.
A position rejected by the current fence can become available again if the fence changes.

::: details Developer details: Loading workflow

The full mission is exposed as one complete generation:

```text
New mission accepted
        ↓
Read one item asynchronously
        ↓
Dataman response wakes Navigator
        ↓
Validate the response and queue the next item
        ↓
Repeat until every item is loaded
        ↓
Mark the complete generation ready
```

Only one full-mission read is outstanding at a time.
While it is pending, Navigator polls that client's response subscription, so each completion can queue the next read immediately.
There is no separate cache thread.

The response topic is shared by all Dataman clients, so poll readiness alone does not mean this request completed.
The response is still copied and matched to the request, and the subscription is polled only while this cache has a pending read.

Cache-only wakeups advance the load without running all Navigator state machines at the Dataman response rate.
During a burst of Dataman-only wakeups, normal Navigator work stays on its existing cadence; a cache wake also runs it once the update period is due.

The cache identifies a mission source by its mission ID, item count, and Dataman bank.
If the source changes while a read is in flight, that response is consumed but not accepted into the new generation.

:::

::: details Developer details: Keeping mission writes coherent

Already-loaded mission items are not automatically read from storage again.
After a successful active-mission Dataman write, the writer must call `syncMissionItem()` from Navigator's task.
This call synchronizes the full cache; it does not perform the Dataman write.

For a ready full cache, synchronization patches that item in the array.
The complete route stays ready.
Reloading the whole mission for a one-item change would make it unavailable and add one read per mission item without improving consistency.

Writes during loading depend on how far the load has progressed:

- An item in the loaded prefix is patched in place.
- A response for the item already being read is ignored, and that item is then read again.
- An unread item is picked up later by the normal load.

Mission execution follows this process after successful `DO_JUMP` counter increments and resets.
The next route computation therefore sees the current number of remaining loops.

The mission-land item is not synchronized: in-place writes only change `DO_JUMP` counters, never a landing item.

A mission upload or replacement is different from an in-place runtime write.
Its new mission identity causes a complete generation to load.

:::

::: details Developer details: Measuring load time

Successful, non-empty loads are reported by the `navigator: full mission cache load` performance counter.
It measures wall time until the complete route is ready, including retry delays.

To measure it on hardware:

```sh
perf reset
# Upload or change the mission.
perf
```

Replaced, empty, or incomplete loads do not add a sample.

:::
