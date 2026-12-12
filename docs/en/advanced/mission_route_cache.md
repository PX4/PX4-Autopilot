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

Boards with the full mission cache can set `CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE=y` to reuse rally point projections between [route-following Return](../concept/mission_route_planning.md#route-following-return) evaluations.
This option is off by default.
It reserves about 8.3 KiB of additional static RAM for the four closest projections per uploaded record, up to 32 records.
It leaves the configured batch size unchanged.

The first evaluation projects the rally points onto the route.
Later evaluations reuse those projections while the loaded mission, rally points and Home altitude stay the same.
Changing either Dataman bank also invalidates the projections.
Each evaluation still projects the vehicle, reads the current jump counters, checks the fence, applies the search margin and compares the available paths.
Fence checks operate on a copy, so a candidate removed by one fence can become available again when the fence changes.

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
