# Simulate Failsafes

[Failsafes](../config/safety.md) define the safe limits/conditions under which you can safely use PX4, and the action that will be performed if a failsafe is triggered (for example, landing, holding position, or returning to a specified point).

In SITL some failsafes are disabled by default to enable easier simulation usage.
This topic explains how you can test safety-critical behavior in SITL simulation before attempting it in the real world.

::: info
You can also test failsafes using [HITL simulation](../simulation/hitl.md).
HITL uses the normal configuration parameters of your flight controller.
:::

## Data Link Loss

The _Data Link Loss_ failsafe (unavailability of external data via MAVLink) is enabled by default.
This makes the simulation only usable with a connected GCS, SDK, or other MAVLink application.

Set the parameter [NAV_DLL_ACT](../advanced_config/parameter_reference.md#NAV_DLL_ACT) to the desired failsafe action to change the behavior.
For example, set to `0` to disable it.

::: info
All parameters in SITL including this one get reset when you do `make clean`.
:::

## RC Link Loss

The _RC Link Loss_ failsafe (unavailability of data from a remote control) is enabled by default.
This makes the simulation only usable with either an active MAVLink or remote control connection.

Set the parameter [NAV_RCL_ACT](../advanced_config/parameter_reference.md#NAV_RCL_ACT) to the desired failsafe action to change the behavior.
For example, set to `0` to disable it.

::: info
All parameters in SITL including this one get reset when you do `make clean`.
:::

## Low Battery

The simulated battery is implemented to never run out of energy: when draining is enabled (see below), it by default only depletes to 50% of its capacity and hence reported voltage.
This enables testing of battery indication in GCS UIs without triggering low battery reactions that might interrupt other testing.

To change this minimal battery percentage value use the parameter [SIM_BAT_MIN_PCT](../advanced_config/parameter_reference.md#SIM_BAT_MIN_PCT).

By default the simulated battery reports no current and does not drain, since not all simulators report the ESC currents.
Set [SIM_BAT_I_MOT](../advanced_config/parameter_reference.md#SIM_BAT_I_MOT) to the current of a motor at full output and [BAT1_CAPACITY](../advanced_config/parameter_reference.md#BAT1_CAPACITY) to the battery capacity for it to drain.
The current drawn from the battery is then the sum of the motor ESC currents reported by the simulator plus an idle current:

$$I = I_{idle} + \sum_i I_{esc,i}$$

where $I_{idle}$ is [SIM_BAT_I_IDLE](../advanced_config/parameter_reference.md#SIM_BAT_I_IDLE), the current of everything other than the motors, such as avionics, servos and payload.
Gazebo Classic reports its own ESC currents and does not use the value of `SIM_BAT_I_MOT`, it only needs to be above 0.
Since the current comes from the ESC status, an injected motor failure (`failure motor off`) stops the motor and removes its current.
An injected ESC failure (`failure esc off` or `failure esc wrong`) only corrupts the ESC telemetry while the motor keeps running, so the battery then under-counts that motor's current: none with `off`, 10% of it with `wrong`.

Simulators without an ESC current model report no ESC current, and only the idle current is drawn, as it is until the simulator reports an ESC status.

:::note
No current is drawn while disarmed, unless [BAT1_I_OVERWRITE](../advanced_config/parameter_reference.md#BAT1_I_OVERWRITE) (or `BATx_I_OVERWRITE` for other batteries) is greater than 0.
In that case the battery drains at this idle current while the vehicle is disarmed, as a real vehicle would, so the next flight may start below full charge.
:::

:::tip
By changing [SIM_BAT_MIN_PCT](../advanced_config/parameter_reference.md#SIM_BAT_MIN_PCT) in flight, you can also test regaining capacity to simulate inaccurate battery state estimation or in-air charging technology.
:::

A simulated battery only publishes if its source is `Power Module / Analog`, e.g. [BAT1_SOURCE](../advanced_config/parameter_reference.md#BAT1_SOURCE).
If you provide an external battery simulation, for example via MAVLink, set `BAT1_SOURCE` to `External`.

:::warning
`SIM_BAT_DRAIN` has been replaced by `SIM_BAT_I_IDLE` and `SIM_BAT_I_MOT`, and by default the simulated battery no longer drains.
Set `SIM_BAT_I_MOT` and `BAT1_CAPACITY` for it to drain.
Setups that disabled the simulated battery with `SIM_BAT_DRAIN` set to 0 must now set `BAT1_SOURCE` to `External` instead.
:::

### Multiple Batteries

By default only one battery is simulated.
Additional batteries are simulated by enabling them like on a real vehicle: set the source of the battery to `Power Module` and configure it, e.g. [BAT2_SOURCE](../advanced_config/parameter_reference.md#BAT2_SOURCE) and [BAT2_N_CELLS](../advanced_config/parameter_reference.md#BAT2_N_CELLS) for a second battery.
Each simulated battery is published as its own `battery_status` instance.
Each battery drains according to its own capacity, e.g. [BAT2_CAPACITY](../advanced_config/parameter_reference.md#BAT2_CAPACITY).
A battery whose capacity is not set (`-1`) does not drain: it stays at 100%, and a warning is printed if `SIM_BAT_I_MOT` is set.

The enabled batteries share the current evenly.
All batteries deplete down to [SIM_BAT_MIN_PCT](../advanced_config/parameter_reference.md#SIM_BAT_MIN_PCT) unless overridden for an individual battery with [SIM_BATx_MIN_PCT](../advanced_config/parameter_reference.md#SIM_BAT1_MIN_PCT).
Setting `SIM_BATx_MIN_PCT` to a negative value uses the shared minimum charge.
Different capacities or minimum charges can be used to test multi-battery behaviour, for example one battery depleting faster than the others.

## Sensor/System Failure

[Failure injection](../debug/failure_injection.md) can be used to simulate different types of failures in many sensors and systems.
For example, this can be used to simulate absent or intermittent GPS, RC signal that has stopped or got stuck on a particular value, failure of the avoidance system, and much more.

Failure injection is gated by the [SYS_FAILURE_EN](../advanced_config/parameter_reference.md#SYS_FAILURE_EN) parameter.

For example, to simulate GPS failure, enter the following commands on the SITL instance _pxh shell_:

```sh
# Turn (all) GPS off (no position reported, as for a dead receiver)
failure gps off

# Freeze (all) GPS on the last reported position (a "stuck" fix)
failure gps stuck

# Report a diverging position (offset by ~111 km, trips the GNSS redundancy checks)
failure gps wrong

# Restore normal GPS output
failure gps ok
```

:::tip
To test the [GNSS redundancy failsafe](../advanced_config/parameter_reference.md#COM_GNSSLOSS_ACT) you can simulate a second GPS receiver: set the antenna-offset parameter [SENS_GNSS1_OFFX](../advanced_config/parameter_reference.md#SENS_GNSS1_OFFX) or [SENS_GNSS1_OFFY](../advanced_config/parameter_reference.md#SENS_GNSS1_OFFY) to a non-zero value, and the simulator publishes a second `sensor_gnss` instance offset by that distance (in metres).
You can then fail an individual receiver with the `-i` flag (`-i 0` = all instances, `-i 1` = first GPS, `-i 2` = second), for example `failure gps wrong -i 2`.
:::
