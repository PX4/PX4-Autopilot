# PX4 in Your Own Simulator

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

If you have a simulator, a game or a training system of your own, PX4 can fly the vehicles in it.
In each simulation step your program gives PX4 the values of the sensors and the new time, and PX4 answers with the motor outputs.

You compile a few C++17 source files into your program, and the normal PX4 program runs next to it.
This works in the same way on Linux, macOS and Windows, and your program can be closed source and use another compiler than PX4.
If it is a product, see also [Shipping PX4 with Your Simulator](custom_simulator_shipping.md).
On iOS and Android, see [PX4 Inside of Your Program](custom_simulator_inside.md).

::: info
Use the [Simulator MAVLink API](index.md#custom_simulator) instead if your simulator runs on another computer, or if it also has to work with a real flight controller ([HITL](hitl.md)).
:::

## How It Works

![Your program owns PX4, and a ground control station connects to PX4](../../assets/simulation/custom_simulator/overview.svg)

Your program has one object of the class `px4_sitl::Vehicle` for each vehicle:

- `start()` starts a `px4` process, and returns when it has booted.
- `step()` hands over the sensor samples and the new simulated time, and returns when PX4 has calculated the motor outputs for this time.
- `stop()` ends PX4.
  PX4 also ends when your program does, even if it crashes, unless a copy of your program from `fork()` still runs.

Your program and PX4 exchange [uORB topics](../middleware/uorb.md), which are the messages that the parts of PX4 use among themselves.
So your program can also read what PX4 knows and does, such as the estimated position or the flight mode.

Your simulator does not replace the ground control station.
[_QGroundControl_](https://qgroundcontrol.com), [MAVSDK](https://mavsdk.mavlink.io) and [ROS 2](../ros2/user_guide.md) connect to PX4 itself, on the [same ports](index.md#default-px4-mavlink-udp-ports) as in every simulation.
Missions, flight modes and parameters go that way.
By default only programs on the same computer can connect, see [Who Can Connect](#ports).

## First Flight

You need a [PX4 development environment](../dev_setup/dev_env.md), even if you do not change PX4.
On Ubuntu, `Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools` installs enough for this page.
On Windows, use the [native one](../dev_setup/dev_env_windows_native.md): WSL builds a `px4` for Linux, which a Windows program cannot start.
Run these commands in the PX4 directory, in `cmd` with `\` in the paths:

1. Build PX4:

   ```sh
   make px4_sitl_sih
   ```

   Despite its name, this is the right build for your own simulator too: it is the one that does not need Gazebo.

2. Build the examples:

   ```sh
   cmake -G Ninja -S Tools/simulation/px4_sitl -B build/px4_sitl_examples
   cmake --build build/px4_sitl_examples
   ```

3. Fly:

   ```sh
   build/px4_sitl_examples/one_vehicle build/px4_sitl_sih/bin/px4 flight
   ```

This is a simulator with a small model of a quadcopter, which takes off, hovers for 10 seconds and lands.
It runs as fast as your computer can, and ends with a line such as:

```txt
landed, 2.4 m high, after 26.7 s
```

Parameters and logs of the vehicle are in the new directory `flight`.

### The Smallest Simulator

This program is a complete simulator, for a vehicle that only goes up and down:

```cpp
#include <px4_sitl/messages.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace px4_sitl;

float noise(float size)
{
    return size * (float(std::rand()) / float(RAND_MAX) - .5f);
}

int main()
{
    Vehicle vehicle;
    auto accel = vehicle.writer<SensorAccel>();
    auto gyro = vehicle.writer<SensorGyro>();
    auto mag = vehicle.writer<SensorMag>();
    auto baro = vehicle.writer<SensorBaro>();
    auto gnss = vehicle.writer<SensorGnss>();
    auto outputs = vehicle.reader<ActuatorOutputs>();

    Options options;
    options.px4 = "build/px4_sitl_sih/bin/px4";
    options.folder = "flight"; // parameters and logs of this vehicle
    Result result = vehicle.start(options);

    const auto begin = std::chrono::steady_clock::now();
    float height = 0.f; // [m]
    float speed = 0.f;  // [m/s]

    for (uint64_t time = 4000; result == Result::Ok; time += 4000) {
        // The vehicle: four motors at half throttle carry it
        float lift = 0.f; // [m/s^2]

        for (int i = 0; i < 4; i++) {
            lift += 4.9f * outputs.latest().output[i];
        }

        const bool on_ground = height <= 0.f && lift < 9.8f;
        speed = on_ground ? 0.f : speed + (lift - 9.8f) * .004f;
        height = std::max(height + speed * .004f, 0.f);

        // The sensors. An accelerometer measures what holds the
        // vehicle up, and z points down, so z is -9.8 on the ground
        const float force = on_ground ? 9.8f : lift;
        accel.write({0, noise(.1f), noise(.1f), noise(.1f) - force});
        gyro.write({0, noise(.01f), noise(.01f), noise(.01f)});

        if (time % 20000 == 0) { // 50 times a second
            mag.write({0, .215f + noise(.002f), .008f + noise(.002f),
                       .427f + noise(.002f)});
            baro.write({0, 95600.f - 11.4f * height + noise(2.f)});
        }

        if (time % 100000 == 0) { // 10 times a second
            const double altitude = 488. + double(height);
            gnss.write({0, 47.397742, 8.545594, altitude, altitude,
                        0.f, 0.f, 0.f, -speed});
        }

        // PX4 calculates the motor outputs for this time
        result = vehicle.step(time);

        // Real time is only for the ground control station
        std::this_thread::sleep_until(begin + std::chrono::microseconds{time});
    }

    std::printf("%s\n", vehicle.problem());
}
```

It is one of the examples that you have built.
It prints nothing, and runs until you press **Ctrl+C**:

```sh
build/px4_sitl_examples/header_example
```

Open _QGroundControl_ on the same computer, which connects to PX4 on its own.
If it runs on Windows and PX4 in WSL, first add `options.ports = Ports::Network;` to the program, see [Who Can Connect](#ports).
When it shows **Ready**, press **Takeoff**.

The example [real_time.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/examples/real_time.cpp) is the same for a quadcopter that turns and moves in all directions.
Its vehicle model in [quadrotor.hpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/examples/quadrotor.hpp) shows what you replace by your own.

```sh
build/px4_sitl_examples/real_time build/px4_sitl_sih/bin/px4 flight
```

To add the source files to a program that is built with CMake:

```cmake
add_subdirectory(/path/to/PX4-Autopilot/Tools/simulation/px4_sitl px4_sitl)
target_link_libraries(my_simulator PRIVATE px4_sitl::px4_sitl)
```

In another build system, compile the files in its `src`, on Windows without `process_posix.cpp`, elsewhere without `process_windows.cpp`.
The include directories are its `include` and `src`, and `src/modules/simulation/simulator_link` of PX4, and Windows needs the library `ws2_32.lib`.

## Motors and Servos

`ActuatorOutputs` has the outputs of PX4, in the order that the [airframe](#airframes) gives them.
These are the rotors of the default airframe `none_iris`:

![Rotors of none_iris from above: output 0 is front right, 1 rear left, 2 front left, 3 rear right](../../assets/simulation/custom_simulator/rotors.svg)

| Output      | Rotor       | Forward [m] | Right [m] | Turns (seen from above) |
| ----------- | ----------- | ----------- | --------- | ----------------------- |
| `output[0]` | Front right | 0.1515      | 0.245     | Counterclockwise        |
| `output[1]` | Rear left   | -0.1515     | -0.1875   | Counterclockwise        |
| `output[2]` | Front left  | 0.1515      | -0.245    | Clockwise               |
| `output[3]` | Rear right  | -0.1515     | 0.1875    | Clockwise               |

If your model has them in another order, or a sign of the gyroscope is wrong, the vehicle flips over at takeoff.
Each rotor turns the body the other way, in the example with 0.05 N m for each N of thrust: with the wrong sign, the vehicle spins faster and faster.

- A motor gets 0 to 1 of its full thrust, or -1 to 1 if it can turn backwards.
  The thrust is proportional to the value.
- A control surface gets -1 to 1 of its deflection.
  See [Control Surface Deflection Convention](../config/actuators.md#control-surface-deflection-convention) for the direction.
- All outputs are 0 while the vehicle is [disarmed](../advanced_config/prearm_arm_disarm.md).

## Sensors

PX4 needs the first five sensors of this table before it can take off, but it can make the magnetometer, the barometer and the GNSS receiver [itself](#sensors-from-the-ground-truth):

| Sensor        | Struct                 | Samples per second | Values                                                                                  |
| ------------- | ---------------------- | ------------------ | --------------------------------------------------------------------------------------- |
| Accelerometer | `SensorAccel`          | 250                | Acceleration minus gravity in m/s², body frame: (0, 0, -9.81) on level ground           |
| Gyroscope     | `SensorGyro`           | 250                | rad/s, body frame: positive if the right side goes down, the nose up, the nose right    |
| Magnetometer  | `SensorMag`            | 50                 | Gauss, body frame: the field at the position that the GNSS receiver gives               |
| Barometer     | `SensorBaro`           | 50                 | Static pressure in Pa                                                                   |
| GNSS          | `SensorGnss`           | 10                 | Position in degrees, altitude in m, velocity in m/s to the north, to the east, and down |
| Airspeed      | `DifferentialPressure` | 10                 | Pa, for planes and VTOLs                                                                |
| Distance      | `DistanceSensor`       | 10 or more         | m along the axis of the sensor                                                          |
| Odometry      | `VehicleOdometry`      | 30 to 50           | Position and attitude from cameras or motion capture, in m and as a quaternion          |

The body frame is FRD (forward, right, down) and the world frame is NED (north, east, down), see [Terminology](../contribute/notation.md).
If your engine has left-handed axes, as Unity and Unreal do, map its angular velocity like a velocity, and then change all three signs, because it counts rotations the other way round.
Check your world too: for somebody who looks north, east is on the right.

- Add noise to every sensor, because PX4 takes one that never changes for broken.
- Get the magnetic field of your place from a [calculator](https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml).
  With the numbers of the example, which are for Zurich, PX4 does not arm in Sydney.
- Write what is new, and call `step()`.
  PX4 gives the samples the time of the step, unless you set `timestamp_sample`.
- The accelerometer saturates at 16 g and the gyroscope at 2000 deg/s for each axis, as real ones do.
  A value that is not a number is refused.
- Write one sample of the gyroscope in each step.
  If your IMU is faster than your steps, use `SensorAccelFifo` and `SensorGyroFifo`, which take up to 32 samples for each step.
- For a second sensor of a kind, name the topic again with the next number, `vehicle.writer<px4_sitl::SensorBaro>("sensor_baro", 1)`, and give it a `device_id` of its own.

The structs are in [messages.hpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/include/px4_sitl/messages.hpp), with the unit of every field.
[Failure injection](../debug/failure_injection.md) works for all of these sensors.

### Sensors from the Ground Truth

If you do not want to model a magnetometer, a barometer and a GNSS receiver, PX4 can make them.
Set `Options::sensors_from_ground_truth`, and write the true state of the vehicle in each step, with the same structs that PX4 uses for its estimates:

- `writer<px4_sitl::VehicleAttitude>("vehicle_attitude_groundtruth")`
- `writer<px4_sitl::VehicleLocalPosition>("vehicle_local_position_groundtruth")`
- `writer<px4_sitl::VehicleGlobalPosition>("vehicle_global_position_groundtruth")`

PX4 only makes the sensors for which your program has no `writer()`.
For planes it also makes the airspeed, if you put `PX4_PARAM_SENS_EN_ARSPDSIM=1` into `Options::environment`.

Even without this option it is worth writing the true state, because PX4 puts it into the flight log next to its estimates.

## Time and Steps

The simulated time counts in microseconds from the start of PX4, and only `step()` moves it, by at most one second.
Use steps of 4000 µs, for which the settings of PX4's simulations are made.

In a program with frames, run as many steps in each frame as fit into it:

![Frames of a program, steps of PX4, and the simulated time, with a pause](../../assets/simulation/custom_simulator/time.svg)

Do not make a step as long as a frame, because PX4's estimators and controllers run once for each step.
Your physics can run once per frame, unless the vehicle is small and strong: write its last values in each step, with new noise.

- Slower than real time: there is nothing to do, PX4 waits for the next step.
- Faster than real time: set `Options::speed_factor` to the highest speed that you want to reach, or PX4 may take the ground control station for lost.
- Pause: do not call `step()`.
  After about 5 seconds _QGroundControl_ shows **Comms Lost**, and it is back by itself when you go on.

A step takes 0.1 to 0.2 ms for one vehicle on a cloud computer with four processors.
`start()` takes up to a few tenths of a second, and some seconds on a busy computer, so call it while your program is loading.

Use a `Vehicle` from one thread at a time, and from any thread that you like.
It never calls your program back.

## What a Finished Step Means {#finished_step}

When `step()` returns, PX4's work queues and the logger have finished their work for this time.
These are the estimators, the controllers and the outputs, so the motor outputs that you read belong to this step.

The commander (arming and flight modes), the navigator (missions), MAVLink and timers run in threads of their own, and on a busy computer they can come some steps later.
So do not expect a new flight mode or an answer to a command in a certain step.
Wait for it, and look at its `timestamp` if you have to know when it was sent.
With `Options::repeatable` they have finished as well, see [Repeat a Flight](#repeat).

## Errors and Logs

`start()` and `step()` return a `Result`:

| Result    | Meaning                                                                                                                                           |
| --------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Ok`      | The call has done its work.                                                                                                                       |
| `Refused` | There is a mistake in the call or in a sample, for example a time that goes backwards. PX4 has not changed, and the samples of the step are lost. |
| `Late`    | The step has not finished within `Options::step_timeout_ms`. Go on waiting with `finish_step()`, or call `stop()`.                                |
| `Ended`   | PX4 has not started, has ended, or has crashed. You can call `start()` again.                                                                     |
| `InUse`   | Another PX4 already has this `Options::folder` or the ports of this `Options::instance`, see [Several Vehicles](#several-vehicles).               |

If the result is not `Ok`, `problem()` says why, for example:

```txt
there is no bin/px4 (Options::px4): No such file or directory
```

The directory in `Options::folder` has the rest:

- `px4.log` is the output of PX4 since the last `start()`.
- `fs/log` has the [flight logs](../dev_log/logging.md).

If the vehicle does not arm, connect _QGroundControl_, which shows the reason.
`px4.log` does not always have it.
Your program can read the topic `health_report`, as the example [pilot.hpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/examples/pilot.hpp) does, which prints for example `PX4 lacks: barometer`.
The most common reasons are a missing sensor, a sensor without noise, an accelerometer with the wrong unit or sign, and an IMU with less than 50 samples a second.
If PX4 gives no reason at all, check that your time is in microseconds.

If the vehicle arms, and then flips, spins or flies away, print your position and attitude next to `VehicleLocalPosition` and `VehicleAttitude`.
If PX4 believes that the vehicle tilts to the other side, a sign of the gyroscope is wrong, and if both tilt to the same side, look at the motors.
A constant factor between the positions is a wrong unit, and swapped numbers are swapped axes.
If both agree, look at the velocity of the GNSS receiver.

::: details What each call does before, during and after a flight

| Call                     | PX4 is not running                                      | PX4 is running                          | A step has begun or is late               |
| ------------------------ | ------------------------------------------------------- | --------------------------------------- | ----------------------------------------- |
| `writer()`, `reader()`   | Names a topic. The same topic again is the same writer. | Only for a topic that is already named. | Only for a topic that is already named.   |
| `write()`                | Keeps the last sample of each topic for the first step. | The sample goes with the next step.     | The sample goes with the step after that. |
| `start()`                | Boots PX4.                                              | `Refused`                               | `Refused`                                 |
| `step()`, `begin_step()` | `Ended`                                                 | Runs a step.                            | `Refused`                                 |
| `finish_step()`          | `Ended`                                                 | `Refused`                               | Goes on waiting.                          |
| `latest()`               | The last sample, until the next `start()`.              | The last sample.                        | The last sample.                          |
| `stop()`                 | Nothing                                                 | Ends PX4.                               | Ends PX4.                                 |

`stop()`, the destructor, and a step that finds PX4 gone wait for its end for at most `Options::stop_timeout_ms` (10 seconds).
After that PX4 is killed, and the end of its flight log is missing.

:::

### PX4's Commands

The [px4-&lt;command&gt; programs](../concept/system_startup.md#posix-linux-macos) find a vehicle of your program if `PX4_RUNTIME_DIR` names its directory:

```sh
PX4_RUNTIME_DIR=flight build/px4_sitl_sih/bin/px4-listener vehicle_status
```

For another vehicle than the first one, add its `Options::instance` directly after the name of the command, for example `--instance 2`.

## Gamepads and Commands

You can connect a gamepad to _QGroundControl_ [as usual](index.md#joystick-gamepad-integration).
If your program reads the gamepad itself, write `ManualControl`, and put `PX4_PARAM_COM_RC_IN_MODE=2` into `Options::environment`.
PX4 then listens to your program and to the ground control station.
The vehicle follows the sticks in a mode for a pilot, such as [Position mode](../flight_modes_mc/position.md), and PX4 starts in [Hold mode](../flight_modes_mc/hold.md).

For flights without a pilot, such as automated tests, your program can also write a [VehicleCommand](../msg_docs/VehicleCommand.md) and read its answer, the [VehicleCommandAck](../msg_docs/VehicleCommandAck.md).
The example `pilot.hpp` arms, takes off and lands in this way.
To fly to a point, write the command 192 (`DO_REPOSITION`) with 1 in `param2`, and latitude, longitude and altitude above sea level in `param5` to `param7`.

## Who Can Connect {#ports}

`Options::ports` decides who can connect to PX4 over MAVLink:

| Value              | Who can connect                                                         |
| ------------------ | ----------------------------------------------------------------------- |
| `Ports::Localhost` | Programs on the same computer. This is the default.                     |
| `Ports::Network`   | Programs on every computer that reaches PX4.                            |
| `Ports::Closed`    | Nobody, for flights without a ground control station and without ROS 2. |

On the same computer, _QGroundControl_ and MAVSDK connect on their own.
A container counts as another computer, and so does WSL for a program on Windows.
For these, set `px4_sitl::Ports::Network`, and give the ground control station the address of PX4, as in [QGroundControl on Windows](../dev_setup/dev_env_windows_wsl.md#qgroundcontrol-on-windows).

::: warning
With `Ports::Network`, whoever reaches the ports can control PX4, because MAVLink checks nobody by default.
See [MAVLink Security Hardening](../mavlink/security_hardening.md).
:::

ROS 2 works with the first two values, because PX4 itself connects to the [agent](../middleware/uxrce_dds.md).
It looks for it on the same computer, unless you change [UXRCE_DDS_AG_IP](../advanced_config/parameter_reference.md#UXRCE_DDS_AG_IP).

## Several Vehicles

Use one `Vehicle` for each, with its own `Options::folder` and its own `Options::instance` from 0 to 249.
If `start()` returns `InUse`, another PX4 already has the directory or the ports of this number, so take the next one.
A PX4 whose program has just crashed can have them for a moment longer.
Vehicles with closed [ports](#ports) can all have the same number.
A `Vehicle` cannot be copied or moved, so keep them in a `std::deque`.
Begin the step of all vehicles before you finish the first one, so that they calculate at the same time:

```cpp
for (Drone &drone : drones) {
    drone.quadrotor.step();

    if (drone.vehicle.begin_step(time) != px4_sitl::Result::Ok) {
        return fail(drone.vehicle.problem()); // prints it and returns 1
    }
}

for (Drone &drone : drones) {
    if (drone.vehicle.finish_step() != px4_sitl::Result::Ok) {
        return fail(drone.vehicle.problem());
    }

    // ...
}
```

This is from [four_vehicles.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/examples/four_vehicles.cpp).
The MAVLink system ID of a vehicle is its instance number plus 1, and its [ports](../sim_sih/index.md#port-reference) are counted up in the same way.

## Many Flights

These options help if you fly thousands of times, for tests or for training:

- `folder`: Use a new one for each flight.
  PX4 saves parameters, missions and the state of its calibration in there, so a second flight in the same directory does not begin like the first one.
- `ports`: Set it to `px4_sitl::Ports::Closed` if no ground control station has to connect.
- `environment`: `PX4_PARAM_SDLOG_BACKEND=0` switches off the flight logs, which take more than 10 MB for each simulated minute.

## Repeat a Flight {#repeat}

Two flights with the same sensors differ a little, because the threads of PX4 run side by side.
Set `Options::repeatable`, and PX4 runs them one at a time and always in the same order.
The same start and the same input then give the same flight, down to the last bit.
This only holds for the same `px4` on the same type of processor.

You can repeat a flight in which something went wrong, or compare two versions of your own code.

The example [same_flight_twice.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/examples/same_flight_twice.cpp) flies twice, the second time on a busy computer, and compares every sample:

```sh
build/px4_sitl_examples/same_flight_twice build/px4_sitl_sih/bin/px4 flights
```

For your own program:

- Set `Options::ports` to `px4_sitl::Ports::Closed`, because messages from outside come at another time in each flight.
  `start()` refuses a flight that repeats with open ports.
- Begin each flight with a copy of the same directory, or with a new one.
- Use the same random numbers for the noise of your sensors.

A finished step then means that all threads of PX4 have finished their work, also commander and navigator.
A step takes longer than without this option.

You can compare every value of every topic, except for `cpuload` and `logger_status`, which measure your computer.
Compare the texts of `log_message` and `mavlink_log` only up to their first zero, because PX4 does not clear the bytes behind them.

### Missions Without a Ground Control Station

No ground control station can connect to a flight that repeats.
To fly a mission in it:

1. Start PX4 once with the default ports, and upload the mission.
   Read the topic `mission` while you do this, and keep its last message.
2. Call `stop()`, and keep the directory of the vehicle.
3. For each flight, copy the directory, start PX4 in the copy, and write the kept message in the first step, with `timestamp` 0.
4. Select mission mode and arm with [VehicleCommand](../msg_docs/VehicleCommand.md).

### Modules in a Flight That Repeats

This section is for you if you write modules for PX4: they take part in the turns as well.
A thread keeps its turn until it waits in a function of PX4, such as `px4_usleep()`, `px4_poll()` or `px4_sem_wait()`, or until the `Run()` of its work item returns.
Follow these rules:

- Use a work queue, `px4_task_spawn_cmd()` or `px4_pthread_create()`.
  What a thread from `pthread_create()` or `std::thread` does comes at another time in each flight.
- Wait for another thread of PX4 only with the functions above.
  In a loop with `usleep()`, or with `pthread_cond_wait()`, your thread keeps its turn, and the other one never gets one.
- Do not hold a `pthread_mutex_t` while you wait.
  The next thread that locks it keeps its turn for ever.
- If only something outside of PX4 can end the wait, such as a message on a socket, call `px4_lockstep_leave()` before it and `px4_lockstep_enter()` after it.
  What your thread does after that does not repeat.

A wait that ends by itself, such as writing a file, needs nothing: the step takes longer, and the flight still repeats.

If a thread keeps its turn, the simulation stands still, and PX4 prints after 5 seconds that `my_module has kept its turn for 5 s`.
This can also be a thread that waits for a mutex, while the thread that has the mutex waits for its turn.

## Airframes

`Options::airframe` selects the parameters of the vehicle, such as its geometry and which output belongs to which motor.
These airframes fit a vehicle model of your own:

| Airframe                       | Vehicle          | Outputs                                                                                          |
| ------------------------------ | ---------------- | ------------------------------------------------------------------------------------------------ |
| `none_iris`                    | Quadcopter       | 0 to 3: motors                                                                                   |
| `gazebo-classic_typhoon_h480`  | Hexacopter       | 0 to 5: motors                                                                                   |
| `gazebo-classic_plane`         | Fixed-wing plane | 2: rudder, 3: left flap, 4: motor, 5: left aileron, 6: right aileron, 7: elevator, 8: right flap |
| `gazebo-classic_standard_vtol` | Standard VTOL    | 0 to 3: lift motors, 4: forward motor, 5: left aileron, 6: right aileron, 7: elevator            |

- Planes and VTOLs need an airspeed sensor.
- `gazebo-classic_plane` does not arm without a ground control station.
  For flights without one, put `PX4_PARAM_NAV_DLL_ACT=0` into `Options::environment`.
- Airframes that begin with `gz_` have no outputs for your program, and `start()` refuses them if you read `ActuatorOutputs`.
- With one that begins with `sihsim_`, PX4 simulates the vehicle too ([SIH](../sim_sih/index.md)).
  Your program writes no sensors, and only moves the time.

You can change any parameter through `Options::environment`, for example the position of a rotor with `PX4_PARAM_CA_ROTOR0_PX=0.2`.
If this PX4 does not have the parameter, `start()` fails, and `problem()` names it.
PX4 does not check the value, and ignores everything from the first wrong character on: `two` counts as 0, and `1,5` as 1.
For more changes, copy `10016_none_iris` in `etc/init.d-posix/airframes` to a new number and name, such as `22222_my_quadcopter`, and set `Options::airframe` to `my_quadcopter`.
You do not have to build PX4 again for it.
See [Adding a Frame Configuration](../dev_airframes/adding_a_new_frame.md) for what goes into the file, and [Actuator Configuration](../config/actuators.md) for the geometry.

For a first flight, leave the parameters as they are: `none_iris` has flown quadcopters from 0.6 to 12 kg.
If yours swings, see [Multicopter PID Tuning](../config_mc/pid_tuning_guide_multicopter.md).

## Other Topics

Your program can use any topic of PX4, except for messages that contain other messages.
Write a struct with the fields that you need, for example for the [HealthReport](../msg_docs/HealthReport.md):

```cpp
struct HealthReport {
    uint64_t health_error_flags{}, arming_check_error_flags{};

    static constexpr char topic[] = "health_report";
    static constexpr char fields[] = "uint64_t health_error_flags;"
        "uint64_t arming_check_error_flags;";
};
```

- Names and types are those of the message, and `fields` lists them in the order of the struct.
- The compiler can leave gaps between fields, or at the end.
  Name them `_padding0`, `_padding1` and so on, for example `uint8_t _padding0[3]{};` in the struct and `uint8_t[3] _padding0;` in `fields`.
  If the text does not fit the struct, the program does not compile.
  Only two fields of the same type in the wrong order are not noticed.
- A field that your program reads can have a wider type than in the message, such as `double` for a `float`.
- An array can be shorter than in the message, but not longer.
- If your program writes the topic, add `static constexpr px4_sitl::Access access = px4_sitl::Access::Write;`.
