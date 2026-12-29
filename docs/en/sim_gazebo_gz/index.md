# Gazebo Simulation

:::warning
Gazebo was previously known as "Gazebo Ignition" (while _Gazebo Classic_ was previously known as Gazebo).
See the [official blog post](https://www.openrobotics.org/blog/2022/4/6/a-new-era-for-gazebo) for more information.
:::

[Gazebo](https://gazebosim.org/docs/latest/getstarted/) is an open source robotics simulator.
It supersedes the older [Gazebo Classic](../sim_gazebo_classic/index.md) simulator, and is the only supported version of Gazebo for Ubuntu 22.04 and onwards.

**Supported Vehicles:** Quadrotor, Plane, VTOL, Rover

<lite-youtube videoid="eRzdGD2vgkU" title="PX4 SITL Ignition Gazebo Tunnel Environment"/>

::: info
See [Simulation](../simulation/index.md) for general information about simulators, the simulation environment, and simulation configuration (e.g. supported vehicles).
:::

## Installation (Ubuntu Linux)

Gazebo Harmonic is installed by default on Ubuntu 22.04 as part of the normal [development environment setup](../dev_setup/dev_env_linux_ubuntu.md#simulation-and-nuttx-pixhawk-targets).

Gazebo versions Harmonic, Ionic, and Jetty are supported on Ubuntu 24.04. The latest installed Gazebo release is used by default.

:::info
The PX4 installation scripts are based on the instructions: [Binary Installation on Ubuntu](https://gazebosim.org/docs/harmonic/install_ubuntu/) (gazebosim.org).
:::

::: warning
Gazebo Harmonic cannot be installed on Ubuntu 20.04 and earlier.

On Ubuntu 20.04 we recommend use [Gazebo Classic](../sim_gazebo_classic/index.md).
If you really must use Gazebo then you should update to Ubuntu 22.04.

Until November 2024 it is possible to [install Gazebo Garden](https://gazebosim.org/docs/garden/install_ubuntu/) on Ubuntu 20.04.
After that date Garden will reach end-of-life and should not be used.
:::

## Running the Simulation

Gazebo SITL simulation can be conveniently run using a `make` command as shown below:

```sh
cd /path/to/PX4-Autopilot
make px4_sitl gz_x500
```

This runs both the PX4 SITL instance and the Gazebo client.

The supported vehicles and `make` commands are listed below.
Note that all gazebo make targets have the prefix `gz_`.

| Vehicle                                                                                                                              | Command                                  | `PX4_SYS_AUTOSTART` |
| ------------------------------------------------------------------------------------------------------------------------------------ | ---------------------------------------- | ------------------- |
| [Quadrotor (x500)](../sim_gazebo_gz/vehicles.md#x500-quadrotor)                                                                      | `make px4_sitl gz_x500`                  | 4001                |
| [X500 Quadrotor with Depth Camera (Front-facing)](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-depth-camera-front-facing)        | `make px4_sitl gz_x500_depth`            | 4002                |
| [Quadrotor(x500) with Vision Odometry](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-visual-odometry)                             | `make px4_sitl gz_x500_vision`           | 4005                |
| [Quadrotor(x500) with 1D LIDAR (Down-facing)](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-1d-lidar-down-facing)                 | `make px4_sitl gz_x500_lidar_down`       | 4016                |
| [Quadrotor(x500) with Optical Flow](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-optical-flow)                                   | `make px4_sitl gz_x500_flow`             | 4021                |
| [Quadrotor(x500) with Monocular Camera](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-monocular-camera)                           | `make px4_sitl gz_x500_mono_cam`         | 4010                |
| [Quadrotor(x500) with Monocular Camera (Down-facing)](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-monocular-camera-down-facing) | `make px4_sitl gz_x500_mono_cam_down`    | 4014                |
| [Quadrotor(x500) with 2D LIDAR](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-2d-lidar)                                           | `make px4_sitl gz_x500_lidar_2d`         | 4013                |
| [Quadrotor(x500) with 1D LIDAR (Front-facing)](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-1d-lidar-front-facing)               | `make px4_sitl gz_x500_lidar_front`      | 4017                |
| [Quadrotor(x500) with gimbal (Front-facing) in Gazebo](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-gimbal-front-facing)         | `make px4_sitl gz_x500_gimbal`           | 4019                |
| [PX4 Vision Quadrotor](../sim_gazebo_gz/vehicles.md#px4-vision-quadrotor)                                                            | `make px4_sitl gz_px4vision`             | 4006                |
| [Omnicopter](../sim_gazebo_gz/vehicles.md#omnicopter)                                                                                | `make px4_sitl gz_omnicopter`            | 8011                |
| [VTOL](../sim_gazebo_gz/vehicles.md#standard-vtol)                                                                                   | `make px4_sitl gz_standard_vtol`         | 4004                |
| [Plane](../sim_gazebo_gz/vehicles.md#standard-plane)                                                                                 | `make px4_sitl gz_rc_cessna`             | 4003                |
| [Advanced Plane](../sim_gazebo_gz/vehicles.md#advanced-plane)                                                                        | `make px4_sitl gz_advanced_plane`        | 4008                |
| [Quad Tailsitter VTOL](../sim_gazebo_gz/vehicles.md#quad-tailsitter-vtol)                                                            | `make px4_sitl gz_quadtailsitter`        | 4018                |
| [Tiltrotor VTOL](../sim_gazebo_gz/vehicles.md#tiltrotor-vtol)                                                                        | `make px4_sitl gz_tiltrotor`             | 4020                |
| [Differential Rover](../sim_gazebo_gz/vehicles.md#differential-rover)                                                                | `make px4_sitl gz_rover_differential`    | 50000               |
| [Ackermann Rover](../sim_gazebo_gz/vehicles.md#ackermann-rover)                                                                      | `make px4_sitl gz_rover_ackermann`       | 51000               |
| [Mecanum Rover](../sim_gazebo_gz/vehicles.md#mecanum-rover)                                                                          | `make px4_sitl gz_rover_mecanum`         | 52000               |
| [Aion Robotics R1 Rover](../sim_gazebo_gz/vehicles.md#aion-robotics-r1-rover)                                                        | `make px4_sitl gz_r1_rover`              | 4009                |
| [Zero-Turn Lawnmower](../sim_gazebo_gz/vehicles.md#zero-turn-lawnmower)                                                              | `make px4_sitl gz_lawnmower`             | 4011                |
| [BlueROV2 Heavy](../sim_gazebo_gz/vehicles.md#bluerov2-heavy)                                                                        | `make px4_sitl gz_uuv_bluerov2_heavy`    | 60002               |
| [ATMOS](../sim_gazebo_gz/vehicles.md#atmos)                                                                                          | `make px4_sitl_spacecraft gz_atmos`      | 70000               |
| [ATMOS Dual](../sim_gazebo_gz/vehicles.md#atmos-dual)                                                                                | `make px4_sitl_spacecraft gz_atmos_dual` | 70001               |

All [vehicle models](../sim_gazebo_gz/vehicles.md) (and [worlds](#specify-world)) are included as a submodule from the [Gazebo Models Repository](../sim_gazebo_gz/gazebo_models.md) repository.

The commands above launch a single vehicle with the full UI.
_QGroundControl_ should be able to automatically connect to the simulated vehicle.

### Standalone Mode

Another way that Gazebo SITL can be connected is in _standalone mode_.
In this mode PX4 SITL and Gazebo are started separately in their own terminals.
By default these terminals are on the same host, but you can also connect SITL and Gazebo instances running on any two devices on the network (or even different networks if you use a VPN to connect them).

You start PX4 in standalone mode by prefixing the `make` command with `PX4_GZ_STANDALONE=1`:

```sh
cd /path/to/PX4-Autopilot
PX4_GZ_STANDALONE=1 make px4_sitl gz_x500
```

PX4 SITL will then wait until it detects an instance of _gz-server_, and then connect to it.

::: info
If you have not yet started _gz-server_ when you run the `make` command, you will see the following warning until gazebo has been started and an instance of _gz-server_ is detected by PX4:

```sh
WARN [gz bridge] Service call timed out as Gazebo has not been detected
```

:::

The simplest way to start the simulation is to use the Python script [simulation-gazebo](https://github.com/PX4/PX4-gazebo-models/blob/main/simulation-gazebo), which can be found in the [Gazebo Models Repository](../sim_gazebo_gz/gazebo_models.md) repository.
This can be used to launch a _gz-server_ instance with any supported world and vehicle.

The script can be used without installing any additional dependencies, and will fetch the supported PX4 models and worlds on first use (by default) and save them to `~/.simulation-gazebo`.
If called again the script will use this directory to get models and worlds.
Therefore if you want to use your own model and run it in standalone mode, you will have to place its source code in `~/.simulation-gazebo`.

You can fetch the script locally using any method you like, such as `wget`:

```sh
wget https://raw.githubusercontent.com/PX4/PX4-gazebo-models/main/simulation-gazebo
```

The script can be started with:

```sh
cd /path/to/script/
python3 simulation-gazebo
```

For more information and arguments, see [Gazebo Models](../sim_gazebo_gz/gazebo_models.md).

::: info
If `make px4_sitl gz_x500` gives the error `ninja: error: unknown target 'gz_x500'` then run `make distclean` to start from a clean slate, and try running `make px4_sitl gz_x500` again.
:::

### Headless Mode

You might want to run Gazebo in "headless mode" (without the Gazebo GUI) as it uses fewer resources, and does not rely on your system having a graphics card that properly supports OpenGL rendering.
This makes it faster to load and run, and for many simple use cases may be all you need.

The simulation can be run in headless mode by prefixing the command with the `HEADLESS=1` environment variable:

```sh
HEADLESS=1 make px4_sitl gz_x500
```

### Set Custom Takeoff Location

The takeoff location in Gazebo Classic can be set using environment variables.

The variables to set are: PX4_HOME_LAT, PX4_HOME_LON, and PX4_HOME_ALT.

For example:

```
export PX4_HOME_LAT=51.1788
export PX4_HOME_LON=-1.8263
export PX4_HOME_ALT=101
make px4_sitl gz_x500
```

### Specify World

The simulation can be run inside a particular world by concatenating the desired world to the name of the desired vehicle.
For example, to run the windy world with the `x500` vehicle you can specify:

```sh
make px4_sitl gz_x500_windy
```

You can also specify the world using the `PX4_GZ_WORLD` environment variable:

```sh
PX4_GZ_WORLD=windy make px4_sitl gz_x500
```

The [supported worlds](../sim_gazebo_gz/worlds.md) are listed below.

| World             | Command                           | Description                                                                   |
| ----------------- | --------------------------------- | ----------------------------------------------------------------------------- |
| `default`         | `make px4_sitl *`                 | Empty world (a grey plane)                                                    |
| `aruco`           | `make px4_sitl *_aruco`           | Empty world with aruco marker for testing precision landing                   |
| `baylands`        | `make px4_sitl *_baylands`        | Baylands world surrounded by water                                            |
| `forest`          | `make px4_sitl *_forest`          | Clearing surrounded by trees, with a textured ground for testing optical flow |
| `kth_marinarium`  | `make px4_sitl *_kth_marinarium`  | Enclosed water tank for testing underwater vehicles                           |
| `kthspacelab`     | `make px4_sitl *_kthspacelab`     | KTH Space Robotics Lab for testing spacecraft                                 |
| `lawn`            | `make px4_sitl *_lawn`            | Lawn world for testing rovers                                                 |
| `rover`           | `make px4_sitl *_rover`           | Rover world (optimised/preferred)                                             |
| `ridge`           | `make px4_sitl *_ridge`           | World with a sloped ridge for testing terrain following                       |
| `underwater`      | `make px4_sitl *_underwater`      | Open water above an uneven sea floor                                          |
| `walls`           | `make px4_sitl *_walls`           | Wall world for testing collision prevention                                   |
| `windy`           | `make px4_sitl *_windy`           | Empty world with wind enabled                                                 |
| `moving_platform` | `make px4_sitl *_moving_platform` | World with moving takeoff / landing platform                                  |

:::warning
Note that if no world is specified, PX4 will use the `default` world, except for [vehicles that load a specific world](../sim_gazebo_gz/worlds.md#model_specific_worlds).
However you must not _explicitly_ specify `_default` on the model as this will prevent PX4 from launching.
In other words, use `make px4_sitl gz_x500` instead of `make px4_sitl gz_x500_default` for the default.
:::

::: info
Baylands world throws a warning in Gazebo Harmonic because there are so many meshes.
This can be ignored:

```sh
[Wrn] [SDFFeatures.cc:843] The geometry element of collision [collision] couldn't be created
```

:::

### Change Simulation Speed

PX4 SITL can be run faster or slower than real-time when using Gazebo.

The speed factor is set using the environment variable `PX4_SIM_SPEED_FACTOR`.
For example, to run the Gazebo simulation of the X500 frame at 2 times the real time speed:

```sh
PX4_SIM_SPEED_FACTOR=2 make px4_sitl gz_x500
```

To run at half real-time:

```sh
PX4_SIM_SPEED_FACTOR=0.5 make px4_sitl gz_x500
```

You can apply the factor to all SITL runs in the current session using `EXPORT`:

```sh
export PX4_SIM_SPEED_FACTOR=2
make px4_sitl gz_x500
```

::: info
At some point IO or CPU will limit the speed that is possible on your machine and it will be slowed down "automatically".
Powerful desktop machines can usually run the simulation at around 6-10x, for notebooks the achieved rates can be around 3-4x.
:::

::: info
The simulators are run in _lockstep_, which means that Gazebo runs the simulator at the same speed as PX4 (the GZBridge sets the PX4 time on every sim step, in the `clockCallback`).
In addition to being a precondition for running the simulation faster/slower than real-time, this also allows you to pause the simulation in order to step through code.
Lockstep cannot be disabled on Gazebo.
:::

### Video Streaming

Some models (e.g. `gz_x500_mono_cam`, `gz_x500_gimbal`) include a camera and support video streaming. By default, the stream is published over UDP on port 5600 using the RTP protocol.

#### Prerequisites

GStreamer 1.0 is required. The necessary dependencies are included in the standard PX4 installation scripts for Ubuntu Linux and macOS.

::: info
Required packages: `gstreamer1.0-plugins-base`, `gstreamer1.0-plugins-good`, `gstreamer1.0-plugins-bad`, `gstreamer1.0-plugins-ugly`, `libgstreamer-plugins-base1.0-dev`. If missing, install them via `apt` or your system package manager.
:::

#### Viewing the Video Stream

**QGroundControl (recommended)**

Open **Application Settings > General**, set **Video Source** to _UDP h.264 Video Stream_, and set **UDP Port** to `5600`.

![QGC Video Streaming Settings for Gazebo](../../assets/simulation/gazebo_classic/qgc_gazebo_video_stream_udp.png)

The Gazebo video feed will then appear in QGroundControl exactly as it would from a real camera.

![QGC Video Streaming Gazebo Example](../../assets/simulation/gazebo_classic/qgc_gazebo_video_stream_typhoon.jpg)

**GStreamer pipeline**

To view the stream directly from a terminal:

```sh
gst-launch-1.0 -v udpsrc port=5600 \
  caps='application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264' \
  ! rtph264depay ! avdec_h264 ! videoconvert ! autovideosink sync=false
```

#### Multi-Sensor Simulation

Gazebo can simulate multiple sensor instances for GNSS, IMU, barometer and magnetometer, which is useful for testing failover and multi-EKF.

To support additional sensors they must first be added in the model sdf file following the same convention as primary sensors, but with `_1`, `_2` added at the end of their name.

Then use the appropriate parameter below to specify the number of sensors to enable:

- [SIM_GZ_EN_GPS](../advanced_config/parameter_reference.md#SIM_GZ_EN_GPS)
- [SIM_GZ_EN_IMU](../advanced_config/parameter_reference.md#SIM_GZ_EN_IMU)
- [SIM_GZ_EN_MAG](../advanced_config/parameter_reference.md#SIM_GZ_EN_MAG)
- [SIM_GZ_EN_BARO](../advanced_config/parameter_reference.md#SIM_GZ_EN_BARO)

#### Multi-Vehicle Simulation

In a multi-vehicle simulation, each vehicle instance streams to a separate port starting from `5600` — i.e. `5600`, `5601`, `5602`, and so on. If an instance (other than the first, which acts as the Gazebo world host) is restarted, it resumes streaming on its originally assigned port.

#### Advanced Usage

The default port and protocol (RTP) can be changed by modifying the world's SDF file.
See the [GStreamer plugin README](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_plugins/gstreamer/README.md) for details.

## Usage/Configuration Options

The startup pipeline allows for highly flexible configuration.
In particular, it is possible to:

- Start a new simulation with an arbitrary world or attach to an already running simulation.
- Add a new vehicle to the simulation or link a new PX4 instance to an existing one.

These scenarios are managed by setting the appropriate environment variables.

### Syntax

The startup syntax takes the form:

```sh
ARGS ./build/px4_sitl_default/bin/px4
```

where `ARGS` is a list of environment variables including:

- `PX4_SYS_AUTOSTART` (**Mandatory**):
  Sets the [airframe autostart id](../dev_airframes/adding_a_new_frame.md) of the PX4 airframe to start.

- `PX4_GZ_MODEL_NAME`:
  Sets the name of an _existing_ model in the gazebo simulation.
  If provided, the startup script tries to bind a new PX4 instance to the Gazebo resource matching exactly that name.
  - The setting is mutually exclusive with `PX4_SIM_MODEL`.

- `PX4_SIM_MODEL`:
  Sets the name of a new Gazebo model to be spawned in the simulator.
  If provided, the startup script looks for a model in the Gazebo resource path that matches the given variable, spawns it and binds a new PX4 instance to it.
  - The setting is mutually exclusive with `PX4_GZ_MODEL_NAME`.

  ::: info
  The environmental variable `PX4_GZ_MODEL` has been deprecated and its functionality merged into `PX4_SIM_MODEL`.
  :::

- `PX4_GZ_MODEL_POSE`:
  Sets the spawning position and orientation of the model when `PX4_SIM_MODEL` is adopted.
  If provided, the startup script spawns the model at a pose following the syntax `"x,y,z,roll,pitch,yaw"`, where the positions are given in metres and the angles are in radians.
  - If omitted, the zero pose `[0,0,0,0,0,0]` is used.
  - If less then 6 values are provided, the missing ones are fixed to zero.
  - This can only be used with `PX4_SIM_MODEL` (not `PX4_GZ_MODEL_NAME`).

- `PX4_GZ_WORLD`:
  Sets the Gazebo world file for a new simulation.
  If it is not given, then [default](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/default.sdf) is used.
  - This variable is ignored if an existing simulation is already running.
  - This value should be [specified for the selected airframe](#adding-new-worlds-and-models) but may be overridden using this argument.
  - If the [moving platform world](../sim_gazebo_gz/worlds.md#moving-platform) is selected using `PX4_GZ_WORLD=moving_platform` (or any world using the moving platform plugin), the platform can be configured using environment variables:
    - `PX4_GZ_PLATFORM_VEL`: Platform speed (m/s).
    - `PX4_GZ_PLATFORM_HEADING_DEG`: Platform heading and direction of velocity (degrees). 0 = east, positive direction is counterclockwise.

- `PX4_SIMULATOR=GZ`:
  Sets the simulator, which for Gazebo must be `gz`.
  - This value should be [set for the selected airframe](#adding-new-worlds-and-models), in which case it does not need to be set as an argument.

- `PX4_GZ_STANDALONE`:
  Lets PX4 know that it should not launch an instance of Gazebo.
  Gazebo will need to be launched separately, as described in [Standalone Mode](#standalone-mode).

- `PX4_GZ_SIM_RENDER_ENGINE`:
  Sets the render engine to be used by gazebo.

  The default rendering engine (OGRE 2) is not well supported on some platforms/environments.
  Specify `PX4_GZ_SIM_RENDER_ENGINE=ogre` to set the rendering engine to OGRE 1 if you have rendering issues when running PX4 on a virtual machine.

- `PX4_SIM_SPEED_FACTOR`:
  Sets the speed factor to run the simulation at [faster/slower than realtime](#change-simulation-speed).

- `PX4_GZ_FOLLOW_OFFSET_X`, `PX4_GZ_FOLLOW_OFFSET_Y`, `PX4_GZ_FOLLOW_OFFSET_Z`:
  Set the relative offset of the follow camera to the vehicle.

- `PX4_NET_INTERFACE`:
  Binds all MAVLink connections to a specific network interface (e.g., `eth0`).
  Useful for containerized environments or multi-NIC systems.
  See [Environment Configuration](../simulation/index.md#environment-configuration) for more information.

::: info
See [Simulation > Environment Configuration](../simulation/index.md#environment-configuration) for simulation environment variables that are common to all simulators.
:::

The PX4 Gazebo worlds and models databases [can be found on GitHub here](https://github.com/PX4/PX4-gazebo-models).

::: info
`gz_env.sh.in` is compiled and made available in `$PX4_DIR/build/px4_sitl_default/gz_env.sh`
:::

### Examples

Here are some examples of the different scenarios covered above.

1. **Start simulator + default world + spawn vehicle at default pose**

   ```sh
   PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4
   ```

2. **Start simulator + default world + spawn vehicle at custom pose (y=2m)**

   ```sh
   PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_POSE="0,2" PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4
   ```

3. **Start simulator + default world + link to existing vehicle**

   ```sh
   PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500 ./build/px4_sitl_default/bin/px4
   ```

4. **Start simulator in standalone mode + connect to Gazebo instance running default world**

   ```sh
   PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4
   ```

   In a separate terminal run:

   ```sh
   python /path/to/simulation-gazebo
   ```

## Adding New Worlds and Models

SDF files, mesh files, textures and anything else to do with the functionality and appearance in Gazebo for worlds and models can be placed in the appropriate `/worlds` and `/models` directories in [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models).

Within PX4 follow the below steps to add models and worlds.

### Adding a Model

To add a new model:

1. Define an [airframe configuration file](../dev_airframes/adding_a_new_frame.md).
1. Define the default parameters for Gazebo in the airframe configuration file (this example is from [x500 quadcopter](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500)):

   ```ini
   PX4_SIMULATOR=${PX4_SIMULATOR:=gz}
   PX4_GZ_WORLD=${PX4_GZ_WORLD:=default}
   PX4_SIM_MODEL=${PX4_SIM_MODEL:=<your model name>}
   ```

   - `PX4_SIMULATOR=${PX4_SIMULATOR:=gz}` sets the default simulator (Gz) for that specific airframe.
   - `PX4_GZ_WORLD=${PX4_GZ_WORLD:=default}` sets the [default world](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/default.sdf) for that specific airframe.

   - Setting the default value of `PX4_SIM_MODEL` lets you start the simulation with just:

     ```sh
     PX4_SYS_AUTOSTART=<your new airframe id> ./build/px4_sitl_default/bin/px4
     ```

1. Add CMake Target for the [airframe](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt).
   - If you plan to use "regular" mode, add your model SDF to `Tools/simulation/gz/models/`.
   - If you plan to use _standalone_ mode, add your model SDF to `~/.simulation-gazebo/models/`

   You can of course also use both.

### Adding Sensors to a Model

PX4 provides many sensors as separate models, such as `airspeed` and `optical_flow`, so that the same sensor can be used on any vehicle.
You add them by including the sensor's model in your vehicle's `model.sdf` and joining it to the vehicle.
Other sensors are defined directly in the vehicle's model.

The table shows what to add for each sensor, and a [model](https://github.com/PX4/PX4-gazebo-models/tree/main/models) to copy from.
PX4 finds sensors by name, so use the link and sensor names shown.

| To simulate                             | Add to the vehicle's model                                                                       | Link / sensor name                  | Copy from         |
| --------------------------------------- | ------------------------------------------------------------------------------------------------ | ----------------------------------- | ----------------- |
| IMU                                     | `imu` sensor                                                                                     | `base_link` / `imu_sensor`          | `x500_base`       |
| Magnetometer                            | `magnetometer` sensor                                                                            | `base_link` / `magnetometer_sensor` | `x500_base`       |
| Barometer                               | `air_pressure` sensor                                                                            | `base_link` / `air_pressure_sensor` | `x500_base`       |
| GNSS                                    | `navsat` sensor                                                                                  | `base_link` / `navsat_sensor`       | `x500_base`       |
| Airspeed, with wind                     | [AirSpeedPlugin](../sim_gazebo_gz/plugins.md#model-plugins)                                      | Set `link_name` to an existing link | `advanced_plane`  |
| Airspeed, without wind                  | `airspeed` model                                                                                 | `airspeed_link` / `air_speed`       | `tiltrotor`       |
| Distance sensor                         | `gpu_lidar` sensor with one sample                                                               | `lidar_sensor_link` / `lidar`       | `x500_lidar_down` |
| 2D LIDAR (collision prevention)         | `lidar_2d_v2` model                                                                              | `link` / `lidar_2d_v2`              | `x500_lidar_2d`   |
| Optical flow                            | `optical_flow` model ([instructions](../sim_gazebo_gz/plugins.md#add-optical-flow-to-a-vehicle)) | `flow_link` / `flow_camera`         | `x500_flow`       |
| Visual odometry                         | Gazebo's `OdometryPublisher` plugin                                                              | -                                   | `x500_vision`     |
| Camera ([video](#video-streaming) only) | `mono_cam` model                                                                                 | -                                   | `x500_mono_cam`   |

The sensors that PX4 reads are enabled by default, using the `SIM_GZ_EN_*` parameters.
To simulate more than one IMU, magnetometer, barometer, or GNSS receiver, see [Multi-Sensor Simulation](#multi-sensor-simulation).

::: info
Use only one source of airspeed.
`AirSpeedPlugin` and the `airspeed` model publish to the same topic.
[SENS_EN_ARSPDSIM](../advanced_config/parameter_reference.md#SENS_EN_ARSPDSIM) enables a third source inside PX4, which ignores wind.
:::

### Adding a World

To add a new world:

1. Add your world to the list of worlds found in the [`CMakeLists.txt` here](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_bridge/CMakeLists.txt).
   This is required in order to allow `CMake` to generate correct targets.
   - If you plan to use "normal" mode, add your world sdf to `Tools/simulation/gz/worlds/`.
   - If you plan to use _standalone_ mode, add your world SDF to `~/.simulation-gazebo/worlds/`

::: info
As long as the world file and the model file are in the Gazebo search path (`GZ_SIM_RESOURCE_PATH`) it is not necessary to add them to the PX4 world and model directories.
However, `make px4_sitl gz_<model>_<world>` won't work with them.
:::

## Extending Gazebo with Plugins

World, vehicle (model), and sensor behaviour can be customised using plugins.
For more information see [Gazebo Plugins](../sim_gazebo_gz/plugins.md).

## Multi-Vehicle Simulation

Multi-Vehicle simulation is supported on Linux hosts.

For more information see: [Multi-Vehicle Simulation with Gazebo](../sim_gazebo_gz/multi_vehicle_simulation.md)

## Further Information

- [px4-simulation-ignition](https://github.com/Auterion/px4-simulation-ignition)
