# Рухомі засоби Gazebo Classic

This topic lists/displays the vehicles supported by the PX4 [Gazebo Classic](../sim_gazebo_classic/index.md) simulation and the `make` commands required to run them (the commands are run from a terminal in the **PX4-Autopilot** directory).

Supported vehicle types include: multirotors, VTOL, VTOL Tailsitter, Plane, Submarine/UUV, Boat, Airship.

:::info
The [Gazebo Classic](../sim_gazebo_classic/index.md) page shows how to install Gazebo Classic, how to enable video and load custom maps, and many other configuration options.
:::

## Мультикоптер

### Квадрокоптер (за замовчуванням)

```sh
make px4_sitl gazebo-classic
```

### Квадрокоптер з оптичним потоком

```sh
make px4_sitl gazebo-classic_iris_opt_flow
```

#### Quadrotor with Mock Optical Flow

This model calculates flow from the vehicle's motion instead of a camera image.

```sh
make px4_sitl gazebo-classic_iris_opt_flow_mockup
```

### Квадрокоптер з камерою глибини

Ці моделі мають додану камеру глибини, змодельовану за зразком Intel® RealSense™ D455.

_Forward-facing depth camera:_

```sh
make px4_sitl gazebo-classic_iris_depth_camera
```

_Downward-facing depth camera:_

```sh
make px4_sitl gazebo-classic_iris_downward_depth_camera
```

### Quadrotor with 2D LIDAR

This model has a 360° LIDAR with a range between 0.2 and 6m, and a downward-facing optical flow sensor and LIDAR.
The 360° LIDAR data is only published to ROS 1.

```sh
make px4_sitl gazebo-classic_iris_rplidar
```

![Quadrotor with 2D LIDAR in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/iris_rplidar.png)

### Quadrotor with Foggy LIDAR

This model has a downward-facing LIDAR that simulates the effect of fog.

```sh
make px4_sitl gazebo-classic_iris_foggy_lidar
```

![Quadrotor with foggy LIDAR in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/iris_foggy_lidar.png)

### Quadrotor with IR-LOCK Sensor

This model has an IR-LOCK sensor and a downward-facing LIDAR, for testing [precision landing](../advanced_features/precland.md#simulation).

```sh
make px4_sitl gazebo-classic_iris_irlock
```

### Quadrotor with Visual Odometry

This model uses [visual odometry](../computer_vision/visual_inertial_odometry.md) instead of GNSS.

```sh
make px4_sitl gazebo-classic_iris_vision
```

### Quadrotor with Dual GNSS

This model has two GNSS receivers.

```sh
make px4_sitl gazebo-classic_iris_dual_gps
```

### PX4 Vision (Quadrotor)

A model of the [PX4 Vision](../complete_vehicles_mc/px4_vision_kit.md) development kit, including its depth camera.
The depth camera data is only published to ROS 1.

```sh
make px4_sitl gazebo-classic_px4vision
```

![PX4 Vision in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/px4vision.png)

### Омнікоптер

An [omnicopter](../frames_multicopter/omnicopter.md) with eight motors, which can move in any direction without tilting.

```sh
make px4_sitl gazebo-classic_omnicopter
```

![Omnicopter in Gazebo Classic](../../assets/airframes/multicopter/omnicopter/gazebo.png)

### Typhoon H480 (Гексакоптер)

```sh
make px4_sitl gazebo-classic_typhoon_h480
```

![Typhoon H480 in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/typhoon.jpg)

:::info
This target also supports [video streaming simulation](../sim_gazebo_classic/index.md#video-streaming).
:::

<a id="fixed_wing"></a>

## Літак/Фіксоване крило

### Стандартний літак

```sh
make px4_sitl gazebo-classic_plane
```

![Plane in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/plane.png)

#### Стандартний літак із запуском з катапульти

```sh
make px4_sitl gazebo-classic_plane_catapult
```

This model simulates hand/catapult launch, which can be used for [fixed-wing takeoff](../flight_modes_fw/takeoff.md) in cruise mode, takeoff mode, or missions.

Літак буде автоматично запущено як тільки засіб буде в стані готовності.

#### Standard Plane with Camera

This model has a [survey camera](../sim_gazebo_classic/index.md#simulated-survey-camera).

```sh
make px4_sitl gazebo-classic_plane_cam
```

#### Standard Plane with LIDAR

This model has a downward-facing LIDAR.

```sh
make px4_sitl gazebo-classic_plane_lidar
```

### Покращений літак

This model uses the _Advanced Lift Drag_ plugin, which can be configured to more closely match a particular vehicle.

```sh
make px4_sitl gazebo-classic_advanced_plane
```

### Glider

This model is launched by catapult, like the [Standard Plane with Catapult Launch](#standard-plane-with-catapult-launch).

```sh
make px4_sitl gazebo-classic_glider
```

### Techpod

```sh
make px4_sitl gazebo-classic_techpod
```

![Techpod in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/techpod.png)

### Believer

```sh
make px4_sitl gazebo-classic_believer
```

![Believer in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/believer.png)

## VTOL

### Standard VTOL

```sh
make px4_sitl gazebo-classic_standard_vtol
```

![Standard VTOL in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/standard_vtol.png)

### Тейлсіттер

```sh
make px4_sitl gazebo-classic_tailsitter
```

![Tailsitter VTOL in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/tailsitter.png)

### Tiltrotor VTOL

```sh
make px4_sitl gazebo-classic_tiltrotor
```

![Tiltrotor VTOL in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/tiltrotor.png)

## Безпілотний підводний засіб(Підводний човен)

### HippoCampus TUHH

```sh
make px4_sitl gazebo-classic_uuv_hippocampus
```

![Submarine/UUV](../../assets/simulation/gazebo_classic/vehicles/hippocampus.png)

### BlueROV2 Heavy

A model of the [BlueROV2](../frames_sub/bluerov2.md) in its Heavy Configuration.

```sh
make px4_sitl gazebo-classic_uuv_bluerov2_heavy
```

![BlueROV2 Heavy in Gazebo Classic](../../assets/simulation/gazebo_classic/vehicles/uuv_bluerov2_heavy.png)

## Безпілотний надводний засіб (Човен)

<a id="usv_boat"></a>

### Човен

```sh
make px4_sitl gazebo-classic_boat
```

![Boat/USV](../../assets/simulation/gazebo_classic/vehicles/boat.png)

<a id="airship"></a>

## Дирижабль

### Cloudship

```sh
make px4_sitl gazebo-classic_cloudship
```

![Airship](../../assets/simulation/gazebo_classic/vehicles/airship.png)
