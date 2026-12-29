# Gazebo Vehicles

This topic lists/displays the vehicles supported by the PX4 [Gazebo](../sim_gazebo_gz/index.md) simulation, and the `make` commands required to run them (the commands are run from a terminal in the **PX4-Autopilot** directory).

The models are included in PX4 as a submodule that is fetched from the [Gazebo Models Repository](../sim_gazebo_gz/gazebo_models.md).

Supported vehicle types include: mutirotor, VTOL, Plane, Rover.

:::warning
See [Gazebo Classic Vehicles](../sim_gazebo_classic/vehicles.md) for vehicles that work with the older [Gazebo "Classic" simulation](../sim_gazebo_classic/index.md).
Note that vehicle models are not interchangeable between the two versions of the simulator: the vehicles on this page only work with (new) [Gazebo](../sim_gazebo_gz/index.md).
:::

## Multicopter

### X500 Quadrotor

```sh
make px4_sitl gz_x500
```

### X500 Quadrotor with Visual Odometry

```sh
make px4_sitl gz_x500_vision
```

![x500 in Gazebo](../../assets/simulation/gazebo/vehicles/x500.png)

### X500 Quadrotor with Depth Camera (Front-facing)

This model has a forward-facting depth camera attached, modelled on the [OAK-D](https://shop.luxonis.com/products/oak-d).

```sh
make px4_sitl gz_x500_depth
```

![x500 with depth camera in Gazebo](../../assets/simulation/gazebo/vehicles/x500_depth.png)

### X500 Quadrotor with Monocular Camera

This model has a simple monocular camera sensor attached (there is no physical camera visualization on the model itself).

```sh
make px4_sitl gz_x500_mono_cam
```

::: info
You can view the camera's video in QGroundControl (see [Video Streaming](../sim_gazebo_gz/index.md#video-streaming)).
:::

### X500 Quadrotor with Monocular Camera (Down-facing)

This model has a simple monocular camera sensor attached facing down (there is no physical camera visualization on the model itself).

This can be used with the [Aruco world](../sim_gazebo_gz/worlds.md#aruco) to test precision landing.

```sh
make px4_sitl gz_x500_mono_cam_down
```

### X500 Quadrotor with 1D LIDAR (Down-facing)

This model has a LIDAR attached to the bottom, modelled on the [Lightware LW20/C](../sensor/sfxx_lidar.md).

It has a range between 0.1 and 100m.

The model can be used for testing [rangefinder](../sensor/rangefinders.md) use cases like [landing](../flight_modes_mc/land.md) or [terrain following](../flying/terrain_following_holding.md).

```sh
make px4_sitl gz_x500_lidar_down
```

![x500 with down-facing 1D LIDAR in Gazebo](../../assets/simulation/gazebo/vehicles/x500_lidar_down.png)

### X500 Quadrotor with Optical Flow

<Badge type="tip" text="PX4 v1.16" />

This model has a downward facing camera that simulates an [optical flow](../sensor/optical_flow.md) sensor, and a downward facing LIDAR.
GNSS is disabled, so that you can test navigating with optical flow only.

```sh
make px4_sitl gz_x500_flow
```

![x500 with optical flow sensor and down-facing LIDAR in Gazebo](../../assets/simulation/gazebo/vehicles/x500_flow.png)

::: info
The ground in the world must have a visible texture.
The [default world](../sim_gazebo_gz/worlds.md#default) doesn't, so the vehicle can't hold position there.
:::

### X500 Quadrotor with 1D LIDAR (Front-facing)

This model has a LIDAR attached to the front, modelled on the [Lightware LW20/C](../sensor/sfxx_lidar.md).

It has a range between 0.2 and 100m.

The model can be used for testing [Collision Prevention](../computer_vision/collision_prevention.md#gazebo-simulation).

```sh
make px4_sitl gz_x500_lidar_front
```

![x500 with front-facing 1D LIDAR in Gazebo](../../assets/simulation/gazebo/vehicles/x500_lidar_front.png)

### X500 Quadrotor with 2D LIDAR

This model has a 2D LIDAR attached, modelled on the [Hokuyo UTM-30LX](https://www.hokuyo-aut.jp/search/single.php?serial=169).
It has a range between 0.1 and 30m, and scans in a 270° arc.
The model can be used for testing [Collision Prevention](../computer_vision/collision_prevention.md#gazebo-simulation).

```sh
make px4_sitl gz_x500_lidar_2d
```

![x500 with 2D LIDAR in Gazebo](../../assets/simulation/gazebo/vehicles/x500_lidar_2d.png)

::: info
The sensor information is written to the [ObstacleDistance](../msg_docs/ObstacleDistance.md) UORB message used by collision prevention.
:::

### X500 Quadrotor with Gimbal (Front-facing)

This model has a [gimbal](../advanced/gimbal_control.md) attached to the front with angular ranges of

- roll: [- $\frac{\pi}{4}$, $\frac{\pi}{4}$]
- pitch: [- $\frac{3\pi}{4}$, $\frac{\pi}{4}$]
- yaw: infinite rotation

The gimbal joints uses position control with a kinematic chain ZXY.

According to the file [Gimbal model.sdf file](https://github.com/PX4/PX4-gazebo-models/blob/main/models/gimbal/model.sdf):

- the default horizontal field of view is 2.0 rad ~= 115°
- the default vertical field of view is 0.8848 rad ~= 50.7°

![Quadrotor(x500) with gimbal (Front-facing) in Gazebo](../../assets/simulation/gazebo/vehicles/x500_gimbal.png).

```sh
make px4_sitl gz_x500_gimbal
```

### PX4 Vision Quadrotor

A model of the [PX4 Vision](../complete_vehicles_mc/px4_vision_kit.md) development kit.
The model doesn't include the kit's cameras, optical flow sensor, or distance sensor.

```sh
make px4_sitl gz_px4vision
```

![PX4 Vision quadrotor in Gazebo](../../assets/simulation/gazebo/vehicles/px4vision.png)

### Omnicopter

<Badge type="tip" text="PX4 v1.15" />

An [omnicopter](../frames_multicopter/omnicopter.md) with eight motors, which can move in any direction without tilting.

```sh
make px4_sitl gz_omnicopter
```

![Omnicopter in Gazebo](../../assets/simulation/gazebo/vehicles/omnicopter.png)

## Plane/Fixed-wing

### Standard Plane

```sh
make px4_sitl gz_rc_cessna
```

![Plane in Gazebo](../../assets/simulation/gazebo/vehicles/rc_cessna.png)

### Advanced Plane

<Badge type="tip" text="PX4 v1.15" />

```sh
make px4_sitl gz_advanced_plane
```

![Advanced Plane in Gazebo](../../assets/simulation/gazebo/vehicles/advanced_plane.png)

::: info
The difference between the Advanced Plane and the "regular plane" lies in the Lift Physics that the two models use:

- You can configure the _Advanced Lift Drag_ plugin used by the model to more closely match a particular vehicle using the [Advanced Lift Drag Tool](../sim_gazebo_gz/tools_avl_automation.md).
- For more detail on the lift calculations for the Advanced Plane, see [PX4-SITL_gazebo-classic/src/liftdrag_plugin/README.md](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/main/src/liftdrag_plugin/README.md)

:::

## VTOL

### Standard VTOL

```sh
make px4_sitl gz_standard_vtol
```

![Standard VTOL in Gazebo Classic](../../assets/simulation/gazebo/vehicles/standard_vtol.png)

### Quad Tailsitter VTOL

A VTOL tailsitter model that uses differential thrust for pitch, roll, and yaw control.

```sh
make px4_sitl gz_quadtailsitter
```

![VTOL quad tailsitter in Gazebo](../../assets/simulation/gazebo/vehicles/vtol_quad_tailsitter.png)

### Tiltrotor VTOL

A VTOL Plane, where during the transition the front two motors will tilt forward and be used for forward thrust.

```sh
make px4_sitl gz_tiltrotor
```

![VTOL Tiltrotor in Gazebo](../../assets/simulation/gazebo/vehicles/vtol_tiltrotor.png)

## Rover

### Differential Rover

[Differential Rover](../frames_rover/index.md#differential) uses the [rover world](../sim_gazebo_gz/worlds.md#rover) by default.

```sh
make px4_sitl gz_rover_differential
```

![Differential Rover in Gazebo](../../assets/simulation/gazebo/vehicles/rover_differential.png)

### Ackermann Rover

[Ackermann Rover](../frames_rover/index.md#ackermann) uses the [rover world](../sim_gazebo_gz/worlds.md#rover) by default.

```sh
make px4_sitl gz_rover_ackermann
```

![Ackermann Rover in Gazebo](../../assets/simulation/gazebo/vehicles/rover_ackermann.png)

### Mecanum Rover

[Mecanum Rover](../frames_rover/index.md#mecanum) uses the [rover world](../sim_gazebo_gz/worlds.md#rover) by default.

```sh
make px4_sitl gz_rover_mecanum
```

![Mecanum Rover in Gazebo](../../assets/simulation/gazebo/vehicles/rover_mecanum.png)

### Aion Robotics R1 Rover

<Badge type="tip" text="PX4 v1.15" />

A model of the [Aion Robotics R1](../complete_vehicles_rover/aion_r1.md), which is a [differential rover](../frames_rover/index.md#differential).
It uses the [rover world](../sim_gazebo_gz/worlds.md#rover) by default.

```sh
make px4_sitl gz_r1_rover
```

![Aion Robotics R1 rover in Gazebo](../../assets/simulation/gazebo/vehicles/r1_rover.png)

### Zero-Turn Lawnmower

<Badge type="tip" text="PX4 v1.15" />

A lawnmower that steers as a [differential rover](../frames_rover/index.md#differential).
It uses the [lawn world](../sim_gazebo_gz/worlds.md#lawn) by default.

```sh
make px4_sitl gz_lawnmower
```

![Zero-turn lawnmower in Gazebo](../../assets/simulation/gazebo/vehicles/lawnmower.png)

## Underwater Vehicle

### BlueROV2 Heavy

<Badge type="tip" text="PX4 v1.17" />

A model of the [BlueROV2](../frames_sub/bluerov2.md) in its Heavy Configuration, with eight thrusters.
It uses the [underwater world](../sim_gazebo_gz/worlds.md#underwater) by default.

```sh
make px4_sitl gz_uuv_bluerov2_heavy
```

![BlueROV2 Heavy in Gazebo](../../assets/simulation/gazebo/vehicles/bluerov2_heavy.png)

## Spacecraft

The spacecraft models need the `px4_sitl_spacecraft` build, because `px4_sitl` doesn't include the spacecraft controller.
Gazebo downloads the models the first time that you use them, so you need an internet connection.

### ATMOS

<Badge type="tip" text="PX4 v1.17" />

A model of [ATMOS](https://atmos.discower.io), a free-flyer with eight thrusters that is used to test spacecraft control on the ground.

```sh
make px4_sitl_spacecraft gz_atmos
```

![ATMOS in Gazebo](../../assets/simulation/gazebo/vehicles/atmos.png)

### ATMOS Dual

<Badge type="tip" text="PX4 v1.18" />

The dual actuation version of [ATMOS](#atmos).

```sh
make px4_sitl_spacecraft gz_atmos_dual
```

![ATMOS Dual in Gazebo](../../assets/simulation/gazebo/vehicles/atmos_dual.png)
