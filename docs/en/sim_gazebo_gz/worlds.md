# Gazebo Worlds

This topic provides imagery/information about the [Gazebo](../sim_gazebo_gz/index.md) worlds supported by PX4.

The [default world](#default) is spawned by default, though this may be overridden by a [model specific world](#model_specific_worlds).
Developers can also manually specify the world to load: [Gazebo > Specify World](../sim_gazebo_gz/index.md#specify-world) (or [Gazebo Models Repository](../sim_gazebo_gz/gazebo_models.md#gazebo-models-repository-px4-gazebo-models)).

The source code for supported worlds can be found in the [Gazebo Models Repository](../sim_gazebo_gz/gazebo_models.md#gazebo-models-repository-px4-gazebo-models) on GitHub here: [PX4/PX4-gazebo-models/tree/main/worlds](https://github.com/PX4/PX4-gazebo-models/tree/main/worlds).

## Empty (Default) {#default}

Empty world (a grey plane).
This is used by default.

[PX4-gazebo-models/main/worlds/default.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/default.sdf)

![screenshot of default world](../../assets/simulation/gazebo/worlds/default.png)

## Aruco

Aruco world is the default world with the addition of an [ArUco marker](https://docs.opencv.org/4.13.0/d5/dae/tutorial_aruco_detection.html).

This is used in conjunction with the [x500_mono_cam_down](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-monocular-camera-down-facing) airframe to test [precision landing](../advanced_features/precland.md).

[PX4-gazebo-models/main/worlds/aruco.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/aruco.sdf)

![screenshot of Aruco world](../../assets/simulation/gazebo/worlds/aruco.png)

## Baylands

Baylands world surrounded by water.

[PX4-gazebo-models/main/worlds/baylands.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/baylands.sdf)

![Screenshot of Baylands world](../../assets/simulation/gazebo/worlds/baylands.png)

## Forest

<Badge type="tip" text="PX4 v1.16" />

Clearing surrounded by trees.
The ground has a visible texture, which [optical flow](../sensor/optical_flow.md) needs:

```sh
PX4_GZ_WORLD=forest make px4_sitl gz_x500_flow
```

[PX4-gazebo-models/main/worlds/forest.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/forest.sdf)

![screenshot of forest world](../../assets/simulation/gazebo/worlds/forest.png)

## KTH Marinarium

<Badge type="tip" text="PX4 v1.18" />

Enclosed water tank, for testing underwater vehicles in a confined space.
Use it with the [BlueROV2 Heavy](../sim_gazebo_gz/vehicles.md#bluerov2-heavy):

```sh
PX4_GZ_WORLD=kth_marinarium make px4_sitl gz_uuv_bluerov2_heavy
```

[PX4-gazebo-models/main/worlds/kth_marinarium.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/kth_marinarium.sdf)

![screenshot of KTH Marinarium world](../../assets/simulation/gazebo/worlds/kth_marinarium.png)

## KTH Space Robotics Lab

<Badge type="tip" text="PX4 v1.17" />

Flat floor surrounded by a low wall, modelled on the KTH Space Robotics Lab.
Use it with the [spacecraft](../sim_gazebo_gz/vehicles.md#spacecraft) vehicles:

```sh
PX4_GZ_WORLD=kthspacelab make px4_sitl_spacecraft gz_atmos
```

[PX4-gazebo-models/main/worlds/kthspacelab.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/kthspacelab.sdf)

![screenshot of KTH Space Robotics Lab world](../../assets/simulation/gazebo/worlds/kthspacelab.png)

## Lawn

Lawn is a flat green world that is a less-optimized alternative to [rover world](#rover).
It is not recommended as the low frame rate causes segmentation faults on some frames.

[PX4-gazebo-models/main/worlds/lawn.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/lawn.sdf)

![screenshot of lawn world](../../assets/simulation/gazebo/worlds/lawn.png)

## Ridge

<Badge type="tip" text="PX4 v1.18" />

World with a simple sloped ridge for testing terrain following.
It pairs naturally with the [x500_lidar_down](../sim_gazebo_gz/vehicles.md#x500-quadrotor-with-1d-lidar-down-facing) airframe:

```sh
PX4_GZ_WORLD=ridge make px4_sitl gz_x500_lidar_down
```

Layout:

- 500x500 m flat ground at world `z = 0`.
- A 40 m wide, 10 m tall, 40 m long triangular-prism ridge ~20 m east of the spawn (apex at world `(40, 0, 10)`).
  The ridge is continuously sloped (~27°) so the rangefinder reading varies smoothly as the vehicle crosses it, avoiding the spurious EKF terrain-estimate resets that a vertical wall would trigger.
- Spherical coordinates are anchored at `(47.397971, 8.546164, 0)` so home AMSL is 0 by default; raise the elevation to test against non-zero AMSL anchors.

[PX4-gazebo-models/main/worlds/ridge.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/ridge.sdf)

![screenshot of ridge world](../../assets/simulation/gazebo/worlds/ridge.png)

## Rover

Rover world is optimised for rovers (and will be further optimised for rovers) and is the default world for [Ackermann Rover (51000)](../sim_gazebo_gz/vehicles.md#ackermann-rover) (`make px4_sitl gz_rover_ackermann`) and [Aion Robotics R1 Rover (4009)](../sim_gazebo_gz/vehicles.md#aion-robotics-r1-rover) (`make px4_sitl gz_r1_rover`).

[PX4-gazebo-models/main/worlds/rover.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/rover.sdf)

![screenshot of rover world](../../assets/simulation/gazebo/worlds/rover.png)

::: info
Rover world is very similar to [lawn world](#lawn), but with these tow main differences:

- Grid on the ground which is useful as a reference while driving.
- Higher update rate which solves segfault issues specifically with rovers with ackermann steering.

:::

## Underwater

<Badge type="tip" text="PX4 v1.17" />

Open water above an uneven sea floor.
This is the default world for the [BlueROV2 Heavy](../sim_gazebo_gz/vehicles.md#bluerov2-heavy).

[PX4-gazebo-models/main/worlds/underwater.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/underwater.sdf)

![screenshot of underwater world](../../assets/simulation/gazebo/worlds/underwater.png)

## Walls

World with walls that is designed for testing [collision prevention](../computer_vision/collision_prevention.md).

[PX4-gazebo-models/main/worlds/walls.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/walls.sdf)

![screenshot of walls world](../../assets/simulation/gazebo/worlds/walls.png)

## Windy

[Empty world](#default) with wind enabled.

[PX4-gazebo-models/main/worlds/windy.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/windy.sdf)

## Moving Platform

<Badge type="tip" text="PX4 v1.16" />

[Empty world](#default) with the addition of a flat moving platform, to simulate drone operations from moving vehicles like ships or trucks. The platform is controlled by a plugin which is included in the world. The platform is at a height of 2m, so place the vehicle on it with:

```
PX4_GZ_MODEL_POSE=0,0,2.2 PX4_GZ_WORLD=moving_platform make px4_sitl gz_standard_vtol
```

The plugin can be configured with the following environment variables:

- `PX4_GZ_PLATFORM_VEL`: Platform speed (m/s).
- `PX4_GZ_PLATFORM_HEADING_DEG`: Platform heading and direction of velocity (degrees). 0 = east, positive direction is counterclockwise.

[PX4-gazebo-models/main/worlds/moving_platform.sdf](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/moving_platform.sdf)

![screenshot of moving platform world](../../assets/simulation/gazebo/worlds/moving_platform.png)

::: tip
The moving platform plugin can also be used within other worlds.
For more information, see the plugin [README](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/gz_plugins/moving_platform_controller/README.md).
:::

## Model-specific Worlds {#model_specific_worlds}

Some [vehicles](../sim_gazebo_gz/vehicles.md) load a specific world instead of the [default world](#default).
This is set by `PX4_GZ_WORLD` in the vehicle's airframe file, and you can [override it](../sim_gazebo_gz/index.md#specify-world).

The vehicles that load a specific world are:

- [Differential](../sim_gazebo_gz/vehicles.md#differential-rover), [Ackermann](../sim_gazebo_gz/vehicles.md#ackermann-rover), [Mecanum](../sim_gazebo_gz/vehicles.md#mecanum-rover), and [Aion Robotics R1](../sim_gazebo_gz/vehicles.md#aion-robotics-r1-rover) rovers: [Rover world](#rover)
- [Zero-Turn Lawnmower](../sim_gazebo_gz/vehicles.md#zero-turn-lawnmower): [Lawn world](#lawn)
- [BlueROV2 Heavy](../sim_gazebo_gz/vehicles.md#bluerov2-heavy): [Underwater world](#underwater)
