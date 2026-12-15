# Project AirSim Simulation

:::warning
This simulator is [community supported and maintained](../simulation/community_supported_simulators.md).
:::

[Project AirSim](https://github.com/iamaisim/ProjectAirSim) is an MIT-licensed simulation platform for autonomous systems.
Microsoft originally developed it as the successor to AirSim v1, and IAMAI now maintains it.
See [Microsoft's Project AirSim announcement](https://github.com/microsoft/AirSim/blob/main/project_airsim.md) for its origins.

IAMAI lists multirotor, fixed-wing, and VTOL aircraft, including tailsitters, as supported in both PX4 SITL and HITL.

## Software-In-The-Loop (SITL)

SITL airframes include quadrotors and hexarotors, the JSBSim Rascal 110 fixed-wing aircraft, and quad-X tailsitter and quad tiltrotor VTOL aircraft.
See the [PX4 SITL setup guide](https://iamaisim.github.io/ProjectAirSim/controllers/px4/px4_sitl.html), [Rascal 110 example](https://iamaisim.github.io/ProjectAirSim/physics/jsbsim.html#rascal-110-with-px4-sitl), and [flight controller overview](https://iamaisim.github.io/ProjectAirSim/controllers/controllers.html#px4-autopilot).

### Quadrotor Quick Start

The quadrotor example uses the [Simulator MAVLink API](../simulation/index.md#simulator-mavlink-api) with lockstep synchronisation.
See the [Project AirSim PX4 overview](https://iamaisim.github.io/ProjectAirSim/controllers/px4/px4.html#supported-versions-of-px4) for the documented PX4 v1.18.0 configuration.

1. Start PX4 with `make px4_sitl none_iris`.
2. Launch the Project AirSim Blocks environment from the [Project AirSim source build](https://iamaisim.github.io/ProjectAirSim/development/use_source.html).
3. Run `python px4_quadrotor.py sitl` from the Project AirSim Python examples directory.

See the [Project AirSim source revision and quadrotor validation](https://github.com/iamaisim/ProjectAirSim/commit/07d878bb17d95175ef3f10a1c86a88931ef7d48a).

## Hardware-In-The-Loop (HITL)

A physical PX4 flight controller connects to Project AirSim over USB.
The [Project AirSim HITL setup guide](https://iamaisim.github.io/ProjectAirSim/controllers/px4/px4_hitl.html) covers PX4's HIL Quadcopter X.

## Migrating From AirSim v1

See the [migration guide](https://iamaisim.github.io/ProjectAirSim/transition_from_airsim.html) to port existing Unreal environments and client scripts.
