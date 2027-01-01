# VTOLs

PX4 uses the term VTOL to refer to vehicles that support both forward flight like a fixed-wing aircraft ("airplane") and vertical take off and landing like a helicopter or multicopter.

![Vertical Technologies: Deltaquad QuadPlane VTOL](../../assets/airframes/vtol/vertical_technologies_deltaquad/hero.jpg)

VTOL vehicles offer the benefits of both multicopter and fixed-wing flight:

- **Vertical takeoff and landing:** Even inexperienced pilots can take off and land virtually anywhere.
- **Fast and efficient fixed-wing flight:** Faster, further, and longer missions, carrying heavier payloads.
- **Hovering:** Steady platform for photography, structure scans etc.

This section describes the VTOL types and configurations supported by PX4, and provides high-level directions for assembly, configuration, and flight.

## VTOL Types

PX4 supports the three most important/main VTOL types: [Standard VTOL](standardvtol.md), [Tiltrotor](tiltrotor.md), and [Tailsitter](tailsitter.md).

:::: tabs

::: tab Standard VTOL

Separate rotors/flight controls for multicopter and forward flight.
Takes off and lands on belly.

![Vertical Technologies: Deltaquad](../../assets/airframes/vtol/vertical_technologies_deltaquad/hero_small.png)

- Additional weight from separate hover/forward flight propulsion systems
- Easiest to control due to dedicated hover/forward flight actuators
- Can hover
- Fuel engines can be used for forward flight propulsion

:::

::: tab Tailsitter

Rotors permanently in fixed-wing position.
Takes off and lands on tail. Whole vehicle tilts forward to enter forward flight.

![wingtraone](../../assets/airframes/vtol/wingtraone/hero.jpg)

- Simple and robust
- Minimal set of actuators
- Can be hard to control, particularly in wind
- Tradeoff between efficiency in hover and forward flight, as same actuators are used

:::

::: tab Tiltrotor

Rotors swivel 90 degrees to transition from multicopter to forward flight orientation.
Takes off and lands on belly.

![Eflight Confvergence](../../assets/airframes/vtol/eflite_convergence_pixfalcon/hero.jpg)

- Additional actuators for motor tilts
- Mechanically complex tilting mechanism
- Easier to control in hover than tailsitters due to more control authority

:::

::::

In general, as mechanical complexity increases the vehicles are easier to fly, but the cost and weight increase.
Each type has advantages and disadvantages, and there are successful commercial ventures based on all of them.

Within each of the main "types" above, there are many possible variations—for example, the number of motors, motor geometry, flight surfaces, etc.
PX4 provides _airframe configurations_ for many of the more common vehicle setups.
The supported set is listed in [Airframes Reference > VTOL](../airframes/airframe_reference.md#vtol).

::: info

- If the vehicle setup you need is not supported you may need to [Add an Airframe](../dev_airframes/adding_a_new_frame.md) (requires some [PX4 Development](../development/development.md) expertise).
- The VTOL codebase is the same codebase as for all other airframes and just adds additional control logic, in particular for transitions.

:::

## Flying and Flight Modes

A VTOL aircraft can fly as either a multicopter or as fixed-wing vehicle.
Multicopter mode is mainly used for take off and landing while the fixed-wing mode is used for efficient travel and/or mission execution.

The flight modes for VTOL vehicles are the same as for [multicopter](../flight_modes_mc/index.md) when flying in MC mode and [fixed-wing](../flight_modes_fw/index.md) when flying in FW mode.

The transition between modes is initiated either by the pilot using an RC switch or automatically by PX4 when needed in missions or other auto modes.

### Aborting a Transition

A transition can be aborted by requesting the opposite mode while it is in progress, for example with the [transition switch](../config/flight_mode.md#what-flight-modes-and-switches-should-i-set) or a [MAV_CMD_DO_VTOL_TRANSITION](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_VTOL_TRANSITION) command.
All VTOL types handle this in the same way, apart from the tiltrotor and tailsitter cases below.

Requesting multicopter mode during a front transition (from multicopter to fixed-wing) switches the vehicle to multicopter mode immediately, without a [back-transition](../config_vtol/vtol_back_transition_tuning.md).
Switching to [Return mode](../flight_modes/return.md) during a front transition aborts it in the same way.

Requesting fixed-wing mode during a back-transition (from fixed-wing to multicopter) starts a new front transition.
The vehicle switches to fixed-wing mode once this front transition completes, which takes at least [VT_TRANS_MIN_TM](../advanced_config/parameter_reference.md#VT_TRANS_MIN_TM) ([VT_F_TR_OL_TM](../advanced_config/parameter_reference.md#VT_F_TR_OL_TM) without airspeed feedback).
In Takeoff, Land, Return, Orbit and Follow Target modes a fixed-wing `MAV_CMD_DO_VTOL_TRANSITION` command is rejected.
A [tiltrotor](../frames_vtol/tiltrotor.md) whose rotors are still tilted at least as far forward as [VT_TILT_TRANS](../advanced_config/parameter_reference.md#VT_TILT_TRANS) switches straight back to fixed-wing mode instead.

A [tailsitter](../frames_vtol/tailsitter.md) completes the new front transition immediately if its nose is still within 30 degrees of level and its airspeed is at or above the transition airspeed ([VT_ARSP_TRANS](../advanced_config/parameter_reference.md#VT_ARSP_TRANS)).
Without airspeed feedback, the nose angle is the only condition.

A [quad-chute](../config/safety.md#quad-chute-failsafe) switches the vehicle to multicopter mode immediately, from fixed-wing flight or from either transition.
This also applies if quad-chute is triggered for a multicopter `MAV_CMD_DO_VTOL_TRANSITION` command with `param2` set to 1.

## Assembly

::: info
For information about commercial and kit VTOL vehicles see: [Complete Vehicles](../complete_vehicles/index.md)
:::

PX4 controlled vehicles generally share the same core components: a flight controller connected to a power system, GPS, external compass (highly recommended), radio control system (optional) and/or telemetry radio system (optional), and airspeed sensor (highly recommended for VTOL vehicles).

The flight controller outputs are connected to the vehicle motor ESCs and/or flight control servos and actuators, which are separately powered.

The mapping between flight controller outputs and specific controls/motors depends on the vehicle frame used, and is specified in the [Airframes Reference > VTOL](../airframes/airframe_reference.md#vtol).

Assembly information is covered in several sections:

- [Basic Assembly](../assembly/index.md) contains topics shows the setup of core components for a number of popular [flight controllers](../flight_controller/index.md).
  Flight controllers for which we do not have guides are usually set up in much the same way (and almost always include similar setup guides).
- [Peripherals](../peripherals/index.md) contains information about other peripherals, including [Airspeed Sensors](../sensor/airspeed.md).
- [Airframes Reference > VTOL](../airframes/airframe_reference.md#vtol) explains which flight controller outputs must be connected to different flight controls for each airframe configuration:
  - Select the configuration for your vehicle if one exists, as this will have been pre-tuned well enough to fly (may only require fine tuning).
  - Otherwise select a "Generic Airframe" that matches your vehicle.

In addition, build logs showing how others have set up different types of vehicles are provided as sub topics.
For example see [FunCub QuadPlane](../frames_vtol/vtol_quadplane_fun_cub_vtol_pixhawk.md).

## Configuration

VTOL configuration is covered in a number of sections:

- [Basic Configuration](../config/index.md) - Configuration that is common to all vehicle types (sensors, safety systems, batteries etc).
- [VTOL Specific Configuration](../config_vtol/index.md)
- [Peripheral Hardware](../peripherals/index.md) - Configuration for optional hardware and sensors.
- [Advanced Configuration](../advanced_config/index.md): Additional configuration covering factory tuning and advanced and optional configuration.

## Videos

### Educational

VTOL Control & Airspeed Fault Detection (PX4 Developer Summit 2019)

<lite-youtube videoid="37BIBAzD6fE" title="VTOL control and airspeed fault detection"/>

<!-- 20190704 -->

### Tailsitter {#tailsitter_video}

[UAV Works VALAQ Patrol Tailsitter](https://www.valaqpatrol.com/valaq_patrol_technical_data/)

<lite-youtube videoid="pWt6uoqpPIw" title="UAV Works VALAQ"/>

[TBS Caipiroshka](../frames_vtol/vtol_tailsitter_caipiroshka_pixracer.md)

<lite-youtube videoid="acG0aTuf3f8" title="PX4 VTOL - Call for Testpilots"/>

### Tiltrotor {#tiltrotor_video}

[Convergence Tiltrotor](../frames_vtol/vtol_tiltrotor_eflite_convergence_pixfalcon.md)

<lite-youtube videoid="E61P2f2WPNU" title="E-flite Convergence Autonomous Mission Flight"/>

### QuadPlane VTOL

[FunCub QuadPlane](../frames_vtol/vtol_quadplane_fun_cub_vtol_pixhawk.md)

<lite-youtube videoid="4K8yaa6A0ks" title="Fun Cub PX4 VTOL Maiden"/>

[Falcon Vertigo QuadPlane](../frames_vtol/vtol_quadplane_falcon_vertigo_hybrid_rtf_dropix.md)

<lite-youtube videoid="h7OHTigtU0s" title="PX4 Vtol test"/>

[Ranger QuadPlane](../frames_vtol/vtol_quadplane_volantex_ranger_ex_pixhawk.md)

<lite-youtube videoid="7tGXkW6d3sA" title="PX4 Autopilot - Experimental VTOL with Pixhawk and U-Blox M8N GPS"/>
