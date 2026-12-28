# Hiwonder 4-Channel Encoder Motor Module

The [Hiwonder 4-Channel Encoder Motor Driver](https://www.hiwonder.com/products/4-channel-encoder-motor-driver) is a small I2C motor controller with integrated encoder feedback for up to four brushed DC motors.
It is well suited to small wheeled rovers (differential, ackermann, or mecanum) where size, weight, and a low channel count make a full-size ESC overkill.

PX4 supports the board via the [`hiwonder_emm`](../modules/modules_driver#hiwonder-emm) I2C driver.

## Функції

- Four independent motor outputs with closed-loop speed control from on-board encoders.
- I2C interface (default address `0x34`, 400 kHz).
- Battery voltage telemetry of the supply rail powering the motor outputs.
- Wheel odometry from the encoder totals, published as `wheel_encoders`.
- Selectable motor types (TT, N20, JGB37-520, or open-loop "no encoder") via [HWNDR_EMM_MTYPE](../advanced_config/parameter_reference.md#HWNDR_EMM_MTYPE).

## Де купити

- [Hiwonder — 4-Channel Encoder Motor Driver product page](https://www.hiwonder.com/products/4-channel-encoder-motor-driver)

## Налаштування програмного забезпечення

### Підключення

Connect the four motors (with their encoder leads) to channels `M1`–`M4` on the EMM and supply the motor driver from a battery suitable for the motors used.
Wire the EMM's I2C bus (`SDA`, `SCL`, `GND`) to any external I2C port on the flight controller (for example `I2C A` on Pixhawk 4).
On startup the driver probes all external I2C buses of the board at address `0x34` (fixed on the board) and uses the first one on which the EMM responds.
To pin a specific bus, start the driver manually with `hiwonder_emm start -b <bus>`.

:::info
The driver auto-detects the four channels; select the connected motor type with [HWNDR_EMM_MTYPE](../advanced_config/parameter_reference.md#HWNDR_EMM_MTYPE) (default `JGB37-520`).
:::

## Збірка прошивки

To use the EMM, the `hiwonder_emm` driver must be compiled into the firmware and started on boot.

1. Add the following line to the `rover.px4board` file of your board (for Skynode S this would be in [boards/auterion/fmu-v6s/rover.px4board](https://github.com/PX4/PX4-Autopilot/blob/main/boards/auterion/fmu-v6s/rover.px4board)) so the driver is compiled in:

   ```txt
   CONFIG_DRIVERS_HIWONDER_EMM=y
   ```

2. Make sure the driver is started on boot when the [HIWONDER_EMM_EN](../advanced_config/parameter_reference.md#HIWONDER_EMM_EN) parameter is `1`.

   For rover airframes (ackermann, differential, mecanum) this is already done by the shared rover startup script [`rc.rover`](https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d/rc.rover), which contains:

   ```sh
   if param compare HIWONDER_EMM_EN 1
   then
      hiwonder_emm start
   fi
   ```

   For other airframes that should use the EMM, add the same block to your board's `rc.board_sensors` file (for Skynode S this would be in [boards/auterion/fmu-v6s/init/rc.board_sensors](https://github.com/PX4/PX4-Autopilot/blob/main/boards/auterion/fmu-v6s/init/rc.board_sensors)).

3. Build and flash the firmware for your board.

:::info
Many flight controllers already enable `CONFIG_DRIVERS_HIWONDER_EMM=y` in their `rover.px4board` configuration, so the default rover build is sufficient and step 1 is not required.
:::

## Налаштування польотного контролера

### Enable the Driver

Set the [HIWONDER_EMM_EN](../advanced_config/parameter_reference.md#HIWONDER_EMM_EN) parameter to `1` and reboot.
On the next boot the driver is started by the startup script (see [Building the Firmware](#building-the-firmware)).

### Actuator Allocation

The driver exposes a four-channel output group with the `EMM` parameter prefix.
In [Actuator Configuration](../config/actuators.md), assign the rover wheel outputs (e.g. `Motor 1`, `Motor 2`, …) to channels `EMM 1`–`EMM 4` matching how the motors are wired to the EMM.

The output range is fixed in firmware to `0..255` (the EMM's protocol range, internally mapped to a signed `[-128, 127]` speed command — `128` is stop, values below are reverse, values above are forward).
`EMM_DIS{i}` (disarmed) and `EMM_FAIL{i}` (failsafe) per-channel parameters are user-tunable in the standard range.

### Motor Type and Encoder Polarity

Set [HWNDR_EMM_MTYPE](../advanced_config/parameter_reference.md#HWNDR_EMM_MTYPE) to the motor model connected to the EMM (`TT`, `N20`, `JGB37-520`, or `Without encoder`).
The EMM uses it to select the encoder resolution and closed-loop tuning for the motor.

If the motors run at full speed or stall in Velocity mode, the encoders count in the opposite direction of the motors; enable [HWNDR_EMM_ENCPOL](../advanced_config/parameter_reference.md#HWNDR_EMM_ENCPOL) to invert the encoder polarity.

Both parameters are applied when the vehicle is disarmed; no reboot is required.

### Control Mode

[HWNDR_EMM_OPMODE](../advanced_config/parameter_reference.md#HWNDR_EMM_OPMODE) selects how the EMM drives the motors:

- `0` — Velocity (default): closed-loop speed control using the encoder feedback.
- `1` — Effort: open-loop PWM duty cycle. The `0..255` output range is scaled to the EMM's `[-100, 100]` duty range.

Use Effort for motors without encoders, and for motors the EMM's speed controller cannot hold at low speed.
This is typical for high-speed, low-gear-ratio motors (e.g. the JGB37-520 12 V 1590 RPM at about 6.3:1): at low commanded speeds the closed loop shakes the motor instead of turning it smoothly.
Effort applies a constant duty cycle instead, so the speed is no longer regulated against load, and PX4's rover speed control closes the loop.

### Wheel Odometry

The driver reads the encoder totals of all four channels at 10 Hz and publishes them as [`wheel_encoders`](../msg_docs/WheelEncoders.md) (streamed to MAVLink as `WHEEL_DISTANCE` and logged).
Channels without an assigned output function are reported with `counts_per_rev = 0`.

To convert counts into wheel rotation, the driver needs the motor's gearbox ratio and encoder resolution:

- [HWNDR_EMM_GEAR](../advanced_config/parameter_reference.md#HWNDR_EMM_GEAR) — motor shaft revolutions per wheel revolution, printed on the motor label.
  The JGB37-520 is sold with the same motor and encoder in many ratios (e.g. 12 V 110 RPM is 90:1, 12 V 1590 RPM is about 6.3:1); the EMM motor type stays `JGB37-520` for all of them.
- [HWNDR_EMM_CPR](../advanced_config/parameter_reference.md#HWNDR_EMM_CPR) — encoder counts per motor shaft revolution, i.e. four times the encoder's pulses per revolution (`44` for the 11-pulse JGB37-520 encoder).

Counts per wheel revolution is `HWNDR_EMM_GEAR × HWNDR_EMM_CPR` (`3960` with the defaults). To verify, rotate a wheel ten turns by hand and compare the change in `encoder_counts` shown by `hiwonder_emm status`.

:::info
The encoder counts follow the physical motor direction. If a channel is reversed with `EMM_REV`, its counts run opposite to the commanded direction; prefer swapping the motor leads instead.
:::

## Підтримувані транспортні засоби

The EMM is used on the reference Hiwonder rover frames:

- `50002` — Hiwonder differential rover
- `51003` — Hiwonder ackermann rover
- `52001` — Hiwonder mecanum rover

See [Rovers](../frames_rover/index.md) for vehicle-side configuration.

## Подальша інформація

- Driver source: [`src/drivers/hiwonder_emm`](https://github.com/PX4/PX4-Autopilot/tree/main/src/drivers/hiwonder_emm)
- [Actuator Configuration](../config/actuators.md)
- [Марсохід](../frames_rover/index.md)
