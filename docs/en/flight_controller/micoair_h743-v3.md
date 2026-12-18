# MicoAir743v3

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://micoair.com/) for hardware support or compliance issues.
:::

The [MicoAir743v3](https://micoair.com/en/products/micoair743v3) is an STM32H743VIT6 flight controller manufactured by [MicoAir Tech](https://micoair.com/), with two IMUs, ten PX4 motor or servo outputs, CAN, and onboard Bluetooth telemetry.

![Top and bottom of the MicoAir743v3, showing the connectors, microSD slot and USB-C port](../../assets/flight_controller/micoair_h743-v3/board.webp)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** [STM32H743VIT6](https://www.st.com/en/microcontrollers-microprocessors/stm32h743vi.html) (Arm® Cortex®-M7, 480MHz, 2MB flash, 1MB RAM)

### Sensors {#sensors}

- **IMU:** [Bosch BMI088](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088/) (SPI2), [TDK InvenSense ICM-45686](https://www.invensense.tdk.com/en-us/products/6-axis/icm-45686) (SPI3)
- **Barometer:** Goertek SPA06 (I2C2)
- **Magnetometer:** [iSentek IST8310](https://www.isentek.com/en/products/oo-MMAw5N5) (I2C2)

### Interfaces {#interfaces}

- **PWM outputs:** 10 (`M1`–`M10`)
- **Serial ports:** 7 (`TELEM1`, `TELEM2`, `TELEM3`, `TELEM4` on the onboard Bluetooth module, `GPS1`, `RC`, and ESC telemetry on `ESC1`)
- **I2C buses:** 2 (I2C2 internal; I2C1 external, on the `GPS` and `I2C1` connectors, SCL on PB6, SDA on PB7)
- **SPI buses:** 3, all internal (SPI1 analog OSD, SPI2 and SPI3 IMUs)
- **CAN buses:** 1 (CAN1: RX on PB8, TX on PB9)
- **Bluetooth:** onboard SPP/BLE telemetry module on UART8 (`TELEM4`)
- **USB:** USB-C
- **RC input:** Yes
- **Parameter storage:** microSD card
- **SD card:** microSD slot (SDMMC2), for parameters and flight logs
- **OSD:** AT7456E analog OSD (SPI1, disabled at startup), and [MSP OSD](#osd) on `TELEM2`

### Electrical Data {#electrical_data}

- **Input voltage:** 6V to 27V on `VBAT` (2-6S LiPo), or 4.75V to 5.25V over USB-C
- **Current draw:** about 240mA at 5V over USB (1.2W), or about 1.2W from `VBAT`, without peripherals
- **Power monitoring:** 1 analog battery input: onboard voltage sensing, and a current-sensor signal from the `ESC1` connector (no onboard current sensor)
- **Power outputs:** 4.6V BEC (2A), 9V BEC (2A, switchable)

### Mechanical Data {#mechanical_data}

- **Dimensions:** 36 x 36 x 8mm
- **Weight:** 10g
- **Mounting hole spacing:** 30.5 x 30.5mm, 4mm holes
- **Operating temperature:** -20°C to +85°C

## Where to Buy {#store}

Order from [MicoAir Tech Store](https://store.micoair.com/product/micoair743v3/).

## Pinouts {#pinouts}

![Both sides of the MicoAir743v3 with connector orientation, pin order, and supply voltages for the ESCs, GPS, receiver, and video equipment](../../assets/flight_controller/micoair_h743-v3/connector_pinout.webp)

The connectors in the tables below are JST SH1.0.
The white dot beside each connector on the board marks pin 1.
Looking at each face of the board as shown in the diagram, the pin numbers increase counterclockwise around its edge.
`4V6` pins supply 4.6V, `9V` pins 9V, and `VBAT` pins carry battery voltage.

### ESC1 and ESC2

| Pin | `ESC1` | `ESC2` |
| --- | ------ | ------ |
| 1   | GND    | GND    |
| 2   | VBAT   | VBAT   |
| 3   | M1     | M5     |
| 4   | M2     | M6     |
| 5   | M3     | M7     |
| 6   | M4     | M8     |
| 7   | RX7    | M9     |
| 8   | Curr   | M10    |

`Curr` is the ESC current-sensor input, and `RX7` the ESC telemetry input.

### GPS

| Pin | Signal |
| --- | ------ |
| 1   | GND    |
| 2   | 4V6    |
| 3   | TX3    |
| 4   | RX3    |
| 5   | SCL1   |
| 6   | SDA1   |

### UART1, UART4, SBUS/CRSF, I2C1 and LED/BUZZER

| Pin | `UART1` | `UART4` | `SBUS/CRSF` | `I2C1` | `LED`/`BUZZER` |
| --- | ------- | ------- | ----------- | ------ | -------------- |
| 1   | GND     | GND     | GND         | GND    | GND            |
| 2   | 4V6     | 4V6     | 4V6         | 4V6    | 4V6            |
| 3   | TX1     | TX4     | TX6         | SCL1   | LED            |
| 4   | RX1     | RX4     | RX6         | SDA1   | Buzz-          |

### DJI-VTX, VIDEO-OUT and VIDEO-IN

| Pin | `DJI-VTX` | `VIDEO-OUT` (analog VTX) | `VIDEO-IN` (FPV camera) |
| --- | --------- | ------------------------ | ----------------------- |
| 1   | 9V        | 9V                       | 9V                      |
| 2   | GND       | GND                      | GND                     |
| 3   | TX2       | VIDEO_OUT                | VIDEO_IN                |
| 4   | RX2       | TX2                      |                         |
| 5   | GND       |                          |                         |
| 6   | RX6       |                          |                         |

### CAN and SWD

| Pin | `CAN` | `SWD` |
| --- | ----- | ----- |
| 1   | GND   | 3V3   |
| 2   | 4V6   | GND   |
| 3   | CANH  | SWDIO |
| 4   | CANL  | SWCLK |

## Block Diagram {#block_diagram}

![Block diagram of the STM32H743, its sensor and peripheral buses, and the power rails for peripherals and video equipment](../../assets/flight_controller/micoair_h743-v3/block_diagram.svg)

## Power {#power}

To power the board from a battery, connect battery positive to pin 2 (`VBAT`) and ground to pin 1 (`GND`) on either `ESC1` or `ESC2`.
These connectors are the board's only battery inputs.
The board can also run from USB-C.

| Connection | Voltage               | Use                                                                    |
| ---------- | --------------------- | ---------------------------------------------------------------------- |
| `VBAT`     | 6V to 27V (2-6S LiPo) | Main battery input                                                     |
| `4V6`      | 4.6V, up to 2A total  | Receiver, GPS, CAN and other peripherals                               |
| `9V`       | 9V, up to 2A total    | Shared supply for the `DJI-VTX`, `VIDEO-OUT` and `VIDEO-IN` connectors |

Pin 1 of the `DJI-VTX`, `VIDEO-OUT` and `VIDEO-IN` connectors supplies 9V.
Check the peripheral's input voltage and cable pin order before connecting it.
PX4 drives PE15 low at startup to enable the shared 9V rail when the flight battery is connected.

The motor outputs have no servo power pins.
Servos and other hardware on the outputs must be [separately powered](../peripherals/pwm_escs_and_servo.md).

Battery monitoring is analog.
PX4 measures battery voltage on PC0 and reads the current-sensor signal from the `ESC1` connector on PC1.
The defaults are [BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV) = `21.12` and [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V) = `40.2`.
Calibrate the current scale for the ESC or current sensor installed (see [Battery and Power Module Setup](../config/battery.md)).

Before flying, set [BAT1_N_CELLS](../advanced_config/parameter_reference.md#BAT1_N_CELLS) to the number of cells in series in your battery pack and check the [battery failsafe settings](../config/safety.md#battery-failsafes).
PX4 will not arm if the battery cell count is unknown.

## Voltage Ratings {#voltage_ratings}

- `VBAT` operating range: 6V to 27V (2-6S LiPo)
- USB-C operating range: 4.75V to 5.25V

## PWM Outputs {#pwm_outputs}

PX4 exposes `M1`–`M10` in the following timer groups.
All outputs within the same group must use the same output protocol and rate.

| Outputs (connector)             | MCU pins in output order | Timer | Output protocols |
| ------------------------------- | ------------------------ | ----- | ---------------- |
| `M1`, `M2`, `M3`, `M4` (`ESC1`) | PE14, PE13, PE11, PE9    | TIM1  | PWM, DShot       |
| `M5`, `M6` (`ESC2`)             | PB1, PB0                 | TIM3  | PWM, DShot       |
| `M7`, `M8` (`ESC2`)             | PD12, PD13               | TIM4  | PWM, DShot       |
| `M9`, `M10` (`ESC2`)            | PE5, PE6                 | TIM15 | PWM              |

[DShot](../peripherals/dshot.md) and [bidirectional DShot](../peripherals/dshot.md#bidirectional-dshot-telemetry) are supported on `M1`–`M8`.
All outputs default to PWM at 400Hz ([PWM_MAIN_TIM0](../advanced_config/parameter_reference.md#PWM_MAIN_TIM0) to `PWM_MAIN_TIM3` = `400`).

Pin 3 (`LED`) of the `LED`/`BUZZER` connector is PD14.
PX4 reserves this pin as a GPIO, so it can't be used as an 11th PWM output.
Assign motor and servo functions on the [Actuators](../config/actuators.md) page of _QGroundControl_.

## SD Card {#sd_card}

The board has a microSD card slot on the top side.
Parameters are stored on the card, so they can't be saved without one.
Install a microSD card before setup.
For information about choosing and using an SD card see [SD Cards (Removable Memory)](../getting_started/px4_basic_concepts.md#sd-cards-removable-memory).

## Serial Port Mapping {#serial_port_mapping}

The TX and RX pins in the table are named from the flight controller's perspective.
The PX4 port names are the ones used when [configuring serial peripherals](../peripherals/serial_configuration.md).

| UART   | Device       | Port            | Connector                             | MCU TX / RX |
| ------ | ------------ | --------------- | ------------------------------------- | ----------- |
| USART1 | `/dev/ttyS0` | `TELEM1`        | `UART1`                               | PA9 / PA10  |
| USART2 | `/dev/ttyS1` | `TELEM2`        | `DJI-VTX` (`TX2` also on `VIDEO-OUT`) | PA2 / PA3   |
| USART3 | `/dev/ttyS2` | `GPS1`          | `GPS`                                 | PD8 / PD9   |
| UART4  | `/dev/ttyS3` | `TELEM3`        | `UART4`                               | PA0 / PA1   |
| USART6 | `/dev/ttyS4` | `RC`            | `SBUS/CRSF` (`RX6` also on `DJI-VTX`) | PC6 / PC7   |
| UART7  | `/dev/ttyS5` | UART 6 (`URT6`) | `ESC1` telemetry input (`RX7` only)   | — / PE7     |
| UART8  | `/dev/ttyS6` | `TELEM4`        | Onboard Bluetooth module              | PE1 / PE0   |

Serial ESC telemetry is off by default.
To use [ESC telemetry](../peripherals/dshot.md#esc-telemetry) from `ESC1`, set [DSHOT_TEL_CFG](../advanced_config/parameter_reference.md#DSHOT_TEL_CFG) to `UART 6`.

::: info
The bootloader enables USART1 (`TELEM1`, on the `UART1` connector), the only serial port `px4_uploader.py` can flash over.
:::

## Assembly {#assembly}

### Wiring Diagram {#wiring_diagram}

![Example wiring for the flight battery, ESCs, GPS, receiver, analog camera and VTX, digital air unit, and CAN peripheral](../../assets/flight_controller/micoair_h743-v3/wiring_example.webp)

### Radio Control {#radio_control}

A remote control (RC) radio system is required if you want to manually control your vehicle (PX4 does not require a radio system for autonomous flight modes).
You will need to [select a compatible transmitter/receiver](../getting_started/rc_transmitter_receiver.md) and then bind them so that they communicate.

Connect the receiver to the 4-pin `SBUS/CRSF` connector, which goes to the FMU (USART6, PX4 port `RC`).
For a [CRSF/ELRS](../telemetry/crsf_telemetry.md) receiver, connect receiver TX to `RX6` and receiver RX to `TX6`.
The `SBUS/CRSF` and `DJI-VTX` connectors share `RX6`, so connect only one receiver signal to that pin.

- No RC protocol is enabled by default.
  Set the parameter for your receiver's protocol to `Radio Controller`, then reboot: [RC_CRSF_PRT_CFG](../advanced_config/parameter_reference.md#RC_CRSF_PRT_CFG) for [CRSF](../telemetry/crsf_telemetry.md) and ELRS, [RC_SBUS_PRT_CFG](../advanced_config/parameter_reference.md#RC_SBUS_PRT_CFG) for S.BUS, [RC_DSM_PRT_CFG](../advanced_config/parameter_reference.md#RC_DSM_PRT_CFG) for DSM, or [RC_GHST_PRT_CFG](../advanced_config/parameter_reference.md#RC_GHST_PRT_CFG) for GHST.
  Only one protocol can be active on a port.
- PPM receivers are not supported, so PWM receivers can't be connected through a PPM encoder either.
- DSM receivers can't be bound from _QGroundControl_ on this board: bind them before connecting.

### GPS & Compass {#gps_compass}

The 6-pin `GPS` connector carries GPS (USART3, `GPS1`) and I2C1 for the compass in a GPS module.
It has no safety switch, buzzer or LED signals.
I2C1 is also on the 4-pin `I2C1` connector.

The onboard IST8310 compass can provide heading.
For higher heading accuracy, or if the flight controller is close to ESCs, motors or high-current wiring, [mount an external GPS/compass](../assembly/mount_gps_compass.md) away from the power system.
[Calibrate the compass](../config/compass.md) after installing it on the vehicle.

### Telemetry Radios (Optional) {#telemetry}

The board has two [telemetry](../telemetry/index.md) connectors, `UART1` (`TELEM1`) and `UART4` (`TELEM3`).
A telemetry radio connected to `UART1` needs no further configuration.
`TELEM1` runs MAVLink at 57600 baud by default, and `TELEM3` is available for a user-configured peripheral.
The onboard Bluetooth module runs MAVLink on `TELEM4` at 115200 baud.
Bluetooth is on by default, and the blue Bluetooth power LED lights when the module is on.
To switch it on or off, power up the board normally, wait at least 3 seconds, then hold the `BOOT` button for about 2 seconds.
The module remembers its setting after power is removed.

### CAN {#can}

The 4-pin `CAN` connector provides one CAN bus (CAN1) for [DroneCAN](../dronecan/index.md) peripherals.
The board has a fixed 120Ω termination resistor between `CANH` and `CANL`.
DroneCAN is not enabled by default: set [UAVCAN_ENABLE](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) to enable it.

### OSD {#osd}

MicoAir recommends digital MSP OSD for use with PX4.
Connect the digital air unit to the `DJI-VTX` connector.
The board assigns [MSP OSD](../peripherals/osd.md#msp-osd) to `TELEM2` by default ([MSP_OSD_CONFIG](../advanced_config/parameter_reference.md#MSP_OSD_CONFIG) = `102`).
`TX2` is shared with the `VIDEO-OUT` connector, so use one serial peripheral on this port at a time.

For analog video, connect the camera to the `VIDEO-IN` connector.
The AT7456E on SPI1 feeds the `VIDEO-OUT` connector.
The firmware includes the `atxxxx` driver, but the board startup script leaves analog OSD disabled.
Setting `OSD_ATXXXX_CFG` alone does not start the driver.

## PX4 Bootloader Update {#bootloader}

Boards ordered with PX4 ship with MicoAir's PX4 v1.17.0 firmware and the matching PX4 bootloader.
Both use board ID `1299`.
You can [update these boards over USB with _QGroundControl_](../config/firmware.md).

To convert a board shipped with ArduPilot to PX4, first flash the [PX4 bootloader](https://github.com/PX4/PX4-Autopilot/raw/main/boards/micoair/h743-v3/extras/micoair_h743-v3_bootloader.bin) in DFU mode, as described in [PX4 Bootloader Flashing onto Betaflight Systems](../advanced_config/bootloader_update_from_betaflight.md).

To build the bootloader yourself instead, from the root of a PX4 checkout:

```sh
make micoair_h743-v3_bootloader
```

## Building Firmware {#building_firmware}

::: tip
Most users will not need to build this firmware (from PX4 v2.0).
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target, from the root of a PX4 checkout:

```sh
make micoair_h743-v3_default
```

On a board with a PX4-compatible bootloader, connect the USB-C port and select **Advanced settings > Custom Firmware file** in the _QGroundControl_ [firmware installer](../config/firmware.md#installing-px4-main-beta-or-custom-firmware).
Select `build/micoair_h743-v3_default/micoair_h743-v3_default.px4`.

## Debug Port {#debug_port}

The FMU [SWD interface](../debug/swd_debug.md) is on the 4-pin `SWD` connector (see [Pinouts](#pinouts)).
It is not a [Pixhawk standard debug port](../debug/swd_debug.md#pixhawk-standard-debug-ports).
The board comes with five general-purpose 4-pin JST SH1.0 cables suitable for the UART connectors.
To use one for SWD, rearrange the wires before connecting the probe.

The board has no serial [PX4 System Console](../debug/system_console.md).
Use the [MAVLink Shell](../debug/mavlink_shell.md) over USB instead.

## Peripherals {#peripherals}

- [Telemetry radios](https://micoair.com/radio_telemetry/)
- [Optical flow and range sensors](https://micoair.com/optical_range_sensor/)
- [GPS modules](https://micoair.com/gps/)
- [ESCs](https://micoair.com/esc/)

## Further Information {#further_information}

- [MicoAir743v3 user manual](https://micoair.com/en/docs/flight-controller/micoair743/micoair743v3-flight-controller): connector drawings, dimensions, and a complete MCU pin table
- [MicoAir Tech](https://micoair.com/)
