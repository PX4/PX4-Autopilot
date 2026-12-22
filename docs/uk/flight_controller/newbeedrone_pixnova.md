---
outline: [ 2, 3 ]
aside: right
---

# NewBeeDrone PixNova

<Badge type="tip" text="main (PX4 v2.0)" />

:::warning
PX4 не розробляє цей (або будь-який інший) автопілот.
Contact the [manufacturer](https://newbeedrone.com/) for hardware support or compliance issues.
:::

The NewBeeDrone PixNova is a flight controller based on the [FMUv6X](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-012%20Pixhawk%20Autopilot%20v6X%20Standard.pdf) standard.
It uses an STM32H753 main processor, a separate STM32F103 I/O processor, three IMUs, and a 100Mbps Ethernet port.

The PixNova V6X Standard Kit includes the PixNova V6X FMU module and the PixNova I/O baseboard.
The module uses the 100-pin and 50-pin Pixhawk Autopilot Bus connectors and is designed for use with compatible FMUv6X baseboards.
The I/O baseboard provides connectors for peripherals such as GPS receivers, telemetry radios, and actuators.

This guide covers the Standard Kit with the PixNova I/O baseboard.
Rev B is the only production revision and ships with PX4 firmware installed.
On Rev B, `ver hw` in the [PX4 System Console](../debug/system_console.md) reports `HW FMUM ID: 0x001`.

![NewBeeDrone PixNova flight controller](../../assets/flight_controller/newbeedrone_pixnova/pixnova_product.jpg)

:::info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** [STM32H753IIK6](https://www.st.com/en/microcontrollers-microprocessors/stm32h753ii.html) (32-bit Arm Cortex-M7, 480MHz, 2MB flash, 1MB RAM)
- **IO processor:** STM32F103 (32-bit Arm Cortex-M3), running [PX4IO](../hardware/reference_design.md#main-io-function-breakdown) v2

### Sensors {#sensors}

- **IMU:** 3x [TDK InvenSense ICM-45686](https://www.invensense.tdk.com/en-us/products/6-axis/icm-45686) IMUs.
  One is on the FMU board (SPI1) and two are on the IMU board (SPI2 and SPI3).
- **Barometer:** [TDK InvenSense ICP-20100](https://www.invensense.tdk.com/en-us/products/smartindustrial/icp-20100) (FMU board, I2C2, address `0x63`), [Bosch BMP388](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp388-ds001.pdf) (I2C4, IMU board).
  The onboard ICP-20100 shares I2C2 with the `GPS2` and `POWER2` connectors.
- **Magnetometer:** [Bosch BMM150](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmm150-ds001.pdf) (I2C4, IMU board)
- **Heater:** The heater warms only the SPI2 and SPI3 IMUs.
  It is off by default.
  To enable it, set [SENS_EN_THERMAL](../advanced_config/parameter_reference.md#SENS_EN_THERMAL) to `1` and restart the flight controller.

### Interfaces {#interfaces}

- **PWM outputs:** 8 FMU outputs, plus 8 IO outputs (see [PWM Outputs](#pwm_outputs))
- **Serial ports:** 7 (`GPS1`, `GPS2`, `TELEM1`, `TELEM2`, `TELEM3`, `I2C3&UART4`, Debug Console), plus the internal PX4IO link. `TELEM1`, `TELEM2` and `TELEM3` have RTS/CTS flow control.
- **I2C buses:** I2C1, I2C2 and I2C3 are available on external connectors.
  I2C4 is internal.
- **SPI buses:** 5, of which SPI6 is external with 2 chip selects and 2 data-ready lines
- **CAN buses:** 2
- **Ethernet:** 100Mbps
- **USB:** Yes (USB Type-C port and GH `USB` extension connector)
- **RC input:** Yes (`PPM RC`, and `DSM/SBUS` with an RSSI input)
- **SBUS output:** `SBUS OUT`
- **Analogue and digital I/O:** `AD&IO`, including ADC inputs labelled 3.3V and 6.6V
- **Debug ports:** FMU and IO (`FMU-Debug`, `IO-Debug`)
- **Parameter storage:** FRAM (FM25V02A) on SPI5
- **SD card:** MicroSD slot, for [flight logging](../dev_log/logging.md)
- **Buttons:** [BOOT button](#boot-button) for firmware programming

### Electrical Data {#electrical_data}

- **Input voltage:** 5.1V to 5.4V recommended at `POWER1` and `POWER2`, or 5V nominal via USB
- **Current draw:** 505mA at 5.2V (309mA main system, 196mA heater)
- **Power monitoring:** 2 digital power inputs; an INA226, INA228 or INA238 is detected automatically
- **Servo rail:** requires a separate actuator supply (see [Voltage Ratings](#voltage_ratings))
- **Protection:** ESD protection on the external interfaces, with overvoltage and undervoltage protection on the baseboard

### Mechanical Data {#mechanical_data}

- **Dimensions:** 87.70 x 51.30 x 28.91mm
- **Weight:** 112g
- **Mounting hole spacing:** 26.5 x 26.5mm (inner), 36.7 x 44.0mm (outer)
- **Operating temperature:** -20°C to +85°C

![NewBeeDrone PixNova dimensions and mounting-hole spacing](../../assets/flight_controller/newbeedrone_pixnova/pixnova_dimensions.jpg)

## Where to Buy {#store}

The PixNova V6X Standard Kit and the standalone PixNova V6X module will be available from [NewBeeDrone](https://newbeedrone.com/).

## Pinouts {#pinouts}

The numbered connectors in the diagram correspond to the table below.

![NewBeeDrone PixNova connector layout and pin assignments](../../assets/flight_controller/newbeedrone_pixnova/pixnova_pinout.jpg)

| No. | З’єднання    | Connector Type        | Функція                                                                            |
| --- | ------------ | --------------------- | ---------------------------------------------------------------------------------- |
| 01  | `I2C3`       | 4-pin JST GH          | External compass, optical flow, or range sensor; 5V, SCL3, SDA3, and GND           |
| 02  | `TELEM1`     | 6-pin JST GH          | Primary telemetry port on UART7, with RTS/CTS flow control                         |
| 03  | `TELEM2`     | 6-pin JST GH          | Secondary telemetry or companion computer port on UART5, with RTS/CTS flow control |
| 04  | `TELEM3`     | 6-pin JST GH          | Additional telemetry port on USART2, with RTS/CTS flow control                     |
| 05  | `I2C3&UART4` | 7-pin JST GH          | Shared connector exposing I2C3 and UART4 for external sensors or a serial receiver |
| 06  | `GPS2`       | 6-pin JST GH          | Secondary GPS port with UART8 and I2C2                                             |
| 07  | `GPS1`       | 10-pin JST GH         | Primary GPS port with USART1, I2C1, safety switch, and buzzer signals              |
| 08  | `FMU-Debug`  | 10-pin JST SH         | FMU SWD debug interface and USART3 serial console                                  |
| 09  | `IO-Debug`   | 10-pin JST SH         | I/O processor SWD debug interface                                                  |
| 10  | `ETH`        | 4-pin JST GH          | Ethernet interface with TX+/TX− and RX+/RX− pairs                                  |
| 11  | `PPM RC`     | 3-pin JST GH          | PPM receiver input to PX4IO                                                        |
| 12  | `AD&IO`      | 8-pin JST GH          | Analogue and digital I/O, including ADC inputs labelled 3.3V and 6.6V              |
| 13  | `USB`        | 4-pin JST GH          | USB extension connector                                                            |
| 14  | `SPI6`       | 11-pin JST GH         | External SPI connection for sensors or other peripherals                           |
| 15  | `SBUS OUT`   | 3-pin JST GH          | SBUS output connection                                                             |
| 16  | `DSM/SBUS`   | 5-pin JST GH          | DSM/Spektrum or SBUS receiver input, with RSSI input                               |
| 17  | `CAN2`       | 4-pin JST GH          | Second DroneCAN/UAVCAN bus                                                         |
| 18  | `CAN1`       | 4-pin JST GH          | First DroneCAN/UAVCAN bus                                                          |
| 19  | `POWER1`     | 6-pin Molex CLIK-Mate | Primary power module input                                                         |
| 20  | `POWER2`     | 6-pin Molex CLIK-Mate | Backup power module input                                                          |

The board also has the following unnumbered interfaces.

- `FMU` and `IO` PWM headers with eight outputs each.
- USB Type-C port for firmware installation and configuration.
- microSD card slot for flight logs.

## Block Diagram {#block_diagram}

![NewBeeDrone PixNova hardware block diagram](../../assets/flight_controller/newbeedrone_pixnova/pixnova_block_diagram.svg)

## LEDs and Buttons

### Індикатори статусу LEDs

| Позначка | Indication                                                                                     |
| -------- | ---------------------------------------------------------------------------------------------- |
| IO       | Blinks while the I/O firmware is running.                                                      |
| AMBER    | Solid if the I/O processor fails to initialize. Blinks when it receives no input from the FMU. |
| PWR      | Lights when the flight controller is powered.                                                  |
| LINK     | Indicates an established Ethernet link.                                                        |

### BOOT Button

Before powering the flight controller, use a small tool to press and hold the recessed **BOOT** button.
Connect USB or apply power while holding the button.
Release the button 2 seconds after power is applied to enter firmware programming mode.

## Power {#power}

The PixNova has two power module inputs, `POWER1` and `POWER2`.
The board automatically selects the available power source in the order `POWER1` > `POWER2` > USB.

On Rev B, the baseboard ID resistors (R43 and R44) are unpopulated.
PX4 reads this as baseboard ID `0x000` and enables `CAN2` and `POWER2` monitoring without a programmed EEPROM ID.
Run `ver hw` in the [PX4 System Console](../debug/system_console.md) to check the detected `HW BASE ID` and `HW FMUM ID`.

Battery monitoring is digital: both `POWER1` and `POWER2` expose I2C data (`SDA`) and clock (`SCL`) pins for digital power module telemetry.
PX4 detects an INA226, INA228 or INA238 power monitor automatically.
To use a specific monitor instead, set [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226), [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) or [SENS_EN_INA238](../advanced_config/parameter_reference.md#SENS_EN_INA238) to 1.
See [Battery and Power Module Setup](../config/battery.md) for configuration.

`TELEM1` and `GPS2` share a 1.5A peripheral current limit.
The remaining expansion interfaces share a separate 1.5A current limit.

:::info
The PWM output ports are not powered by the `POWER1` and `POWER2` ports.
The output rail must be [separately powered](../peripherals/pwm_escs_and_servo.md) if it needs to power servos or other hardware.
Apply the actuator supply voltage only to the PWM/servo rail power pins.
:::

## Voltage Ratings {#voltage_ratings}

| Вхід                 | Recommended Supply          | Absolute Maximum |
| -------------------- | --------------------------- | ---------------- |
| `POWER1` / `POWER2`  | 5.1V to 5.4V                | 5.85V            |
| USB                  | 4.75V to 5.25V (5V nominal) | 5.25V            |
| PWM/servo power rail | 0V to 36V                   | 36V              |

The baseboard switches away from a power module input below 3.81V or above 5.85V.

The PWM/servo rail rating applies to the baseboard.
Choose a separate supply within the voltage ratings of all servos and other devices connected to the rail.

The 100kΩ/10kΩ resistive divider has a 0V to 36V sensing range on the PWM/servo rail.
The standard PX4IO v2 firmware scales the ADC reading to a full-scale value of about 9.9V, so its telemetry cannot be used to verify the actual rail voltage on this board.

## PWM Outputs {#pwm_outputs}

The baseboard provides 16 PWM outputs, split into 8 FMU outputs and 8 I/O outputs.
The I/O outputs (`IO` 1-8) are labelled `MAIN` in the actuator configuration, and the FMU outputs (`FMU` 1-8) are labelled `AUX`.
Configure the output functions using [Actuator Configuration](../config/actuators.md).

FMU outputs 1-6 support [DShot](../peripherals/dshot.md) and [Bidirectional DShot](../peripherals/dshot.md#bidirectional-dshot-telemetry).
FMU outputs 7-8 and the I/O outputs do not support DShot.

The 8 FMU outputs are in 3 groups:

- Outputs 1-4 in group1 (Timer5)
- Outputs 5-6 in group2 (Timer4)
- Outputs 7-8 in group3 (Timer12)

All outputs within the same group must use the same output protocol and rate.

A ninth timer channel, `CAP1` (Timer1) on the `AD&IO` connector, is intended for camera capture, and appears in the actuator configuration as `PWM Capture 1`.
It can also be used as a ninth PWM or OneShot output, but not DShot (see [Camera Capture Configuration](../camera/fc_connected_camera.md#camera-capture-configuration)).

## Ethernet {#ethernet}

The `ETH` connector provides a 100Mbps Ethernet interface using two differential pairs, for communicating with companion computers using MAVLink and applications such as MAVROS.
Use [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md) to configure a connection to a companion computer or ground station.

The PixNova PX4 board configuration enables MAVLink over Ethernet by default, on UDP port 14550.
External devices can also connect through the telemetry, GPS, I2C, SPI, and CAN ports.
See [Companion Computers](../companion_computer/index.md) for companion computer integration.

## SD Card (Optional) {#sd_card}

The microSD card slot is on the side of the FMU module above the `PPM RC` and `AD&IO` connectors (see [Pinouts](#pinouts)).
It is used for [flight logging](../dev_log/logging.md).
Parameters are stored in FRAM, so the card isn't needed to save them.
For information about choosing and using an SD card see [SD Cards (Removable Memory)](../getting_started/px4_basic_concepts.md#sd-cards-removable-memory).

## Serial Port Mapping {#serial_port_mapping}

The mapping below follows the PixNova PX4 board configuration.
See [Serial Port Configuration](../peripherals/serial_configuration.md) to assign a peripheral to an available port.

| UART   | Пристрій     | Порт                        | Flow Control |
| ------ | ------------ | --------------------------- | ------------ |
| USART1 | `/dev/ttyS0` | `GPS1`                      |              |
| USART2 | `/dev/ttyS1` | `TELEM3`                    | Так          |
| USART3 | `/dev/ttyS2` | Debug Console (`FMU-Debug`) |              |
| UART4  | `/dev/ttyS3` | `I2C3&UART4`                |              |
| UART5  | `/dev/ttyS4` | `TELEM2`                    | Так          |
| USART6 | `/dev/ttyS5` | PX4IO (internal)            |              |
| UART7  | `/dev/ttyS6` | `TELEM1`                    | Так          |
| UART8  | `/dev/ttyS7` | `GPS2`                      |              |

USART6 connects the FMU to the I/O processor and is not an external peripheral UART.

:::info
The PixNova bootloader enables only UART5 (`TELEM2`), so when flashing firmware over UART with [`px4_uploader.py`](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/px4_uploader.py) you must connect to the `TELEM2` port.
:::

## Assembly {#assembly}

1. [Mount and orient the flight controller](../assembly/mount_and_orient_controller.md) on the vehicle.
2. Connect a suitable power module to `POWER1`, and connect an optional backup power module to `POWER2`.
3. Connect the GPS, receiver, telemetry equipment, and actuators using the [pinout diagram](#pinouts).
4. [Install PX4 firmware](../config/firmware.md) using _QGroundControl_.
5. Complete the [basic configuration](../config/index.md), including airframe selection, sensor calibration, radio setup, and actuator configuration.

### Radio Control {#radio_control}

A remote control (RC) radio system is required if you want to manually control your vehicle (PX4 does not require a radio system for autonomous flight modes).
You will need to [select a compatible transmitter/receiver](../getting_started/rc_transmitter_receiver.md) and then bind them so that they communicate.

- `DSM/SBUS`: connect a DSM/Spektrum or SBUS receiver.
  This port goes to the PX4IO, which detects the [protocols it supports](../modules/modules_driver.md#px4io) automatically.
  A DSM receiver takes its 3.3V supply from the `SPEKTRUM_3.3V` pin.
  The port also has an RSSI input.
- `PPM RC`: connect a PPM receiver to this PX4IO input.
- CRSF receivers, including compatible ExpressLRS receivers, and GHST receivers can't be decoded by the PX4IO.
  Connect them to a spare FMU serial port, such as `I2C3&UART4`, and set [RC_CRSF_PRT_CFG](../advanced_config/parameter_reference.md#RC_CRSF_PRT_CFG) (or [RC_GHST_PRT_CFG](../advanced_config/parameter_reference.md#RC_GHST_PRT_CFG)) to that port (`EXT2` for `I2C3&UART4`).
  The default firmware includes these drivers, but none is enabled by default, and only one protocol can be enabled on a port.
  Follow [CRSF Telemetry](../telemetry/crsf_telemetry.md) for wiring.

### GPS & Compass {#gps_compass}

The PixNova has two GPS ports:

- `GPS1`: GPS (USART1), I2C1, safety switch, safety LED and buzzer.
- `GPS2`: GPS (UART8) and I2C2.

The PixNova has an onboard BMM150 magnetometer.
If the flight controller is close to motors or high-current wiring, use a GPS/compass on `GPS1` and mount it away from those sources of magnetic interference.
See [Mounting a GPS/Compass](../assembly/mount_gps_compass.md) for more information.

### Telemetry Radios (Optional) {#telemetry}

The PixNova has three [telemetry](../telemetry/index.md) ports, `TELEM1`, `TELEM2` and `TELEM3`, each with RTS/CTS flow control.
A telemetry radio connected to `TELEM1` needs no further configuration.

### CAN {#can}

The PixNova has two CAN ports, `CAN1` and `CAN2`.
They can be used for [DroneCAN](../dronecan/index.md) peripherals, including ESCs that report RPM, voltage, and current.

DroneCAN is not enabled by default: set [UAVCAN_ENABLE](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) to enable it.

### OSD {#osd}

The default firmware includes [MSP OSD](../peripherals/osd.md#msp-osd), for a digital video transmitter connected to a spare serial port.
Set [MSP_OSD_CONFIG](../advanced_config/parameter_reference.md#MSP_OSD_CONFIG) to that port to enable it.

## Building Firmware {#building_firmware}

:::tip
Most users will not need to build this firmware (from PX4 v2.0).
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target from source:

```sh
make newbeedrone_pixnova_default
```

:::info Installing a Local Build
You can install the resulting `.px4` file using the [custom firmware option](../config/firmware.md#custom) in _QGroundControl_.
:::

## Debug Port {#debug_port}

The `FMU-Debug` connector exposes the [SWD interface](../debug/swd_debug.md) and the [PX4 System Console](../debug/system_console.md) on USART3.
It is a 10-pin JST SH connector with the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) pinout.
The PX4 console is configured for 57600 baud.
The separate `IO-Debug` connector exposes SWD for the I/O processor.

Refer to the pinout diagram for the debug connector signal order.

## Further Information {#further_information}

- [NewBeeDrone](https://newbeedrone.com/) — manufacturer and hardware support.
- [Basic Configuration](../config/index.md).
- [Flight Controller Orientation](../config/flight_controller_orientation.md).
- [Flight Logging](../dev_log/logging.md).
- [Pixhawk Autopilot FMUv6X Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-012%20Pixhawk%20Autopilot%20v6X%20Standard.pdf).
