---
outline: [2, 3]
aside: right
---

# NewBeeDrone PixNova

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact [NewBeeDrone](https://newbeedrone.com/) for hardware support or compliance issues.
:::

The NewBeeDrone PixNova is a flight controller based on the FMUv6X standard.
It uses an STM32H753 main processor, a separate STM32F103 I/O processor, three temperature-controlled IMUs, and a 100 Mbps Ethernet port.
The I/O baseboard provides connectors for peripherals such as GPS receivers, telemetry radios, and actuators.

![NewBeeDrone PixNova flight controller](../../assets/flight_controller/newbeedrone_pixnova/pixnova_product.jpg)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** [STM32H753IIK6](https://www.st.com/en/microcontrollers-microprocessors/stm32h753ii.html) (32-bit Arm Cortex-M7, 480MHz, 2MB flash, 1MB RAM)
- **IO processor:** STM32F103 (32-bit Arm Cortex-M3), running [PX4IO](../hardware/reference_design.md#main-io-function-breakdown) v2

### Sensors {#sensors}

- **IMU:** 3x [TDK InvenSense ICM-45686](https://www.invensense.tdk.com/en-us/products/6-axis/icm-45686) (SPI1, SPI2, SPI3): one on the FMU board, two on the IMU board
- **Barometer:** [TDK InvenSense ICP-20100](https://www.invensense.tdk.com/en-us/products/smartindustrial/icp-20100) (I2C2, FMU board), [Bosch BMP388](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp388/) (I2C4, IMU board)
- **Magnetometer:** [Bosch BMM150](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmm150-ds001.pdf) (I2C4, IMU board)
- **Heater:** heating resistors on the IMU board, to maintain sensor temperature and reduce temperature-related drift

### Interfaces {#interfaces}

- **PWM outputs:** 8 FMU outputs, plus 8 IO outputs (see [PWM Outputs](#pwm_outputs))
- **Serial ports:** 7 (`GPS1`, `GPS2`, `TELEM1`, `TELEM2`, `TELEM3`, `I2C3 & UART4`, Debug Console), plus the internal PX4IO link. `TELEM1`, `TELEM2` and `TELEM3` have RTS/CTS flow control.
- **I2C buses:** 4 (I2C4 internal, the rest external)
- **SPI buses:** 5, of which SPI6 is external with 2 chip selects and 2 data-ready lines
- **CAN buses:** 2
- **Ethernet:** 100Mbps
- **USB:** Yes (USB Type-C port and GH `USB` extension connector)
- **RC input:** Yes (`PPM RC`, and `DSM/SBUS` with an RSSI input)
- **SBUS output:** `SBUS OUT`
- **Analogue and digital I/O:** `AD & I/O`, including ADC inputs labelled 3.3V and 6.6V
- **Debug ports:** FMU and IO (`FMU-Debug`, `IO-Debug`)
- **Parameter storage:** FRAM (FM25V02A) on SPI5
- **SD card:** MicroSD slot, for [flight logging](../dev_log/logging.md)
- **Buttons:** [BOOT button](#boot-button) for firmware programming

### Electrical Data {#electrical_data}

- **Input voltage:** 5V nominal, from 2 redundant power module inputs (`POWER1`, `POWER2`) or USB
- **Current draw:** TBD
- **Power monitoring:** 2 digital power inputs; an INA226, INA228 or INA238 is detected automatically
- **Servo rail:** separately powered, 0V to 36V, for compatible servos including high-voltage models (see [Voltage Ratings](#voltage_ratings))
- **Protection:** ESD protection on the external interfaces, with overvoltage and undervoltage protection on the baseboard

### Mechanical Data {#mechanical_data}

- **Dimensions:** 87.70 x 51.30 x 28.91mm
- **Weight:** 112g
- **Mounting hole spacing:** 26.5 x 26.5mm (inner), 36.7 x 44.0mm (outer)
- **Operating temperature:** -20°C to +85°C

![NewBeeDrone PixNova dimensions and mounting-hole spacing](../../assets/flight_controller/newbeedrone_pixnova/pixnova_dimensions.jpg)

## Where to Buy {#store}

Order from [NewBeeDrone](https://newbeedrone.com/collections/all/products/newbeedrone-pixnova-v6x-standard-kit).

## Pinouts {#pinouts}

The numbered connectors in the diagram correspond to the table below.

![NewBeeDrone PixNova connector layout and pin assignments](../../assets/flight_controller/newbeedrone_pixnova/pixnova_pinout.jpg)

| No. | Connector      | Function                                                                           |
| --- | -------------- | ---------------------------------------------------------------------------------- |
| 01  | `I2C3`         | External compass, optical flow, or range sensor; 5 V, SCL3, SDA3, and GND          |
| 02  | `TELEM1`       | Primary telemetry port on UART7, with RTS/CTS flow control                         |
| 03  | `TELEM2`       | Secondary telemetry or companion computer port on UART5, with RTS/CTS flow control |
| 04  | `TELEM3`       | Additional telemetry port on USART2, with RTS/CTS flow control                     |
| 05  | `I2C3 & UART4` | Shared connector exposing I2C3 and UART4 for external sensors or a serial receiver |
| 06  | `GPS2`         | Secondary GPS port with UART8 and I2C2                                             |
| 07  | `GPS1`         | Primary GPS port with USART1, I2C1, safety switch, and buzzer signals              |
| 08  | `FMU-Debug`    | FMU SWD debug interface and USART3 serial console                                  |
| 09  | `IO-Debug`     | I/O processor SWD debug interface                                                  |
| 10  | `ETH`          | Ethernet interface with TX+/TX− and RX+/RX− pairs                                  |
| 11  | `PPM RC`       | PPM receiver input                                                                 |
| 12  | `AD & I/O`     | Analogue and digital I/O, including ADC inputs labelled 3.3 V and 6.6 V            |
| 13  | `USB`          | GH USB extension connector                                                         |
| 14  | `SPI6`         | External SPI connection for sensors or other peripherals                           |
| 15  | `SBUS OUT`     | SBUS output connection                                                             |
| 16  | `DSM/SBUS`     | DSM/Spektrum or SBUS receiver input, with RSSI input                               |
| 17  | `CAN2`         | Second DroneCAN/UAVCAN bus                                                         |
| 18  | `CAN1`         | First DroneCAN/UAVCAN bus                                                          |
| 19  | `POWER1`       | Primary power module input                                                         |
| 20  | `POWER2`       | Backup power module input                                                          |

The board also has the following unnumbered interfaces.

- `FMU` and `IO` PWM headers with eight outputs each.
- USB Type-C port for firmware installation and configuration.
- microSD card slot for flight logs.

## Block Diagram {#block_diagram}

<!-- placeholder
Block diagram or schematic of the main components (FMU board, IMU board, IO baseboard, sensors, power supply), as an image under ../../assets/flight_controller/newbeedrone_pixnova/ or a link to a public NewBeeDrone document.
The board support guide requires one.
-->

## LEDs and Buttons

### Status LEDs

| Label | Indication                                                                                     |
| ----- | ---------------------------------------------------------------------------------------------- |
| IO    | Blinks while the I/O firmware is running.                                                      |
| AMBER | Solid if the I/O processor fails to initialize. Blinks when it receives no input from the FMU. |
| PWR   | Lights when the flight controller is powered.                                                  |
| LINK  | Indicates an established Ethernet link.                                                        |

### BOOT Button

Before powering the flight controller, use a small tool to press and hold the recessed **BOOT** button.
Connect USB or apply power while holding the button.
Release the button 2 seconds after power is applied to enter firmware programming mode.

## Power {#power}

The board automatically selects the available power source in the order `POWER1` > `POWER2` > USB.

Both `POWER1` and `POWER2` expose I2C data (`SDA`) and clock (`SCL`) pins for digital power module telemetry.

`TELEM1` and `GPS2` share a 1.5 A peripheral current limit.
The remaining expansion interfaces share a separate 1.5 A current limit.

## Voltage Ratings {#voltage_ratings}

| Input                | Voltage Rating             | Recommended Supply            |
| -------------------- | -------------------------- | ----------------------------- |
| `POWER1` / `POWER2`  | 3.8–5.8 V protection range | Regulated 5 V nominal         |
| USB                  | 4.75–5.25 V                | 5 V nominal                   |
| PWM/servo power rail | 0–36 V operating range     | Match the connected actuators |

The baseboard provides overvoltage protection at 5.85 V and undervoltage protection at 3.81 V.

::: info Servo Power Rail
The resistive voltage divider on the PWM/servo power rail supports an input range of 0–36 V.
Power the PWM/servo rail separately from the flight controller supply.
Apply the actuator supply voltage only to the PWM/servo rail power pins.
:::

## PWM Outputs {#pwm_outputs}

The baseboard provides 16 PWM outputs, split into 8 FMU outputs and 8 I/O outputs.
Configure the output functions using [Actuator Configuration](../config/actuators.md).

## Ethernet {#ethernet}

The `ETH` connector provides a 100 Mbps Ethernet interface using two differential pairs.
Use [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md) to configure a connection to a companion computer or ground station.

The PixNova PX4 board configuration enables MAVLink over Ethernet by default.
External devices can also connect through the telemetry, GPS, I2C, SPI, and CAN ports.
See [DroneCAN](../dronecan/index.md) for CAN peripheral setup and [Companion Computers](../companion_computer/index.md) for companion computer integration.

## SD Card (Optional) {#sd_card}

<!-- placeholder
MicroSD slot: say where it is, and link ../getting_started/px4_basic_concepts.md#sd-cards-removable-memory. Parameters are stored in FRAM, so the card is optional.
Good examples: ark_v6x.md#sd_card
-->

## Serial Port Mapping {#serial_port_mapping}

The mapping below follows the PixNova PX4 board configuration.
See [Serial Port Configuration](../peripherals/serial_configuration.md) to assign a peripheral to an available port.

| UART   | PX4 Device   | Connection                        |
| ------ | ------------ | --------------------------------- |
| USART1 | `/dev/ttyS0` | `GPS1`                            |
| USART2 | `/dev/ttyS1` | `TELEM3`                          |
| USART3 | `/dev/ttyS2` | FMU serial console on `FMU-Debug` |
| UART4  | `/dev/ttyS3` | `I2C3 & UART4`                    |
| UART5  | `/dev/ttyS4` | `TELEM2`                          |
| USART6 | `/dev/ttyS5` | Internal FMU-to-PX4IO connection  |
| UART7  | `/dev/ttyS6` | `TELEM1`                          |
| UART8  | `/dev/ttyS7` | `GPS2`                            |

USART6 connects the FMU to the I/O processor and is not an external peripheral UART.

## Assembly {#assembly}

1. [Mount and orient the flight controller](../assembly/mount_and_orient_controller.md) on the vehicle.
2. Connect a suitable power module to `POWER1`, and connect an optional backup power module to `POWER2`.
3. Connect the GPS, receiver, telemetry equipment, and actuators using the [pinout diagram](#pinouts).
4. [Install PX4 firmware](../config/firmware.md) using _QGroundControl_.
5. Complete the [basic configuration](../config/index.md), including airframe selection, sensor calibration, radio setup, and actuator configuration.

### Radio Control {#radio_control}

Connect a PPM receiver to `PPM RC`, or a compatible SBUS/DSM/Spektrum receiver to `DSM/SBUS`.
CRSF receivers, including compatible ExpressLRS receivers, use a spare UART such as `UART4`.
Follow [CRSF Telemetry](../telemetry/crsf_telemetry.md) for wiring and the required PX4 firmware configuration.

### GPS & Compass {#gps_compass}

<!-- placeholder
`GPS1` (10-pin): GPS on USART1, I2C1, safety switch, safety LED, buzzer. `GPS2` (6-pin): GPS on UART8, I2C2. Connector types from the manufacturer.
Onboard BMM150 magnetometer; an IST8310 compass on `GPS1` is started by default. Say whether an external compass is recommended. Link ../assembly/mount_gps_compass.md.
Good examples: ark_v6x.md#gps_compass, ark_v6xrt.md#gps_compass
-->

### Telemetry Radios (Optional) {#telemetry}

<!-- placeholder
`TELEM1`, `TELEM2`, `TELEM3`: with RTS/CTS flow control. Link ../telemetry/index.md; a radio on `TELEM1` needs no further configuration.
Good examples: ark_v6x.md#telemetry, amovlab_flycore.md#telemetry
-->

### CAN {#can}

<!-- placeholder
`CAN1` and `CAN2`. Link ../dronecan/index.md. DroneCAN is not enabled by default: set UAVCAN_ENABLE.
Good examples: ark_v6x.md#can
-->

### OSD {#osd}

<!-- placeholder
The default firmware includes MSP OSD (msp_osd), which sends OSD data to an MSP DisplayPort VTX or goggles over a serial port. Say which port to use and link ../modules/modules_driver.md#msp-osd.
-->

## Building Firmware {#building_firmware}

To [build PX4](../dev_setup/building_px4.md) for this target from source:

```sh
make newbeedrone_pixnova_default
```

::: info Installing a Local Build
You can install the resulting `.px4` file using the [custom firmware option](../config/firmware.md#custom) in _QGroundControl_.
:::

## Debug Port {#debug_port}

The `FMU-Debug` connector exposes the [SWD interface](../debug/swd_debug.md) and the [PX4 System Console](../debug/system_console.md) on USART3.
The PX4 console is configured for 57600 baud.
The separate `IO-Debug` connector exposes SWD for the I/O processor.

Refer to the pinout diagram for the debug connector signal order.

## Further Information {#further_information}

- [NewBeeDrone](https://newbeedrone.com/) — manufacturer and hardware support.
- [Basic Configuration](../config/index.md).
- [Flight Controller Orientation](../config/flight_controller_orientation.md).
- [Flight Logging](../dev_log/logging.md).
