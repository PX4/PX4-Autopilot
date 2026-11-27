# MicoAir743v3

The MicoAir743v3 is an STM32H743VIT6 flight controller with two IMUs, ten PX4 motor or servo outputs, CAN, and onboard Bluetooth telemetry.

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
The [MicoAir743v3 user manual](https://micoair.com/en/docs/flight-controller/micoair743/micoair743v3-flight-controller) includes connector drawings, dimensions, and a complete MCU pin table.
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** [STM32H743VIT6](https://www.st.com/en/microcontrollers-microprocessors/stm32h743vi.html) (Arm® Cortex®-M7, 480MHz, 2MB flash, 1MB RAM)

### Sensors {#sensors}

- **IMU:** [Bosch BMI088](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088/) (SPI2), [TDK InvenSense ICM-45686](https://www.invensense.tdk.com/en-us/products/6-axis/icm-45686) (SPI3)
- **Barometer:** Goertek SPA06 (I2C2)
- **Magnetometer:** iSentek IST8310 (I2C2)

### Interfaces {#interfaces}

- **PWM outputs:** 10 (`M1`–`M10`)
- **Serial ports:** 7 (`TELEM1`, `TELEM2`, `TELEM3`, `TELEM4` on the onboard Bluetooth module, `GPS1`, `RC`, and ESC telemetry on `ESC1`)
- **I2C buses:** 2 (I2C2 internal; I2C1 external, on the `GPS` and `I2C1` connectors, SCL on PB6, SDA on PB7)
- **SPI buses:** 3, all internal (SPI1 analog OSD, SPI2 and SPI3 IMUs)
- **CAN buses:** 1 (CAN1: RX on PB8, TX on PB9)
- **USB:** USB-C
- **RC input:** Yes
- **Parameter storage:** microSD card
- **SD card:** microSD slot (SDMMC2), for parameters and flight logs
- **OSD:** AT7456E analog OSD (SPI1), and MSP OSD on `TELEM2`
- **Bluetooth:** onboard SPP/BLE telemetry module on UART8 (`TELEM4`)

### Electrical Data {#electrical_data}

- **Input voltage:** 2-6S (6-27V)
- **Current draw:** TBD
- **Power monitoring:** 1 analog battery input: onboard voltage sensing, and a current-sensor signal from the `ESC1` connector (no onboard current sensor)
- **Power outputs:** 4.6V BEC (2A), 9V BEC (2A, switchable)

### Mechanical Data {#mechanical_data}

- **Dimensions:** 36 x 36 x 8mm
- **Weight:** 10g
- **Mounting hole spacing:** 30.5 x 30.5mm, 4mm holes

## Where to Buy {#store}

The MicoAir743v3 is available from the [MicoAir Tech Store](https://store.micoair.com/product/micoair743v3/).

## Pinouts {#pinouts}

![Both sides of the MicoAir743v3 with connector orientation, pin order, and supply voltages for the ESCs, GPS, receiver, and video equipment](../../assets/flight_controller/micoair_h743-v3/connector_pinout.webp)

## Block Diagram {#block_diagram}

![Block diagram of the STM32H743, its sensor and peripheral buses, and the power rails for peripherals and video equipment](../../assets/flight_controller/micoair_h743-v3/block_diagram.svg)

## Power {#power}

| Connection | Voltage                | Use                                                                   |
| ---------- | ---------------------- | --------------------------------------------------------------------- |
| VBAT       | 6–27 V (2–6S LiPo)     | Main battery input                                                    |
| 4V6        | 4.6 V, up to 2 A total | Receiver, GPS, CAN and other peripherals                              |
| 9V         | 9 V, up to 2 A total   | Shared supply for the DJI-VTX, VTX (Analog) and FPV Camera connectors |

Pin 1 of the DJI-VTX connector supplies 9 V.
Check the peripheral's input voltage and cable pin order before connecting it.
PX4 enables the shared 9 V rail at startup when the flight battery is connected.

PX4 measures battery voltage on PC0 and reads the current-sensor signal from the ESC1 connector on PC1.
The defaults are `BAT1_V_DIV = 21.12` and `BAT1_A_PER_V = 40.2`.
Calibrate the current scale for the ESC or current sensor installed.

## Voltage Ratings {#voltage_ratings}

<!-- placeholder
Normal operating and absolute maximum ratings for VBAT (2-6S, 6-27V) and the USB-C input, from the manufacturer.
Good examples: avianautomata_305ap.md#voltage_ratings, ark_v6x.md#voltage_ratings, cuav_pixhawk_v6x.md#voltage-ratings
-->

## PWM Outputs {#pwm_outputs}

PX4 exposes M1–M10 in the following timer groups.
All outputs on the same timer share the output protocol and rate.

| Outputs (connector)   | MCU pins in output order | Timer | Output protocols |
| --------------------- | ------------------------ | ----- | ---------------- |
| M1, M2, M3, M4 (ESC1) | PE14, PE13, PE11, PE9    | TIM1  | PWM, DShot       |
| M5, M6 (ESC2)         | PB1, PB0                 | TIM3  | PWM, DShot       |
| M7, M8 (ESC2)         | PD12, PD13               | TIM4  | PWM, DShot       |
| M9, M10 (ESC2)        | PE5, PE6                 | TIM15 | PWM              |

The separate LED pad on PD14 is labelled PWM11 in the hardware pinout and is reserved as a GPIO in this PX4 target.
Assign motor and servo functions in the [Actuators](../config/actuators.md) page of _QGroundControl_.

## SD Card (Optional) {#sd_card}

Install a microSD card before setup.

<!-- placeholder
microSD slot (SDMMC2). Parameters are stored on the card (CONFIG_BOARD_PARAM_FILE="/fs/microsd/params"), so they can't be saved without one.
Good examples: ark_v6x.md#sd_card, avianautomata_305ap.md#sd_card
-->

## Serial Port Mapping {#serial_port_mapping}

The TX and RX pins in the table are named from the flight controller's perspective.
The PX4 port names are the ones used when [configuring serial peripherals](../peripherals/serial_configuration.md).

| Board connection                           | MCU UART | MCU TX / RX | PX4 device   | PX4 port        |
| ------------------------------------------ | -------- | ----------- | ------------ | --------------- |
| UART1 telemetry connector                  | USART1   | PA9 / PA10  | `/dev/ttyS0` | TELEM1          |
| DJI-VTX connector (TX2 also on VTX Analog) | USART2   | PA2 / PA3   | `/dev/ttyS1` | TELEM2          |
| GPS connector                              | USART3   | PD8 / PD9   | `/dev/ttyS2` | GPS1            |
| UART4 telemetry connector                  | UART4    | PA0 / PA1   | `/dev/ttyS3` | TELEM3          |
| Receiver connector (RX6 also on DJI-VTX)   | USART6   | PC6 / PC7   | `/dev/ttyS4` | RC              |
| ESC1 telemetry input (RX7 only)            | UART7    | — / PE7     | `/dev/ttyS5` | UART 6 (`URT6`) |
| Onboard Bluetooth module                   | UART8    | PE1 / PE0   | `/dev/ttyS6` | TELEM4          |

## Assembly {#assembly}

### Wiring Diagram {#wiring_diagram}

![Example wiring for the flight battery, ESCs, GPS, receiver, analog camera and VTX, digital air unit, and CAN peripheral](../../assets/flight_controller/micoair_h743-v3/wiring_example.webp)

### Radio Control {#radio_control}

For a CRSF/ELRS receiver, connect receiver TX to RX6 and receiver RX to TX6.
The receiver connector and the DJI-VTX connector share RX6, so connect only one receiver signal to that pin.

### GPS & Compass {#gps_compass}

<!-- placeholder
SH1.0 6-pin GPS connector: GPS on USART3 (GPS1) and the compass on external I2C1. Onboard IST8310 magnetometer (internal I2C2).
Good examples: avianautomata_305ap.md#gps_compass, ark_v6x.md#gps_compass, amovlab_flycore.md#gps_compass
-->

### Telemetry Radios (Optional) {#telemetry}

TELEM1 runs MAVLink at 57600 baud by default, and TELEM3 is available for a user-configured peripheral.
The onboard Bluetooth module runs MAVLink on TELEM4 at 115200 baud.

### CAN {#can}

<!-- placeholder
One CAN bus (CAN1) on the SH1.0 4-pin CAN connector, for DroneCAN peripherals. DroneCAN is not enabled by default (UAVCAN_ENABLE = 0).
Good examples: ark_v6x.md#can, avianautomata_305ap.md#can
-->

### OSD {#osd}

For digital video, connect the air unit to the DJI-VTX connector.
The board assigns [MSP OSD](../peripherals/osd.md) to TELEM2 by default (`MSP_OSD_CONFIG = 102`).
TX2 is shared with the analog VTX connector, so use one serial peripheral on this port at a time.

For analog video, the camera connects to VIDEO_IN on the FPV Camera connector.
The AT7456E on SPI1 feeds VIDEO_OUT on the VTX (Analog) connector.
The analog OSD driver is included in the firmware and is disabled by default.

## PX4 Bootloader Update {#bootloader}

<!-- placeholder
The board ships with ArduPilot or PX4 depending on the order (manufacturer manual). A board shipped with ArduPilot needs the PX4 bootloader before PX4 can be installed: link extras/micoair_h743-v3_bootloader.bin and the flashing instructions.
Good example: nwblue_pro-h757.md#px4-bootloader-update
-->

## Building Firmware {#building_firmware}

From the root of a PX4 checkout, [build the firmware](../dev_setup/building_px4.md) with the board's default target.

```sh
make micoair_h743-v3_default
```

On a board with a PX4-compatible bootloader, connect the USB-C port and select **Advanced settings > Custom Firmware file** in the _QGroundControl_ [firmware installer](../config/firmware.md#installing-px4-main-beta-or-custom-firmware).
Select `build/micoair_h743-v3_default/micoair_h743-v3_default.px4`.

The matching bootloader has a separate build target.

```sh
make micoair_h743-v3_bootloader
```

## Debug Port {#debug_port}

<!-- placeholder
SH1.0 4-pin SWD Debug connector (SWCLK, SWDIO, GND, 3V3). No serial System Console is enabled (CONFIG_DEV_CONSOLE is not set): use the MAVLink Shell over USB.
Good examples: avianautomata_305ap.md#debug_port, agam_v6xrt.md#debug_port, ark_v6x.md#debug_port
-->

## Further Information {#further_information}

<!-- placeholder
Link the manufacturer's user manual.
Good examples: avianautomata_305ap.md#further_information, ark_v6x.md#further_information
-->
