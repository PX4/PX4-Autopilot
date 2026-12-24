# CyberCraft CyberX-Cube

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://int.woocoo.vip/) for hardware support or compliance issues.
:::

The CyberX-Cube is manufactured by [CyberCraft International Limited](http://int.woocoo.vip/).

The CyberX-Cube is a separate-flight-core autopilot with an STM32H743 FMU and an STM32F103 IO co-processor.

![CyberX-Cube Board](../../assets/flight_controller/cybercraft_cyberx_cube/cyberx_cube.png)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** [STM32H743IIK6](https://www.st.com/en/microcontrollers-microprocessors/stm32h743ii.html) (32-bit Arm® Cortex®-M7, 480MHz, 2MB flash, 1MB RAM)
- **IO processor:** [STM32F103](https://www.st.com/en/microcontrollers-microprocessors/stm32f103.html) (PX4IO v2; 32-bit Arm® Cortex®-M3, 24MHz, 128KB flash, 20KB SRAM)

### Sensors {#sensors}

- **IMU:** [IIM-42652](https://www.invensense.tdk.com/en-us/products/6-axis/iim-42652) (SPI2), 2x [ICM-42688-P](https://www.invensense.tdk.com/en-us/products/6-axis/icm-42688-p) (SPI1, SPI2), one of which is vibration isolated
- **IMU synchronisation:** triple synced IMUs
- **Barometer:** [BMP581](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp581) (SPI3), [ICP-20100](https://www.invensense.tdk.com/en-us/products/smartindustrial/icp-20100) (I2C4)
- **Magnetometer:** [IST8310](https://www.isentek.com/en/products/oo-MMAw5N5) (I2C4)
- **Heater:** approximately 1W, keeps the IMUs at a constant temperature

### Interfaces {#interfaces}

- **PWM outputs:** 16 (8 IO + 8 FMU)
- **Serial ports:** 8 (`GPS&SAFETY` (GPS1), `GPS 2`, `TELEM1`, `TELEM2`, `TELEM3`, `UART 4`, PX4IO, Debug Console), `TELEM1`, `TELEM2` and `TELEM3` with flow control
- **I2C buses:** 4 (I2C4 internal, the rest external)
- **SPI buses:** 5, of which SPI6 is external with 2 chip selects and 2 data-ready lines
- **CAN buses:** 2
- **Ethernet:** 100Mbps, transformerless
- **USB:** USB-C
- **RC input:** `DSM/SBUS RC`, through the PX4IO
- **Analog inputs:** RSSI on `DSM/SBUS RC`, and 2 ADC inputs on `AD&IO` (3.3V and 6.6V)
- **Parameter storage:** FRAM (FM25V02A) on SPI5
- **SD card:** microSD card slot

### Electrical Data {#electrical_data}

- **Input voltage:** 4.5V to 5.5V (`POWER C1`, `POWER C2`)
- **USB power input:** 4.75V to 5.25V
- **Current draw:** <!-- TBD -->
- **Power monitoring:** 2 DroneCAN power inputs

### Mechanical Data {#mechanical_data}

- **Dimensions:** 85 x 45 x 29.8mm
- **Weight:** 95.4g

## Where to Buy {#store}

[CyberCraft International Limited](http://int.woocoo.vip/)

## Pinouts {#pinouts}

![CyberX-Cube Pinout](../../assets/flight_controller/cybercraft_cyberx_cube/cyberx_cube_pinout.png)

## Power {#power}

`POWER 1` and `POWER 2` are DroneCAN power inputs: each carries 5V and a CAN bus (CAN1 on `POWER 1`, CAN2 on `POWER 2`).
`POWER 1` has higher priority.
Battery voltage and current are read from DroneCAN power modules.
DroneCAN is enabled by default (see [CAN](#can)).

The output rail must be [separately powered](../peripherals/pwm_escs_and_servo.md) if it needs to power servos or other hardware.

See [Battery and Power Module Setup](../config/battery.md).

## Voltage Ratings {#voltage_ratings}

<!-- TBD: normal operation and absolute maximum ratings for POWER C1, POWER C2, USB and the servo rail -->

## PWM Outputs {#pwm_outputs}

The CyberX-Cube has 16 PWM outputs: 8 PX4IO outputs (`MAIN`) and 8 FMU outputs (`AUX`).
`AUX` 1-6 are on the servo rail, and `AUX` 7-8 are `TIM12_CH1` and `TIM12_CH2` on the `AD&IO` port.

All 16 outputs support PWM.
`AUX` 1-6 support [DShot](../peripherals/dshot.md) and [bidirectional DShot](../peripherals/dshot.md#bidirectional-dshot-telemetry).

The 8 `MAIN` outputs are in 3 groups:

- Outputs 1 and 2 in group1
- Outputs 3 and 4 in group2
- Outputs 5, 6, 7 and 8 in group3

The 8 `AUX` outputs are in 3 groups:

- Outputs `AUX` 1-4 in group1
- Outputs `AUX` 5-6 in group2
- Outputs `AUX` 7-8 in group3

All outputs within the same group must use the same output protocol and rate.

`FMU_CAP1` (`TIM1_CH2`) on the `AD&IO` port is a capture input.

### SBUS OUT {#sbus_out}

The SBUS OUT port is attached to the IO co-processor and can be used to output all servo channels via SBUS.

## Ethernet {#ethernet}

The `ETH` port provides 100Mbps transformerless Ethernet.
By default [MAVLink instance](../peripherals/mavlink_peripherals.md#mavlink-instances) 2 runs on Ethernet, broadcasting on UDP port 14550.
See [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md).

## SD Card (Optional) {#sd_card}

<!-- TBD: microSD card slot location, and link to SD card information -->

## SPI6 {#spi6}

The CyberX-Cube has a dedicated SPI6 port for connecting to external devices. The SPI6 port is available on the 11-pin connector marked SPI6 in the pinout diagram above.

SPI6 is not enabled in the standard firmware, so the SPI6 connector can only be used with a custom build.

## Serial Port Mapping {#serial_port_mapping}

The UARTs are marked RX and TX in the above pinouts. The RX pin is the receive pin for the UART. The TX pin is the transmit pin.

| UART   | Device     | Port                                | Flow Control |
| ------ | ---------- | ----------------------------------- | ------------ |
| USART1 | /dev/ttyS0 | `GPS & SAFETY` (GPS1)               | No           |
| USART2 | /dev/ttyS1 | `TELEM 3`                           | Yes          |
| USART3 | /dev/ttyS2 | Debug Console (not user-accessible) | No           |
| UART4  | /dev/ttyS3 | `UART4&I2C`                         | No           |
| UART5  | /dev/ttyS4 | `TELEM 2`                           | Yes          |
| USART6 | /dev/ttyS5 | PX4IO/RC                            | No           |
| UART7  | /dev/ttyS6 | `TELEM 1`                           | Yes          |
| UART8  | /dev/ttyS7 | `GPS 2`                             | No           |

## Assembly {#assembly}

### Radio Control {#radio_control}

A remote control (RC) radio system is required only if you want to fly the vehicle manually.
See [Radio Control Systems](../getting_started/rc_transmitter_receiver.md) for more information.

- `SBUS RC` connects to the PX4IO, which detects the [protocols it supports](../modules/modules_driver.md#px4io) automatically.
- The port also provides an RSSI input (`IO_RSSI_IN`).
- [CRSF](../telemetry/crsf_telemetry.md) and GHST receivers cannot be decoded by the PX4IO.
  Connect them to a free FMU serial port, such as `TELEM 2`, and set [RC_PORT_CONFIG](../advanced_config/parameter_reference.md#RC_PORT_CONFIG) to that port.
- Only one FMU RC serial port can be active at a time.
- PWM receivers with individual channel wires require a [PPM encoder](../getting_started/rc_transmitter_receiver.md#connecting-receivers).
- The separate `PPM` connector is connected to the FMU (PI5/TIM8_CH1), but is not supported by the default firmware when PX4IO is running.
  For PPM-Sum receivers, use the `SBUS RC` input, which is decoded by the PX4IO.

### GPS & Compass {#gps_compass}

The CyberX-Cube has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/compass combination.

#### Safety Switch {#safety_switch}

The safety switch is disabled by default.

### Telemetry Radios (Optional) {#telemetry}

<!-- TBD: TELEM ports, and which needs no configuration -->

### CAN {#can}

The CyberX-Cube has two independent CAN buses, enabled by default. See the CAN1 and CAN2 connectors.

### OSD {#osd}

<!-- TBD: MSP OSD connection and the port parameter -->

## Building Firmware {#building_firmware}

::: tip
Most users will not need to build this firmware (from PX4 v2.0).
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
 make cyberx_cube_default
```

## Debug Port {#debug_port}

<!-- TBD: FMU DEBUG and IO DEBUG ports: signals, connector type, and whether they follow a Pixhawk debug standard -->

## Further Information {#further_information}

<!-- TBD: manufacturer documentation links -->
