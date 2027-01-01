# CyberCraft CyberX-Cube

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://int.woocoo.vip/) for hardware support or compliance issues.
:::

The CyberX-Cube is manufactured by [CyberCraft International Limited](https://int.woocoo.vip/).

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

- **IMU:** [IIM-42652](https://www.invensense.tdk.com/en-us/products/6-axis/iim-42652) (SPI2), 2x [ICM-42688-P](https://www.invensense.tdk.com/en-us/products/6-axis/icm-42688-p) (SPI1, SPI2; one is vibration isolated)
- **IMU synchronisation:** triple synced IMUs
- **Barometer:** [BMP581](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp581) (SPI3), [ICP-20100](https://www.invensense.tdk.com/en-us/products/smartindustrial/icp-20100) (I2C4)
- **Magnetometer:** [IST8310](https://www.isentek.com/en/products/oo-MMAw5N5) (I2C4)
- **Heater:** approximately 1W, for constant-temperature IMU heating (off by default: set [SENS_EN_THERMAL](../advanced_config/parameter_reference.md#SENS_EN_THERMAL) to `1` to enable it)

### Interfaces {#interfaces}

- **PWM outputs:** 16 (8 IO + 8 FMU)
- **Serial ports:** 8 (`GPS&SAFETY` (GPS1), `GPS 2`, `TELEM1`, `TELEM2`, `TELEM3`, `UART 4`, PX4IO, Debug Console); flow control on `TELEM1`, `TELEM2` and `TELEM3`
- **I2C buses:** 4 (I2C4 internal, the rest external on `GPS&SAFETY`, `GPS 2` and `UART 4`)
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

Order from [CyberCraft International Limited](https://int.woocoo.vip/).

## Pinouts {#pinouts}

![CyberX-Cube Pinout](../../assets/flight_controller/cybercraft_cyberx_cube/cyberx_cube_pinout.png)

## Power {#power}

`POWER C1` and `POWER C2` are 6-pin DroneCAN power inputs: each carries 5V and a CAN bus (CAN1 on `POWER C1`, CAN2 on `POWER C2`).
`POWER C1` has higher priority.

Battery voltage and current are read from DroneCAN power modules.
DroneCAN is enabled by default (see [CAN](#can)), but battery monitoring is not: set [UAVCAN_SUB_BAT](../advanced_config/parameter_reference.md#UAVCAN_SUB_BAT) to `Raw data` or `Filter data` to enable it.
See [Battery and Power Module Setup](../config/battery.md).

The PWM output ports are not powered by the `POWER C1` and `POWER C2` ports.
The output rail must be [separately powered](../peripherals/pwm_escs_and_servo.md) if it needs to power servos or other hardware.

## Voltage Ratings {#voltage_ratings}

**Normal Operation Maximum Ratings**

Under these conditions all power sources will be used in this order to power the system:

1. `POWER C1` input (4.5V to 5.5V)
2. `POWER C2` input (4.5V to 5.5V)
3. `USB` input (4.75V to 5.25V)

**Absolute Maximum Ratings**

<!-- TBD: range each input (POWER C1, POWER C2, USB, servo rail) survives undamaged -->

## PWM Outputs {#pwm_outputs}

The CyberX-Cube has 16 PWM outputs: 8 PX4IO outputs (`MAIN`, labelled `M1` to `M8`) and 8 FMU outputs (`AUX`, labelled `A1` to `A8`).
`AUX` 1-6 are on the servo rail, and `AUX` 7-8 are `TIM12_CH1` and `TIM12_CH2` on the `AD&IO` port.

All 16 outputs support PWM.
`AUX` 1-6 support [DShot](../peripherals/dshot.md) and [bidirectional DShot](../peripherals/dshot.md#bidirectional-dshot-telemetry).
`AUX` 7-8 and the `MAIN` outputs do not support DShot.

The 8 `MAIN` outputs are in 3 groups:

- Outputs 1 and 2 in group 1
- Outputs 3 and 4 in group 2
- Outputs 5, 6, 7 and 8 in group 3

The 8 `AUX` outputs are in 3 groups:

- Outputs `AUX` 1-4 in group 1 (Timer5)
- Outputs `AUX` 5-6 in group 2 (Timer4)
- Outputs `AUX` 7-8 in group 3 (Timer12)

All outputs within the same group must use the same output protocol and rate.

`FMU_CAP1` (`TIM1_CH2`) on the `AD&IO` port is a capture input, shown in the [actuator configuration](../config/actuators.md) as `CAP 1`.
It can also be used as an extra PWM or OneShot output, but not DShot.

### SBUS OUT {#sbus_out}

The `SBUS OUT` port is attached to the IO co-processor and can be used to output the 8 `MAIN` channels via SBUS.
It is disabled by default: set [PWM_SBUS_MODE](../advanced_config/parameter_reference.md#PWM_SBUS_MODE) to `1` to enable it.

## Ethernet {#ethernet}

The `ETH` port provides 100Mbps transformerless Ethernet.
By default [MAVLink instance](../peripherals/mavlink_peripherals.md#mavlink-instances) 2 runs on Ethernet, broadcasting on UDP port 14550.
See [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md).

## SD Card (Optional) {#sd_card}

The board has a microSD card slot.
SD cards are used for [log files and for storing missions](../getting_started/px4_basic_concepts.md#sd-cards-removable-memory).

## SPI6 {#spi6}

The CyberX-Cube has a dedicated SPI6 port for connecting to external devices.
The port is the 11-pin connector marked `SPI6` in the [pinout diagram](#pinouts).

SPI6 is enabled in the default firmware as an external SPI bus with two chip selects, but no driver is started on it by default.

## Serial Port Mapping {#serial_port_mapping}

| UART   | Device     | Port                        | Flow Control |
| ------ | ---------- | --------------------------- | ------------ |
| USART1 | /dev/ttyS0 | `GPS&SAFETY` (GPS1)         | No           |
| USART2 | /dev/ttyS1 | `TELEM3`                    | Yes          |
| USART3 | /dev/ttyS2 | Debug Console (`FMU DEBUG`) | No           |
| UART4  | /dev/ttyS3 | `UART 4` (EXT2)             | No           |
| UART5  | /dev/ttyS4 | `TELEM2`                    | Yes          |
| USART6 | /dev/ttyS5 | PX4IO/RC                    | No           |
| UART7  | /dev/ttyS6 | `TELEM1`                    | Yes          |
| UART8  | /dev/ttyS7 | `GPS 2`                     | No           |

The RX and TX pins in the [pinouts](#pinouts) are the receive and transmit pins of each UART.

::: info
The bootloader enables only UART5, so `TELEM2` is the only serial port that [px4_uploader.py](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/px4_uploader.py) can flash firmware over.
:::

## Assembly {#assembly}

### Radio Control {#radio_control}

A remote control (RC) radio system is required only if you want to fly the vehicle manually.
See [Radio Control Systems](../getting_started/rc_transmitter_receiver.md) for more information.

The RC connectors are:

- `DSM/SBUS RC` (5-pin) connects to the PX4IO, which detects the [protocols it supports](../modules/modules_driver.md#px4io) with no configuration.
  Use it for SBUS, DSM (Spektrum) and PPM-Sum receivers.
  The port has a 3.3V supply for DSM receivers (`SPEKTRUM_3V3`) and an RSSI input (`RSSI_IN`).
- `PPM IN` (3-pin) connects to the FMU (PI5/TIM8_CH1), and is not supported by the default firmware.

[CRSF](../telemetry/crsf_telemetry.md) and GHST receivers cannot be decoded by the PX4IO.
Connect them to a free FMU serial port, such as `TELEM2`, and set [RC_CRSF_PRT_CFG](../advanced_config/parameter_reference.md#RC_CRSF_PRT_CFG) or [RC_GHST_PRT_CFG](../advanced_config/parameter_reference.md#RC_GHST_PRT_CFG) to that port.
No FMU RC protocol is enabled by default, and only one can be enabled on a port.

PWM receivers with individual channel wires require a [PPM encoder](../getting_started/rc_transmitter_receiver.md#connecting-receivers).

### GPS & Compass {#gps_compass}

The GPS ports are:

- `GPS&SAFETY` (10-pin): GPS1, with UART, I2C (for an external compass), safety switch, safety LED and buzzer.
- `GPS 2` (6-pin): UART and I2C (for an external compass).
  Set [GPS_2_CONFIG](../advanced_config/parameter_reference.md#GPS_2_CONFIG) to `GPS 2` to use it.

The CyberX-Cube has a built-in IST8310 compass.
Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/compass combination.
See [Mounting a GPS/Compass](../assembly/mount_gps_compass.md).

#### Safety Switch {#safety_switch}

The safety switch is disabled by default.
Set [COM_SAFETY_MODE](../advanced_config/parameter_reference.md#COM_SAFETY_MODE) to `1` or `2` to enable it.

### Telemetry Radios (Optional) {#telemetry}

[Telemetry radios](../telemetry/index.md) can be connected to `TELEM1`, `TELEM2` or `TELEM3`.
If connected to `TELEM1`, no further configuration is required.

### CAN {#can}

The CyberX-Cube has two independent CAN buses, which can be used for [DroneCAN](../dronecan/index.md) peripherals.
They are on the `CAN1` and `CAN2` ports (4-pin), and are shared with the `POWER C1` (CAN1) and `POWER C2` (CAN2) ports.

DroneCAN is enabled by default for sensors ([UAVCAN_ENABLE](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) is `2`).
Set it to `3` to use DroneCAN ESCs.

### OSD {#osd}

The default firmware includes the [MSP OSD](../peripherals/osd.md#msp-osd) driver.
Connect the video transmitter to a free serial port, such as `UART 4`, and set [MSP_OSD_CONFIG](../advanced_config/parameter_reference.md#MSP_OSD_CONFIG) to that port (`EXT2` for `UART 4`).

## Building Firmware {#building_firmware}

::: tip
Most users will not need to build this firmware (from PX4 v2.0).
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
make cyberx_cube_default
```

The board also has the build variants `cyberx_cube_multicopter` and `cyberx_cube_rover`.

## Debug Port {#debug_port}

The [PX4 System Console](../debug/system_console.md) (USART3) and the FMU [SWD interface](../debug/swd_debug.md) are on the 10-pin `FMU DEBUG` port, which has the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) pinout.
The IO processor has a separate 10-pin `IO DEBUG` port.
The [pinouts](#pinouts) show the signals on each port.

## Further Information {#further_information}

- [CyberCraft International Limited](https://int.woocoo.vip/) (manufacturer)
