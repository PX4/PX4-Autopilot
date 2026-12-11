# CyberX-Cube Flight Controller

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://int.woocoo.vip/) for hardware support or compliance issues.
:::

The CyberX-Cube is manufactured by [CyberCraft International Limited](http://int.woocoo.vip/).

The CyberX-Cube is a separate-flight-core autopilot with an STM32H743 FMU and an STM32F103 IO co-processor.

![CyberX-Cube Board](../../assets/flight_controller/cyberx_cube/cyberx_cube.png)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications

- **Processor**
  - STM32H743IIK6 32-bit main processor (400MHz, 2MB Flash, 1MB RAM)
  - STM32F103 IO co-processor (72MHz, 128KB Flash, 20KB SRAM)
- **Sensors**
  - IMU1: IIM-42652
  - IMU2: ICM-42688-P
  - IMU3: ICM-42688-P (vibration isolated)
  - Triple synced IMUs, constant-temperature IMU heating (~1W)
  - Baro1: BMP581, Baro2: ICP-20100
  - Magnetometer: IST8310 (internal)
- **Interfaces**
  - microSD card slot
  - USB-C
  - 16 PWM outputs (8 IO + 8 FMU)
  - 7 UARTs (TELEM1/TELEM2/TELEM3 with flow control) plus dedicated RC input
  - Dual CAN
  - 100Mbps Ethernet
  - Two power-monitor inputs
  - Analog/RSSI/ADC inputs
- **Power**
  - Power Voltage: 4.5V - 5.5V
  - USB Input: 4.75V - 5.25V
- **Dimensions**
  - size: 85mm x 45mm x 29.8mm
  - weight: 95.4g

## Where to Buy

[CyberCraft International Limited](http://int.woocoo.vip/)

## Pinout

![CyberX-Cube Pinout](../../assets/flight_controller/cyberx_cube/cyberx_cube_pinout.png)

## UART Mapping

The UARTs are marked RX and TX in the above pinouts. The RX pin is the receive pin for the UART. The TX pin is the transmit pin.

| UART   | Device     | Port                                | Flow Control |
| ------ | ---------- | ----------------------------------- | ------------ |
| USART1 | /dev/ttyS0 | `GPS & SAFETY` (GPS1)               | No           |
| USART2 | /dev/ttyS1 | `TELEM 3`                           | Yes          |
| USART3 | /dev/ttyS2 | Debug Console (not user-accessible) | No           |
| UART4  | /dev/ttyS3 | `UART4&I2C`                         | No           |
| UART5  | /dev/ttyS4 | `TELEM 2`                           | Yes          |
| USART6 | /dev/ttyS5 | PX4IO/RC                            | No           |
| UART7  | /dev/ttyS6 | `TELEM 1`                           | No           |
| UART8  | /dev/ttyS7 | `GPS 2`                             | No           |

## RC Input

RC input is configured on the port marked DSM/SBUS RC (via the IO co-processor) and PPM IN, and supports all unidirectional RC protocols.

For bi-directional or half-duplex protocols, such as CRSF/ELRS, a full UART should be used with its `SERIALx_PROTOCOL` set to 23. See [RC systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details for each protocol.

## SBUS OUT

The SBUS OUT port is attached to the IO co-processor and can be used to output all servo channels via SBUS.

## PWM Output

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

## CAN

The CyberX-Cube has two independent CAN buses, enabled by default. See the CAN1 and CAN2 connectors.

## SPI6

The CyberX-Cube has a dedicated SPI6 port for connecting to external devices. The SPI6 port is available on the 11-pin connector marked SPI6 in the pinout diagram above.

SPI6 is not enabled in the standard firmware, so the SPI6 connector can only be used with a custom build.

## Ethernet

The board provides a 100Mbps Ethernet port (ETH connector). See [Networking](https://ardupilot.org/copter/docs/common-network.html) for setup.

## Power {#power}

`POWER 1` and `POWER 2` are DroneCAN power inputs: each carries 5V and a CAN bus (CAN1 on `POWER 1`, CAN2 on `POWER 2`).
`POWER 1` has higher priority.
Battery voltage and current are read from DroneCAN power modules.
DroneCAN is disabled by default (see [CAN](#can)).

The output rail must be [separately powered](../peripherals/pwm_escs_and_servo.md) if it needs to power servos or other hardware.

See [Battery and Power Module Setup](../config/battery.md).

## Compass

The CyberX-Cube has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/compass combination.

## Safety Switch

The safety switch is disabled by default.

## Firmware

Firmware for the CyberX-Cube can be found [here](https://firmware.ardupilot.org/) in sub-folders labeled "CyberX-Cube".

## Loading Firmware

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of `*.apj` firmware files with any ArduPilot compatible ground station.
