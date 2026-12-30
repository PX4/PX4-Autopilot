# Pixon Technologies Pixon v1

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the manufacturer for hardware support or compliance issues.
:::

The Pixon v1 flight controller is designed and manufactured by Pixon Technologies.
It is built around an STM32F427 with an STM32F100 IO coprocessor, and keeps the FMUv2 pin assignment, IO link and power front end.
The sensor set is different from FMUv2, so the board has its own build target, `pixon_v1`, rather than running an FMU target.

Technical support: PIXON SDD R&D Team, [sdd.techteam@pixon.com.tw](mailto:sdd.techteam@pixon.com.tw)

![Pixon v1](../../assets/flight_controller/pixon_v1/pixon_v1.webp)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** STM32F427VIT6 (32-bit Arm® Cortex®-M4, 168 MHz, 2 MB flash, 256 KB RAM)
- **IO processor:** STM32F100C8T6 (32-bit Arm® Cortex®-M3, 24 MHz, 64 KB flash)

### Sensors {#sensors}

All sensors are on SPI1.

- **IMU:** TDK InvenSense ICM-40609-D (accelerometer and gyroscope)
- **Gyroscope:** ST I3G4250D
- **Accelerometer and magnetometer:** ST LSM303AGR
- **Barometer:** TE MS5611

### Interfaces {#interfaces}

- **PWM outputs:** 14 (8 from IO, 6 from FMU)
- **Serial ports:** 5 (`TELEM1` and `TELEM2` with flow control, `GPS`, and two on `SERIAL 4/5`)
- **I2C buses:** 2 (I2C1 external, I2C2 internal)
- **SPI buses:** 3, of which SPI4 is external
- **CAN buses:** 1 (CAN1)
- **USB:** USB-C (USB 2.0 Full Speed), and an internal 4-pin header
- **RC input:** S.BUS or PPM on `RC IN`, Spektrum/DSM on `SPKT/DSM`
- **Analog inputs:** two 3.3 V inputs, and one 6.6 V input with an on-board divider
- **Parameter storage:** Infineon CY15B128Q 16 KB FRAM
- **SD card:** microSD slot
- **Status LED:** RGB LED (IS31FL3193)
- **Other:** safety switch and piezo buzzer connectors

### Electrical Data {#electrical_data}

- **Power inputs:** power module, servo rail and USB, 5 V each
- **Power monitoring:** 1 analog battery voltage input and 1 analog current input

### Mechanical Data {#mechanical_data}

- **Dimensions (with enclosure):** 79.4 mm x 50.2 mm x 9 mm
- **Weight (with enclosure):** approximately 40 g
- **PCB dimensions:** 70 mm x 42 mm
- **Mounting hole spacing:** 30 mm x 30 mm

## Where to Buy {#store}

For purchasing, contact [sdd.techteam@pixon.com.tw](mailto:sdd.techteam@pixon.com.tw).

## Block Diagram {#block_diagram}

![Pixon v1 block diagram](../../assets/flight_controller/pixon_v1/pixon_v1_block_diagram.svg)

## Pinouts {#pinouts}

![Pixon v1 connectors](../../assets/flight_controller/pixon_v1/pixon_v1_connectors_top.webp)

![Pixon v1 LEDs, buttons, USB-C and microSD](../../assets/flight_controller/pixon_v1/pixon_v1_connectors_side.webp)

Each heading gives the label on the board, followed by the schematic designator.

All connectors in this section except the PWM header are TKP 125J3 series, 1.25 mm pitch (mating housing H125J3, crimp terminal 125J3T).

### TELEM1 (J201) and TELEM2 (J202)

| Pin | Signal | TELEM1 (USART2) | TELEM2 (USART3) |
| --- | ------ | --------------- | --------------- |
| 1   | +5V    |                 |                 |
| 2   | TX     | PD5             | PD8             |
| 3   | RX     | PD6             | PD9             |
| 4   | CTS    | PD3             | PD11            |
| 5   | RTS    | PD4             | PD12            |
| 6   | GND    |                 |                 |

### GPS (J203)

| Pin | Signal   | MCU  |
| --- | -------- | ---- |
| 1   | +5V      |      |
| 2   | UART4 TX | PA0  |
| 3   | UART4 RX | PA1  |
| 4   | CAN2 TX  | PB6  |
| 5   | CAN2 RX  | PB12 |
| 6   | GND      |      |

::: warning
Pins 4 and 5 are CAN2 at 3.3 V logic level with no transceiver, as on FMUv2.
They cannot be connected to a CAN bus, and CAN2 is not enabled in `pixon_v1_default`.
:::

There is no I2C on this connector.

### SERIAL 4/5 (J204)

| Pin | Signal                             | MCU |
| --- | ---------------------------------- | --- |
| 1   | +5V                                |     |
| 2   | UART8 TX (SERIAL4)                 | PE1 |
| 3   | UART8 RX (SERIAL4)                 | PE0 |
| 4   | UART7 TX (SERIAL5, System Console) | PE8 |
| 5   | UART7 RX (SERIAL5, System Console) | PE7 |
| 6   | GND                                |     |

### I2C (J401)

| Pin | Signal   | MCU |
| --- | -------- | --- |
| 1   | +5V      |     |
| 2   | I2C1 SCL | PB8 |
| 3   | I2C1 SDA | PB9 |
| 4   | GND      |     |

The board has 1.5 kΩ pull-ups to 3.3 V on this bus.

### CAN (J405)

| Pin | Signal |
| --- | ------ |
| 1   | +5V    |
| 2   | CAN_H  |
| 3   | CAN_L  |
| 4   | GND    |

### SPI (J403)

| Pin | Signal     | MCU  |
| --- | ---------- | ---- |
| 1   | +5V        |      |
| 2   | SPI4 SCK   | PE2  |
| 3   | SPI4 MISO  | PE5  |
| 4   | SPI4 MOSI  | PE6  |
| 5   | SPI4 NSS   | PE4  |
| 6   | GPIO_EXT_1 | PC14 |
| 7   | GND        |      |

The external SPI bus is unbuffered, so keep connections short.

### POWER (J601)

| Pin | Signal        | MCU |
| --- | ------------- | --- |
| 1   | +5V           |     |
| 2   | +5V           |     |
| 3   | Current sense | PA3 |
| 4   | Voltage sense | PA2 |
| 5   | GND           |     |
| 6   | GND           |     |

### ADC 3.3V (J404)

| Pin | Signal    | MCU |
| --- | --------- | --- |
| 1   | +5V       |     |
| 2   | ADC1_IN14 | PC4 |
| 3   | GND       |     |
| 4   | ADC1_IN13 | PC3 |
| 5   | GND       |     |

### ADC 6.6V (J402)

| Pin | Signal                               | MCU |
| --- | ------------------------------------ | --- |
| 1   | +5V                                  |     |
| 2   | ADC1_IN15, divided by 2 on the board | PC5 |
| 3   | GND                                  |     |

### SWITCH (J702)

| Pin | Signal        |
| --- | ------------- |
| 1   | +3.3V         |
| 2   | Safety LED    |
| 3   | Safety button |

### SPKT/DSM (J801)

| Pin | Signal                |
| --- | --------------------- |
| 1   | +3.3V, switched by IO |
| 2   | GND                   |
| 3   | IO USART1 RX          |

### BUZZER (J701)

Two pins driven by a boost piezo driver (LT3469).
Connect a passive piezo element, not a buzzer with its own oscillator.

### PWM Header (J901)

![Pixon v1 PWM header](../../assets/flight_controller/pixon_v1/pixon_v1_pwm_header.webp)

The outputs are on a 2.54 mm header with 16 columns of three pins: signal, power and ground.
On the `MAIN 1-8` and `AUX 1-6` columns the power pin is the servo rail.
On the `RC IN` column the power pin is a 5 V output from the board for the receiver, and is not connected to the servo rail.

## Power {#power}

The board is powered from the power module, the servo rail or USB.
If more than one is connected it uses the first valid one, in that order, and switches over when that input fails.

Battery monitoring is analog.
The voltage and current dividers are inside the power module, so [BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV) and [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V) depend on the module that is fitted.
See [Battery and Power Module Setup](../config/battery.md) for configuration.

## Voltage Ratings {#voltage_ratings}

Normal operation:

- `POWER` input and servo rail: 4.8 V to 5.4 V
- USB input: 4.8 V to 5.25 V

An LTC4417 checks each input.
An input below about 3.9 V or above about 5.8 V is treated as not valid, and the board does not draw power from it.

## PWM Outputs {#pwm_outputs}

- `MAIN 1-8` are IO outputs, which support PWM only.
- `AUX 1-6` are FMU outputs, which support PWM and [DShot](../peripherals/dshot.md).
  DShot hasn't yet been verified on this board.

The FMU outputs are in 2 groups:

- `AUX 1-4` in group 1 (TIM1)
- `AUX 5-6` in group 2 (TIM4)

All outputs in a group must use the same protocol and rate.

## SD Card (Optional) {#sd_card}

The board has a microSD card slot, used for flight logs and missions.
For information about choosing and using an SD card see [SD Cards (Removable Memory)](../getting_started/px4_basic_concepts.md#sd-cards-removable-memory).

## Serial Port Mapping {#serial_port_mapping}

| UART   | Device       | Port                | Connector    | Flow Control |
| ------ | ------------ | ------------------- | ------------ | ------------ |
| USART1 | `/dev/ttyS0` | IO debug (internal) |              |              |
| USART2 | `/dev/ttyS1` | `TELEM 1`           | `TELEM1`     | Yes          |
| USART3 | `/dev/ttyS2` | `TELEM 2`           | `TELEM2`     | Yes          |
| UART4  | `/dev/ttyS3` | `GPS 1`             | `GPS`        |              |
| USART6 | `/dev/ttyS4` | PX4IO (internal)    |              |              |
| UART7  | `/dev/ttyS5` | Debug Console       | `SERIAL 4/5` |              |
| UART8  | `/dev/ttyS6` | `TELEM/SERIAL 4`    | `SERIAL 4/5` |              |

## RAM {#ram}

The STM32F427 has 256 KB of RAM.
Optional features such as distance sensors, optical flow and DroneCAN are built into `pixon_v1_default` but are off by default.
Each feature that is turned on uses heap, and PX4 does not arm when RAM use is above [COM_RAM_MAX](../advanced_config/parameter_reference.md#COM_RAM_MAX).
Check RAM use with `free` or the `cpuload` topic before you enable more features.

::: warning
The USB connection starts its own MAVLink instance, which uses enough RAM to take the board above `COM_RAM_MAX`.
With USB connected the board does not arm, and the MAVLink console and some shell commands may not start because there is not enough memory.
Disconnect USB before flight.
:::

## Assembly {#assembly}

### Radio Control {#radio_control}

A remote control (RC) radio system is required if you want to manually control your vehicle (PX4 does not require a radio system for autonomous flight modes).
You will need to [select a compatible transmitter/receiver](../getting_started/rc_transmitter_receiver.md) and then bind them so that they communicate.

The receiver connects to the IO processor:

- S.BUS and PPM receivers connect to the `RC IN` column of the PWM header.
- Spektrum/DSM receivers connect to `SPKT/DSM`.

CRSF and GHST receivers are not supported by `pixon_v1_default`.

### GPS & Compass {#gps_compass}

The GPS connects to the 6-pin `GPS` connector, which carries a UART only.
For a module that also has a compass, connect its I2C lines to the `I2C` connector.

The board has an onboard LSM303AGR magnetometer.
An [external compass](../gps_compass/magnetometer.md) is recommended, mounted away from power wiring.
See [Mounting a GPS/Compass](../assembly/mount_gps_compass.md) for more information.

### Telemetry Radios (Optional) {#telemetry}

The board has two [telemetry](../telemetry/index.md) ports with flow control, `TELEM1` and `TELEM2`.
A telemetry radio connected to `TELEM1` needs no further configuration.

### CAN {#can}

The `CAN` connector (CAN1) is for [DroneCAN](../dronecan/index.md) peripherals.
The bus is terminated on the board with 120 Ω.

DroneCAN is not enabled by default: set [UAVCAN_ENABLE](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) to enable it, and check [RAM](#ram) use afterwards.

## Building Firmware {#building_firmware}

::: tip
From PX4 v2.0, most users will not need to build this firmware!
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
make pixon_v1_default
```

Do not load FMUv2 or FMUv3 firmware.
It looks for neither of the accelerometers that are fitted on this board, so the board cannot fly with it.

## Debug Port {#debug_port}

The [PX4 System Console](../debug/system_console.md) is on UART7, pins 4 and 5 of `SERIAL 4/5`.

The FMU and IO [SWD interfaces](../debug/swd_debug.md) are 10-pin ARM mini-JTAG footprints (JX301 and JX802) under the cover.
The cover must be removed for hardware debugging.

## Further Information {#further_information}

- [Manufacturer's PX4 Board Support Guide](../hardware/board_support_guide.md)
