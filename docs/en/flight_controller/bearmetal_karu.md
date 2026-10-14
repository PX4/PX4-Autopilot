# Bear Metal Karu VMU

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://bearmetal.eu/) for hardware support or compliance issues.
:::

The [Bear Metal Karu](https://bearmetal.help/karu/01/) vehicle management unit (VMU) is an implementation of the [Pixhawk Autopilot v6X-RT standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-020%20Pixhawk%20Autopilot%20v6X-RT%20Standard.pdf) with sensor set 3.
It is a flight management unit module (FMUM) on a baseboard.
The pins and the sensor wiring are the same as the [NXP FMUv6X-RT reference design](../flight_controller/nxp_mr_vmu_rt1176.md).

![Bear Metal Karu VMU](../../assets/flight_controller/bearmetal_karu/karu.png)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Key Design Points

- [NXP i.MX RT1176](https://www.nxp.com/products/i.MX-RT1170) dual-core MCU
- [NXP EdgeLock SE052F](https://www.nxp.com/products/SE052F) secure element with an NFC antenna port
- Three IMUs and two barometers, each IMU on its own bus with its own power control
- Mechanical isolation of the IMUs inside the module
- 100BASE-T1 (2-wire) Ethernet

### Processors & Sensors

- FMU processor: [NXP i.MX RT1176 (MIMXRT1176DVMAB)](https://www.nxp.com/part/MIMXRT1176DVMAB)
  - Arm® Cortex®-M7 core at 1 GHz
  - Arm® Cortex®-M4 core at 400 MHz
  - 2 MB SRAM
  - 64 MB external Octal SPI flash
- On-board sensors (sensor set 3):
  - 2x [TDK InvenSense ICM-45686 IMU](https://invensense.tdk.com/products/motion-tracking/6-axis/icm-45686/)
  - [Bosch BMI088 IMU](https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi088/)
  - [Bosch BMM350 magnetometer](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmm350-ds001.pdf)
  - 2x [Bosch BMP390 barometer](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp390-ds002.pdf)

PX4 uses one IMU for estimation and keeps the other two as fallback.
To run one estimator for each IMU, set `SENS_IMU_MODE` to `0`, reboot, set `EKF2_MULTI_IMU` to `3` and reboot again.

### Electrical data

- `POWER1`, `POWER2` and USB input: 4.8 V to 5.4 V, 6 V absolute maximum
- Servo rail input: 0 V to 10 V. The board does not supply the servo rail.
- `VDD_5V_HIPOWER` (`TELEM1`, `GPS2`) current limit: 1.5 A
- `VDD_5V_PERIPH` (all other ports) current limit: 1.5 A

### Mechanical data

- Dimensions: 97 x 52 x 23 mm
- Weight: 70 g (FMUM 23.7 g)

### Interfaces

- 12 PWM outputs (outputs 1 to 8 support DShot)
- 1x RC input, SBUS/PPM
- 1x DSM/Spektrum RC input
- 3x TELEM ports (`TELEM1`, `TELEM2`, `TELEM3`) with flow control
- 2x GPS ports (`GPS1` with safety switch and buzzer, `GPS2`)
- 1x `UART & I2C` port
- 3x CAN
- 1x SPI port: 2 chip selects, 2 data-ready lines, 1 sync line, 1 reset line
- 1x I2C port
- 1x `AD & IO` port: 2 analog inputs, `FMU_CAP`, bootloader, reset and armed lines
- 1x NFC antenna port for the secure element
- 100BASE-T1 Ethernet
- USB-C, and a USB header with the same signals
- microSD card slot in the module
- 2 power inputs (`POWER1`, `POWER2`) with I2C power monitors

## Where To Buy {#store}

Order from the [Bear Metal shop](https://bearmetal.shop/).

## Block Diagram

The module contains two boards: the FMU board with the processor, and the IMU board on its mechanical isolation.
The module connects to the baseboard through the [Pixhawk Autopilot Bus](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-010%20Pixhawk%20Autopilot%20Bus%20Standard.pdf).

![Block diagram: the FMU board with the i.MX RT1176, flash, FRAM, microSD slot, one IMU, one barometer and a secure element; the IMU board with two IMUs, one barometer, the magnetometer and an EEPROM; the baseboard with power input selection, two 5 V rails, the Ethernet PHY, a secure element, an EEPROM and the ports](../../assets/flight_controller/bearmetal_karu/karu_block_diagram.svg)

The table lists each onboard device on a sensor bus.
I2C addresses are 7-bit.

| Device               | Part      | Board     | Bus  | Address or chip select  |
| -------------------- | --------- | --------- | ---- | ----------------------- |
| IMU 1                | ICM-45686 | FMU board | SPI1 | CS0, data ready `DRDY1` |
| IMU 2                | ICM-45686 | IMU board | SPI2 | CS0, data ready `DRDY1` |
| IMU 3, accelerometer | BMI088    | IMU board | SPI3 | CS0                     |
| IMU 3, gyroscope     | BMI088    | IMU board | SPI3 | CS1, data ready `DRDY2` |
| Barometer 1          | BMP390    | FMU board | I2C2 | 0x76                    |
| Barometer 2          | BMP390    | IMU board | I2C3 | 0x77                    |
| Magnetometer         | BMM350    | IMU board | I2C3 | 0x14                    |
| Secure element 1     | SE052F    | FMU board | I2C3 | 0x48                    |
| Secure element 2     | SE052F    | Baseboard | I2C6 | 0x48                    |
| EEPROM               | 24LC64    | IMU board | I2C3 | 0x50                    |
| EEPROM               | 24LC64    | Baseboard | I2C6 | 0x51                    |

I2C3 is internal to the module.
I2C2 and I2C6 also go to baseboard ports, so an external device on these buses must not use an address in the table.

## Connections {#connections}

![Karu baseboard, PWM side: CAN3, T1-ETH, TELEM1 to TELEM3, UART&I2C, DEBUG, RC IN/AUX, POWER1, POWER2 and FMU PWM OUT 1 to 12](../../assets/flight_controller/bearmetal_karu/karu.png)

![Karu baseboard, USB side: AD&IO, CAN2, CAN1, I2C, USB, DSM, NFC, GPS2, GPS1 and SPI](../../assets/flight_controller/bearmetal_karu/karu_ports_usb_side.png)

The connectors follow the [Pixhawk Connector Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-009%20Pixhawk%20Connector%20Standard.pdf).
The port labels in the table are the labels printed on the enclosure.

| Ref | Port               | Connector                                        |
| --- | ------------------ | ------------------------------------------------ |
| J16 | `POWER1`           | Molex CLIK-Mate, 2.00 mm pitch, 6 pins           |
| J17 | `POWER2`           | Molex CLIK-Mate, 2.00 mm pitch, 6 pins           |
| J20 | `FMU PWM OUT` 1-8  | 2.54 mm right-angle header, 8 positions x 3 rows |
| J15 | `FMU PWM OUT` 9-12 | 2.54 mm right-angle header, 4 positions x 3 rows |
| J13 | `RC IN / AUX`      | 2.54 mm right-angle header, 2 positions x 3 rows |
| J5  | `TELEM1`           | JST GH, 1.25 mm pitch, 6 pins                    |
| J3  | `TELEM2`           | JST GH, 1.25 mm pitch, 6 pins                    |
| J26 | `TELEM3`           | JST GH, 1.25 mm pitch, 6 pins                    |
| J9  | `CAN1`             | JST GH, 1.25 mm pitch, 4 pins                    |
| J10 | `CAN2`             | JST GH, 1.25 mm pitch, 4 pins                    |
| J6  | `CAN3`             | JST GH, 1.25 mm pitch, 4 pins                    |
| J21 | `T1-ETH`           | JST GH, 1.25 mm pitch, 2 pins                    |
| J8  | `UART & I2C`       | JST GH, 1.25 mm pitch, 7 pins                    |
| J23 | `DEBUG`            | JST SH, 1.00 mm pitch, 10 pins                   |
| J18 | `USB`              | USB-C receptacle                                 |
| J19 | USB header         | JST GH, 1.25 mm pitch, 4 pins                    |
| J4  | `GPS1`             | JST GH, 1.25 mm pitch, 10 pins                   |
| J7  | `GPS2`             | JST GH, 1.25 mm pitch, 6 pins                    |
| J11 | `SPI`              | JST GH, 1.25 mm pitch, 11 pins                   |
| J2  | `DSM`              | JST ZH, 1.50 mm pitch, 3 pins                    |
| J24 | `I2C`              | JST GH, 1.25 mm pitch, 4 pins                    |
| J14 | `AD & IO`          | JST GH, 1.25 mm pitch, 8 pins                    |
| J12 | `NFC`              | JST GH, 1.25 mm pitch, 2 pins                    |

The unit takes power from `POWER1`, `POWER2` or USB, in this order of priority.
The 5 V pins on the ports come from two rails, each with a 1.5 A current limit:

- `VDD_5V_HIPOWER`: `TELEM1` and `GPS2`.
- `VDD_5V_PERIPH`: `TELEM2`, `TELEM3`, `CAN1`, `CAN2`, `CAN3`, `UART & I2C`, `GPS1`, `SPI`, `I2C` and `AD & IO`.

Wiring diagrams for a complete airframe are in [Karu power and wiring](https://bearmetal.help/karu/01/wiring/).

## Pinouts {#pinouts}

Directions are given from the board: TX (out) leaves the board, RX (in) enters it.
In standard Pixhawk cables the pin 1 wire is red.

The 2.54 mm headers mark their rows `-`, `+` and `S`.
Row A is GND (`-`), row B is power (`+`) and row C is the signal (`S`).
Pins are numbered by position and row, so 3C is the signal pin of position 3.

### POWER1, POWER2

| Pin | Signal  | Volt  |
| --- | ------- | ----- |
| 1   | `VDD5V` | +5V   |
| 2   | `VDD5V` | +5V   |
| 3   | `SCL`   | +3.3V |
| 4   | `SDA`   | +3.3V |
| 5   | `GND`   | GND   |
| 6   | `GND`   | GND   |

Pins 3 and 4 connect the voltage and current monitor of the power module to I2C1 (`POWER1`) or I2C2 (`POWER2`).

### FMU PWM OUT

Positions are numbered 1 to 12 from right to left.

| Pin       | Signal                  | Volt     |
| --------- | ----------------------- | -------- |
| 1A to 12A | `GND`                   | GND      |
| 1B to 12B | `VDD_SERVO`             | external |
| 1C to 12C | `FMU_CH1` to `FMU_CH12` | +3.3V    |

Outputs 1 to 8 support DShot.
The board does not power `VDD_SERVO`.
Supply this rail from an external source.
The `VDD_SERVO` voltage measurement is valid up to 9.9 V.

### RC IN / AUX

Position 1 is on the right and position 2 is on the left.

| Pin | Signal       | Volt  |
| --- | ------------ | ----- |
| 1A  | `GND`        | GND   |
| 1B  | `VDD_5V_AUX` | +5V   |
| 1C  | AUX out      | +3.3V |
| 2A  | `GND`        | GND   |
| 2B  | `VDD_5V_RC`  | +5V   |
| 2C  | SBUS/PPM in  | +3.3V |

Position 1 is an SBUS output.

### TELEM1, TELEM2, TELEM3

| Pin | Signal    | Volt  |
| --- | --------- | ----- |
| 1   | `VCC`     | +5V   |
| 2   | TX (out)  | +3.3V |
| 3   | RX (in)   | +3.3V |
| 4   | CTS (in)  | +3.3V |
| 5   | RTS (out) | +3.3V |
| 6   | `GND`     | GND   |

Pin 1 of `TELEM1` is on `VDD_5V_HIPOWER`.
Pin 1 of `TELEM2` and `TELEM3` is on `VDD_5V_PERIPH`.

### CAN1, CAN2, CAN3

| Pin | Signal | Volt  |
| --- | ------ | ----- |
| 1   | `VCC`  | +5V   |
| 2   | CAN H  | +3.3V |
| 3   | CAN L  | +3.3V |
| 4   | `GND`  | GND   |

### T1-ETH

| Pin | Signal  | Volt         |
| --- | ------- | ------------ |
| 1   | `TRX_P` | differential |
| 2   | `TRX_N` | differential |

100BASE-T1 uses one twisted pair for the two directions.
The PHY is the master, so the link partner must be the slave.
A computer with a standard RJ45 port needs a 100BASE-T1 to 100BASE-TX media converter.

### UART & I2C

| Pin | Signal     | Volt  |
| --- | ---------- | ----- |
| 1   | `VCC`      | +5V   |
| 2   | TX (out)   | +3.3V |
| 3   | RX (in)    | +3.3V |
| 4   | SCL (I2C6) | +3.3V |
| 5   | SDA (I2C6) | +3.3V |
| 6   | `NFC_GPIO` | +3.3V |
| 7   | `GND`      | GND   |

### USB Header

| Pin | Signal | Volt         |
| --- | ------ | ------------ |
| 1   | `VBUS` | +5V          |
| 2   | DM     | differential |
| 3   | DP     | differential |
| 4   | `GND`  | GND          |

The header has the same signals as the USB-C receptacle.
Use only one of the two.

### GPS1

| Pin | Signal              | Volt     |
| --- | ------------------- | -------- |
| 1   | `VCC`               | +5V      |
| 2   | TX (out)            | +3.3V    |
| 3   | RX (in)             | +3.3V    |
| 4   | SCL (I2C1)          | +3.3V    |
| 5   | SDA (I2C1)          | +3.3V    |
| 6   | `SAFETY_SWITCH`     | +3.3V    |
| 7   | `SAFETY_SWITCH_LED` | +3.3V    |
| 8   | `VDD_3V3`           | +3.3V    |
| 9   | `BUZZER`            | 0 to 5 V |
| 10  | `GND`               | GND      |

Connect the buzzer between pin 9 and a 5 V pin.
Pin 9 switches to GND to sound the buzzer.

### GPS2

| Pin | Signal     | Volt  |
| --- | ---------- | ----- |
| 1   | `VCC`      | +5V   |
| 2   | TX (out)   | +3.3V |
| 3   | RX (in)    | +3.3V |
| 4   | SCL (I2C2) | +3.3V |
| 5   | SDA (I2C2) | +3.3V |
| 6   | `GND`      | GND   |

Pin 1 is on `VDD_5V_HIPOWER`.

### SPI

| Pin | Signal       | Volt  |
| --- | ------------ | ----- |
| 1   | `VCC`        | +5V   |
| 2   | `SPI_SCK`    | +3.3V |
| 3   | `SPI_MISO`   | +3.3V |
| 4   | `SPI_MOSI`   | +3.3V |
| 5   | `SPI_CS1`    | +3.3V |
| 6   | `SPI_CS2`    | +3.3V |
| 7   | `SPI_SYNC`   | +3.3V |
| 8   | `SPI_DRDY1`  | +3.3V |
| 9   | `SPI_DRDY2`  | +3.3V |
| 10  | `SPI_nRESET` | +3.3V |
| 11  | `GND`        | GND   |

### DSM

| Pin | Signal             | Volt  |
| --- | ------------------ | ----- |
| 1   | `VDD_3V3_SPEKTRUM` | +3.3V |
| 2   | `GND`              | GND   |
| 3   | DSM/Spektrum in    | +3.3V |

### I2C

| Pin | Signal     | Volt  |
| --- | ---------- | ----- |
| 1   | `VCC`      | +5V   |
| 2   | SCL (I2C6) | +3.3V |
| 3   | SDA (I2C6) | +3.3V |
| 4   | `GND`      | GND   |

### AD & IO

| Pin | Signal           | Volt       |
| --- | ---------------- | ---------- |
| 1   | `VCC`            | +5V        |
| 2   | `FMU_CAP`        | +3.3V      |
| 3   | `FMU_BOOTLOADER` | +3.3V      |
| 4   | `FMU_RST_REQ`    | +3.3V      |
| 5   | `NARMED`         | +3.3V      |
| 6   | `ADC1_3V3`       | 0 to 3.3 V |
| 7   | `ADC1_6V6`       | 0 to 6.6 V |
| 8   | `GND`            | GND        |

Pin 2, `FMU_CAP`, is the [camera capture pin](../camera/fc_connected_camera.md#camera-capture-configuration).
Pin 7 shares an ADC channel with the `VDD_SERVO` measurement.
Use only one of the two.

### NFC

| Pin | Signal | Volt |
| --- | ------ | ---- |
| 1   | `LB`   | coil |
| 2   | `LA`   | coil |

The port connects an NFC antenna coil to the secure element on the baseboard.

## Serial Port Mapping

| UART     | Device     | Port        |
| -------- | ---------- | ----------- |
| LPUART1  | /dev/ttyS0 | DEBUG       |
| LPUART3  | /dev/ttyS1 | GPS1        |
| LPUART4  | /dev/ttyS2 | TELEM1      |
| LPUART5  | /dev/ttyS3 | GPS2        |
| LPUART6  | /dev/ttyS4 | RC IN / AUX |
| LPUART8  | /dev/ttyS5 | TELEM2      |
| LPUART10 | /dev/ttyS6 | TELEM3      |
| LPUART11 | /dev/ttyS7 | UART & I2C  |

## Radio Control {#radio_control}

The ports and protocols are:

- `RC IN / AUX` position 2: SBUS/PPM
- `DSM`: Spektrum/DSM

The two ports share one input. Connect a receiver to one port only.

## Building Firmware

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
make bearmetal_karu-vmu_default
```

## Debug Port {#debug_port}

The [PX4 System Console](../debug/system_console.md) and the [SWD interface](../debug/swd_debug.md) use the `DEBUG` port.
The pinout and connector comply with the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) interface (JST SH 1 mm pitch, 10 pins).

| Pin | Signal           | Volt  |
| --- | ---------------- | ----- |
| 1   | `FMU_VDD_3V3`    | +3.3V |
| 2   | `FMU_USART_TX`   | +3.3V |
| 3   | `FMU_USART_RX`   | +3.3V |
| 4   | `FMU_SWD_IO`     | +3.3V |
| 5   | `FMU_SWD_CK`     | +3.3V |
| 6   | `SPI6_MOSI`      | +3.3V |
| 7   | `NFC_GPIO`       | +3.3V |
| 8   | `GPIO_EMC_B2_12` | +3.3V |
| 9   | `FMU_nRST`       | +3.3V |
| 10  | `GND`            | GND   |

## Further info

- [Karu documentation](https://bearmetal.help/karu/01/) (Bear Metal)
- [Update Pixhawk 6X-RT Bootloader](../advanced_config/bootloader_update_v6xrt.md)
- [Pixhawk Autopilot v6X-RT Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-020%20Pixhawk%20Autopilot%20v6X-RT%20Standard.pdf)
- [Pixhawk Autopilot Bus Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-010%20Pixhawk%20Autopilot%20Bus%20Standard.pdf)
- [Pixhawk Connector Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-009%20Pixhawk%20Connector%20Standard.pdf)
