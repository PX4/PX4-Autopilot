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

PX4 runs one estimator instance for each IMU by default ([EKF2_MULTI_IMU](../advanced_config/parameter_reference.md#EKF2_MULTI_IMU) is `3`, [SENS_IMU_MODE](../advanced_config/parameter_reference.md#SENS_IMU_MODE) is `0`) and selects the instance to use.
See [Running Multiple EKF Instances](../advanced_config/tuning_the_ecl_ekf.md#running-multiple-ekf-instances).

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

Order from the [Karu product page](https://bearmetal.eu/products/karu-vm/). Karu comes to the [Bear Metal shop](https://bearmetal.shop/) soon.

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

The `MCU pin` column names the i.MX RT1176 pad, and the `PX4 definition` column names the pin definition in the board source
(`boards/bearmetal/karu-vmu/nuttx-config/include/board.h` and `boards/bearmetal/karu-vmu/src/board_config.h`).
A `-` means that PX4 does not define the pin: it is a supply pin, or a pin with a fixed MCU function.

### POWER1, POWER2

| Pin | Signal  | Volt  |
| --- | ------- | ----- |
| 1   | `VDD5V` | +5V   |
| 2   | `VDD5V` | +5V   |
| 3   | `SCL`   | +3.3V |
| 4   | `SDA`   | +3.3V |
| 5   | `GND`   | GND   |
| 6   | `GND`   | GND   |

| Port     | Bus  | SCL                              | SDA                              |
| -------- | ---- | -------------------------------- | -------------------------------- |
| `POWER1` | I2C1 | `GPIO_AD_08` (`GPIO_LPI2C1_SCL`) | `GPIO_AD_09` (`GPIO_LPI2C1_SDA`) |
| `POWER2` | I2C2 | `GPIO_AD_18` (`GPIO_LPI2C2_SCL`) | `GPIO_AD_19` (`GPIO_LPI2C2_SDA`) |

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

The outputs are defined in `boards/bearmetal/karu-vmu/src/timer_config.cpp`:

| Output     | MCU pin          | Timer    | Submodule |
| ---------- | ---------------- | -------- | --------- |
| `FMU_CH1`  | `GPIO_EMC_B1_23` | FlexPWM1 | 0         |
| `FMU_CH2`  | `GPIO_EMC_B1_25` | FlexPWM1 | 1         |
| `FMU_CH3`  | `GPIO_EMC_B1_27` | FlexPWM1 | 2         |
| `FMU_CH4`  | `GPIO_EMC_B1_06` | FlexPWM2 | 0         |
| `FMU_CH5`  | `GPIO_EMC_B1_08` | FlexPWM2 | 1         |
| `FMU_CH6`  | `GPIO_EMC_B1_10` | FlexPWM2 | 2         |
| `FMU_CH7`  | `GPIO_EMC_B1_19` | FlexPWM2 | 3         |
| `FMU_CH8`  | `GPIO_EMC_B1_29` | FlexPWM3 | 0         |
| `FMU_CH9`  | `GPIO_EMC_B1_31` | FlexPWM3 | 1         |
| `FMU_CH10` | `GPIO_EMC_B1_21` | FlexPWM3 | 3         |
| `FMU_CH11` | `GPIO_EMC_B1_00` | FlexPWM4 | 0         |
| `FMU_CH12` | `GPIO_EMC_B1_02` | FlexPWM4 | 1         |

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

| Port     | UART     | TX                | RX                | CTS               | RTS               |
| -------- | -------- | ----------------- | ----------------- | ----------------- | ----------------- |
| `TELEM1` | LPUART4  | `GPIO_DISP_B1_06` | `GPIO_DISP_B1_04` | `GPIO_DISP_B1_05` | `GPIO_DISP_B1_07` |
| `TELEM2` | LPUART8  | `GPIO_AD_02`      | `GPIO_AD_03`      | `GPIO_AD_04`      | `GPIO_AD_05`      |
| `TELEM3` | LPUART10 | `GPIO_AD_15`      | `GPIO_AD_33`      | `GPIO_AD_34`      | `GPIO_AD_35`      |

The PX4 definitions are `GPIO_LPUART<n>_TX`, `GPIO_LPUART<n>_RX`, `GPIO_LPUART<n>_CTS` and `GPIO_LPUART<n>_RTS`.

Pin 1 of `TELEM1` is on `VDD_5V_HIPOWER`.
Pin 1 of `TELEM2` and `TELEM3` is on `VDD_5V_PERIPH`.

### CAN1, CAN2, CAN3

| Pin | Signal | Volt  |
| --- | ------ | ----- |
| 1   | `VCC`  | +5V   |
| 2   | CAN H  | +3.3V |
| 3   | CAN L  | +3.3V |
| 4   | `GND`  | GND   |

Each port has a CAN transceiver between the MCU and the connector:

| Port   | Controller | TX                                  | RX                                  |
| ------ | ---------- | ----------------------------------- | ----------------------------------- |
| `CAN1` | FLEXCAN1   | `GPIO_AD_06` (`GPIO_FLEXCAN1_TX`)   | `GPIO_AD_07` (`GPIO_FLEXCAN1_RX`)   |
| `CAN2` | FLEXCAN2   | `GPIO_AD_00` (`GPIO_FLEXCAN2_TX`)   | `GPIO_AD_01` (`GPIO_FLEXCAN2_RX`)   |
| `CAN3` | FLEXCAN3   | `GPIO_LPSR_00` (`GPIO_FLEXCAN3_TX`) | `GPIO_LPSR_01` (`GPIO_FLEXCAN3_RX`) |

### T1-ETH

| Pin | Signal  | Volt         |
| --- | ------- | ------------ |
| 1   | `TRX_P` | differential |
| 2   | `TRX_N` | differential |

The MCU connects to the PHY with RMII:

| RMII signal      | MCU pin           | PX4 definition         |
| ---------------- | ----------------- | ---------------------- |
| TX data 0        | `GPIO_DISP_B1_09` | `GPIO_ENET2_TX_DATA00` |
| TX data 1        | `GPIO_DISP_B1_08` | `GPIO_ENET2_TX_DATA01` |
| TX enable        | `GPIO_DISP_B1_10` | `GPIO_ENET2_TX_EN`     |
| Reference clock  | `GPIO_DISP_B1_11` | `GPIO_ENET2_TX_CLK`    |
| RX data 0        | `GPIO_EMC_B2_15`  | `GPIO_ENET2_RX_DATA00` |
| RX data 1        | `GPIO_EMC_B2_16`  | `GPIO_ENET2_RX_DATA01` |
| RX enable        | `GPIO_DISP_B1_00` | `GPIO_ENET2_RX_EN`     |
| RX error         | `GPIO_DISP_B1_01` | `GPIO_ENET2_RX_ER`     |
| MDIO             | `GPIO_EMC_B2_20`  | `GPIO_ENET2_MDIO`      |
| MDC              | `GPIO_EMC_B2_19`  | `GPIO_ENET2_MDC`       |
| PHY interrupt    | `GPIO_DISP_B2_09` | `GPIO_ETH_PHY_nINT`    |
| PHY power enable | `GPIO_DISP_B2_08` | `GPIO_ETH_POWER_EN`    |

100BASE-T1 uses one twisted pair for the two directions.
The PHY is the master, so the link partner must be the slave.
A computer with a standard RJ45 port needs a 100BASE-T1 to 100BASE-TX media converter.

### UART & I2C

| Pin | Signal     | Volt  | MCU pin          | PX4 definition     |
| --- | ---------- | ----- | ---------------- | ------------------ |
| 1   | `VCC`      | +5V   | -                | -                  |
| 2   | TX (out)   | +3.3V | `GPIO_LPSR_04`   | `GPIO_LPUART11_TX` |
| 3   | RX (in)    | +3.3V | `GPIO_LPSR_05`   | `GPIO_LPUART11_RX` |
| 4   | SCL (I2C6) | +3.3V | `GPIO_LPSR_07`   | `GPIO_LPI2C6_SCL`  |
| 5   | SDA (I2C6) | +3.3V | `GPIO_LPSR_06`   | `GPIO_LPI2C6_SDA`  |
| 6   | `NFC_GPIO` | +3.3V | `GPIO_EMC_B1_04` | `GPIO_NFC_GPIO`    |
| 7   | `GND`      | GND   | -                | -                  |

### USB Header

| Pin | Signal | Volt         | MCU pin         | PX4 definition |
| --- | ------ | ------------ | --------------- | -------------- |
| 1   | `VBUS` | +5V          | `USB_OTG1_VBUS` | -              |
| 2   | DM     | differential | `USB_OTG1_DN`   | -              |
| 3   | DP     | differential | `USB_OTG1_DP`   | -              |
| 4   | `GND`  | GND          | -               | -              |

The header has the same signals as the USB-C receptacle.
Use only one of the two.

### GPS1

| Pin | Signal              | Volt     | MCU pin          | PX4 definition                |
| --- | ------------------- | -------- | ---------------- | ----------------------------- |
| 1   | `VCC`               | +5V      | -                | -                             |
| 2   | TX (out)            | +3.3V    | `GPIO_AD_30`     | `GPIO_LPUART3_TX`             |
| 3   | RX (in)             | +3.3V    | `GPIO_AD_31`     | `GPIO_LPUART3_RX`             |
| 4   | SCL (I2C1)          | +3.3V    | `GPIO_AD_08`     | `GPIO_LPI2C1_SCL`             |
| 5   | SDA (I2C1)          | +3.3V    | `GPIO_AD_09`     | `GPIO_LPI2C1_SDA`             |
| 6   | `SAFETY_SWITCH`     | +3.3V    | `GPIO_EMC_B1_24` | `GPIO_SAFETY_SWITCH_IN`       |
| 7   | `SAFETY_SWITCH_LED` | +3.3V    | `GPIO_EMC_B1_03` | `GPIO_nSAFETY_SWITCH_LED_OUT` |
| 8   | `VDD_3V3`           | +3.3V    | -                | -                             |
| 9   | `BUZZER`            | 0 to 5 V | `GPIO_EMC_B2_09` | `GPIO_BUZZER_1`               |
| 10  | `GND`               | GND      | -                | -                             |

Connect the buzzer between pin 9 and a 5 V pin.
Pin 9 switches to GND to sound the buzzer.

### GPS2

| Pin | Signal     | Volt  | MCU pin      | PX4 definition    |
| --- | ---------- | ----- | ------------ | ----------------- |
| 1   | `VCC`      | +5V   | -            | -                 |
| 2   | TX (out)   | +3.3V | `GPIO_AD_28` | `GPIO_LPUART5_TX` |
| 3   | RX (in)    | +3.3V | `GPIO_AD_29` | `GPIO_LPUART5_RX` |
| 4   | SCL (I2C2) | +3.3V | `GPIO_AD_18` | `GPIO_LPI2C2_SCL` |
| 5   | SDA (I2C2) | +3.3V | `GPIO_AD_19` | `GPIO_LPI2C2_SDA` |
| 6   | `GND`      | GND   | -            | -                 |

Pin 1 is on `VDD_5V_HIPOWER`.

### SPI

| Pin | Signal       | Volt  | MCU pin          | PX4 definition                  |
| --- | ------------ | ----- | ---------------- | ------------------------------- |
| 1   | `VCC`        | +5V   | -                | -                               |
| 2   | `SPI_SCK`    | +3.3V | `GPIO_LPSR_10`   | `GPIO_LPSPI6_SCK`               |
| 3   | `SPI_MISO`   | +3.3V | `GPIO_LPSR_12`   | `GPIO_LPSPI6_MISO`              |
| 4   | `SPI_MOSI`   | +3.3V | `GPIO_LPSR_11`   | `GPIO_LPSPI6_MOSI`              |
| 5   | `SPI_CS1`    | +3.3V | `GPIO_LPSR_09`   | `px4_spi_buses` (`src/spi.cpp`) |
| 6   | `SPI_CS2`    | +3.3V | `GPIO_LPSR_08`   | `px4_spi_buses` (`src/spi.cpp`) |
| 7   | `SPI_SYNC`   | +3.3V | `GPIO_EMC_B1_18` | `GPIO_SPIX_SYNC`                |
| 8   | `SPI_DRDY1`  | +3.3V | `GPIO_EMC_B1_05` | `GPIO_SPI6_DRDY1_EXTERNAL1`     |
| 9   | `SPI_DRDY2`  | +3.3V | `GPIO_EMC_B1_07` | `GPIO_SPI6_DRDY2_EXTERNAL1`     |
| 10  | `SPI_nRESET` | +3.3V | `GPIO_EMC_B1_11` | `GPIO_SPI6_nRESET_EXTERNAL1`    |
| 11  | `GND`        | GND   | -                | -                               |

### DSM

| Pin | Signal             | Volt  |
| --- | ------------------ | ----- |
| 1   | `VDD_3V3_SPEKTRUM` | +3.3V |
| 2   | `GND`              | GND   |
| 3   | DSM/Spektrum in    | +3.3V |

### I2C

| Pin | Signal     | Volt  | MCU pin        | PX4 definition    |
| --- | ---------- | ----- | -------------- | ----------------- |
| 1   | `VCC`      | +5V   | -              | -                 |
| 2   | SCL (I2C6) | +3.3V | `GPIO_LPSR_07` | `GPIO_LPI2C6_SCL` |
| 3   | SDA (I2C6) | +3.3V | `GPIO_LPSR_06` | `GPIO_LPI2C6_SDA` |
| 4   | `GND`      | GND   | -              | -                 |

### AD & IO

| Pin | Signal           | Volt       | MCU pin          | PX4 definition        |
| --- | ---------------- | ---------- | ---------------- | --------------------- |
| 1   | `VCC`            | +5V        | -                | -                     |
| 2   | `FMU_CAP`        | +3.3V      | `GPIO_EMC_B1_20` | `GPIO_FMU_CAP1`       |
| 3   | `FMU_BOOTLOADER` | +3.3V      | -                | -                     |
| 4   | `FMU_RST_REQ`    | +3.3V      | -                | -                     |
| 5   | `NARMED`         | +3.3V      | `GPIO_EMC_B1_17` | `GPIO_nARMED`         |
| 6   | `ADC1_3V3`       | 0 to 3.3 V | `GPIO_AD_16`     | `ADC_ADC_3V3_CHANNEL` |
| 7   | `ADC1_6V6`       | 0 to 6.6 V | `GPIO_AD_14`     | `ADC_ADC_6V6_CHANNEL` |
| 8   | `GND`            | GND        | -                | -                     |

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

The RC signals of the MCU are:

| Input                                         | MCU pin          | PX4 definition                   |
| --------------------------------------------- | ---------------- | -------------------------------- |
| Serial RC (SBUS, DSM), single wire on LPUART6 | `GPIO_EMC_B1_40` | `GPIO_LPUART6_TX`                |
| PPM                                           | `GPIO_EMC_B1_09` | `GPIO_PPM_IN`                    |
| `VDD_3V3_SPEKTRUM` enable                     | `GPIO_EMC_B1_38` | `GPIO_VDD_3V3_SPEKTRUM_POWER_EN` |

## Building Firmware

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
make bearmetal_karu-vmu_default
```

## Bootloader

The Karu VMU has its own bootloader, with board ID 63 and the USB product string `Bear Metal BL Karu VMU`.
The bootloader accepts only firmware with the same board ID, which is `bearmetal_karu-vmu` firmware.

To build the bootloader:

```sh
make bearmetal_karu-vmu_bootloader
```

The output is `build/bearmetal_karu-vmu_bootloader/bearmetal_karu-vmu_bootloader.bin`.
A prebuilt binary is in the PX4 source tree: `boards/bearmetal/karu-vmu/extras/bearmetal_karu-vmu_bootloader.bin`.

To write the bootloader over USB, do the procedure in [Bootloader Update Pixhawk V6X-RT via USB](../advanced_config/bootloader_update_v6xrt.md).
Use the Karu bootloader binary in place of `px4_fmu-v6xrt_bootloader.bin`.
The procedure erases the flash, so upload the `bearmetal_karu-vmu` firmware after it.

::: warning
Do not write the `px4_fmu-v6xrt` bootloader to a Karu VMU.
That bootloader has board ID 35, and the board then accepts only `px4_fmu-v6xrt` firmware.
:::

## Debug Port {#debug_port}

The [PX4 System Console](../debug/system_console.md) and the [SWD interface](../debug/swd_debug.md) use the `DEBUG` port.
The pinout and connector comply with the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) interface (JST SH 1 mm pitch, 10 pins).

| Pin | Signal           | Volt  | MCU pin           | PX4 definition        |
| --- | ---------------- | ----- | ----------------- | --------------------- |
| 1   | `FMU_VDD_3V3`    | +3.3V | -                 | -                     |
| 2   | `FMU_USART_TX`   | +3.3V | `GPIO_DISP_B1_02` | `GPIO_LPUART1_TX`     |
| 3   | `FMU_USART_RX`   | +3.3V | `GPIO_DISP_B1_03` | `GPIO_LPUART1_RX`     |
| 4   | `FMU_SWD_IO`     | +3.3V | -                 | -                     |
| 5   | `FMU_SWD_CK`     | +3.3V | -                 | -                     |
| 6   | `SPI6_MOSI`      | +3.3V | `GPIO_LPSR_11`    | `GPIO_LPSPI6_MOSI`    |
| 7   | `NFC_GPIO`       | +3.3V | `GPIO_EMC_B1_04`  | `GPIO_NFC_GPIO`       |
| 8   | `GPIO_EMC_B2_12` | +3.3V | `GPIO_EMC_B2_12`  | `GPIO_GPIO_EMC_B2_12` |
| 9   | `FMU_nRST`       | +3.3V | -                 | -                     |
| 10  | `GND`            | GND   | -                 | -                     |

## Further info

- [Karu documentation](https://bearmetal.help/karu/01/) (Bear Metal)
- [Pixhawk Autopilot v6X-RT Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-020%20Pixhawk%20Autopilot%20v6X-RT%20Standard.pdf)
- [Pixhawk Autopilot Bus Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-010%20Pixhawk%20Autopilot%20Bus%20Standard.pdf)
- [Pixhawk Connector Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-009%20Pixhawk%20Connector%20Standard.pdf)
