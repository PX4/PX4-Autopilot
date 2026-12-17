# Allocortech Atlas Flight Computer

<Badge type="tip" text="main (PX4 v2.0)" />

::: warning
PX4 does not manufacture this (or any) autopilot.
Contact the [manufacturer](https://allocor.tech) for hardware support or compliance issues.
:::

The [Atlas Flight Computer](https://www.allocor.tech/atlas-product-page) is a USA-built, low-cost, ruggedised flight computer manufactured by Allocortech, based on the [Pixhawk FMUv6X open source standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-012%20Pixhawk%20Autopilot%20v6X%20Standard.pdf).
In addition to the flight management unit (FMU), it integrates a Linux mission computer, air data sensors, a 5-port Ethernet switch, and an internal GPS in a single enclosure.

It offers a wide variety of interfaces including RS-232, RS-422, CAN, Ethernet and PWM, allowing it to handle both flight and payload management.

![Allocortech Atlas Flight Computer, top view showing the J1 and J2 D-Sub connectors, J3 SMA connector, pressure ports and mounting flanges](../../assets/flight_controller/allocortech_atlas/atlas_top_sma_flanges.png) ![Allocortech Atlas Flight Computer, isometric view of the enclosure and connectors](../../assets/flight_controller/allocortech_atlas/atlas_isometric.png)

::: info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Specifications {#specifications}

### Processor {#processor}

- **Main FMU processor:** STM32H753II (Arm Cortex-M7, 480MHz, 2MB flash, 1MB RAM)
- **IO processor:** STM32F103
- **Mission computer:** [Toradex Verdin](https://www.toradex.com/computer-on-modules/verdin-arm-family) System on Module running Linux
  - Verdin AM62, 2GB RAM, 16GB eMMC

### Sensors {#sensors}

- **IMU:** [Bosch BMI088](https://www.bosch-sensortec.com/en/products/motion-sensors/imus/bmi088/) (SPI3), [InvenSense ICM-42688-P](https://invensense.tdk.com/products/motion-tracking/6-axis/icm-42688-p/) (SPI2), [InvenSense IIM-42652](https://invensense.tdk.com/products/motion-tracking/6-axis/iim-42652/) industrial IMU (SPI4)
- **Magnetometer:** [Bosch BMM350](https://www.bosch-sensortec.com/en/products/motion-sensors/magnetometers/bmm350) (I2C4)
- **Barometer and differential pressure:** Amphenol [AUAV-L30D](https://www.allsensors.com/hubfs/Product-Data-Sheets/DS-432.pdf) (static and pitot ports), on the [Wasp](#wasp_configuration) over DroneCAN
- **GPS:** internal u-blox MAX-M10S

The three IMUs are on separate SPI buses for sensor redundancy.

### Other Features

- Integrated 5-port Ethernet switch
- Two redundant, prioritised power inputs
- E-fused power outputs
- Sensor heater
- Internal buzzer

::: warning
The Atlas does not have heater over-temperature protection, and the heater can overheat the FMU.
The heater is controlled by PX4, and is off by default.
If you enable it by setting [SENS_EN_THERMAL](../advanced_config/parameter_reference.md#SENS_EN_THERMAL) to `1`, PX4 regulates the temperature to [HEATER1_TEMP](../advanced_config/parameter_reference.md#HEATER1_TEMP) (55°C by default).
Contact Allocortech for details.
:::

### Part Number {#part_number}

This page describes the Atlas part number `100-0104-002`, which is the standard production configuration.

### Architecture {#architecture}

The Atlas combines three systems in one enclosure: the FMU, the mission computer and the Wasp sensor hub.
They are connected by an internal Ethernet switch and share a common power supply.

![Atlas system architecture block diagram](../../assets/flight_controller/allocortech_atlas/atlas_system_architecture.png)

- **Mission computer:** connected to the FMU by the `TELEM2` serial link and the internal Ethernet switch.
- **Wasp:** a sensor hub on the `CAN2` bus.
  It provides the air data sensors, switches the output loads, monitors the input and system voltages, and selects between the internal and external GPS.
  It holds the [DroneCAN](../dronecan/index.md) configuration for the Atlas, so its parameters can be adjusted over CAN (see [Wasp Configuration](#wasp_configuration)).

### Interfaces {#interfaces}

- **RS-232:** 4 (`GPS1`, `TELEM3`, `TELEM4` (labelled `FREE-232`), and the mission computer's `TORADEX-232`)
- **RS-422:** 2 (`TELEM1` and `GPS2`, both terminated)
- **I2C:** internal only: I2C3 (ADS1115 ADC) and I2C4 (magnetometer). There is no external I2C port.
- **SPI:** internal only: SPI2-4 (IMUs) and SPI5 (FRAM)
- **CAN:** 2
- **PWM out:** 12
  - `PWM_OUT_1`-`8`: I/O processor (PX4 `MAIN` outputs)
  - `PWM_OUT_9`-`12`: FMU (PX4 `AUX` outputs)
- **General purpose out:** 6
  - `GPO_1`-`4`: FMU, PX4 `AUX` 5-8 (PWM capable)
- **General purpose in:** 6
- **Analog in (0-5V):** 4
- **5V, 500mA out:** 2
- **28V (nominal), 2A out:** 2 (not regulated; follows the input voltage)
- **Ethernet:** internal 5-port switch connecting the FMU (10/100Mb/s), the mission computer (1Gb/s) and three external ports (one 1Gb/s, two 10/100Mb/s)
- **PX4IO/RC control signals:** 7
- **RC input:** through the I/O processor (see [Radio Control](#radio_control))
- **GPS 1PPS in:** 1
- **USB:** 2 (FMU and mission computer, on `J2`)
- **Storage (FMU):** 32GB eMMC
- **Storage (Mission computer):** 128GB eMMC
- **Parameter storage:** FM25V02A FRAM

### Electrical Data {#electrical_data}

- **Input voltage:** 9-36V (28V nominal)
- **Power consumption:** <20W, varies with configuration
- **Power monitoring:** none reported to PX4 (see [Power](#power))

| Parameter                             | Min   | Nom  | Max    | Unit |
| ------------------------------------- | ----- | ---- | ------ | ---- |
| Input voltage                         | 9     | 28   | 36     | V    |
| Input current (Vin = 28V, loads off)  |       |      | 0.72   | A    |
| Input current (Vin = 28V, loads on)   |       |      | 4.9    | A    |
| Input current (Vin = 9V, loads off)   |       |      | 2.2    | A    |
| Input current (Vin = 9V, loads on)    |       |      | 6.8    | A    |
| Input power (loads off)               |       |      | 20     | W    |
| Input power (loads on)                |       |      | 170    | W    |
| Heater current                        |       | 1.1  |        | A    |
| PWM output voltage                    | 0     |      | 5      | V    |
| PWM output impedance                  |       | 150  |        | Ω    |
| GPO voltage                           | 0     |      | 5      | V    |
| GPO impedance                         |       | 150  |        | Ω    |
| GPI V<sub>IH</sub>                    | 3     | 5    | 50     | V    |
| GPI V<sub>IL</sub>                    | 0     | 2    |        | V    |
| GPI impedance (constant current sink) | >1000 |      |        | Ω    |
| ADC input voltage                     | 0     |      | 5      | V    |
| `+5V_OUT-x` current                   |       | 500  | 750\*  | mA   |
| `+28V_OUT-x` current                  |       | 2000 | 3000\* | mA   |

\*E-fuse setpoint. Not recommended to exceed the nominal value.

::: warning
The E-fuses are set above the rated current limit.
Do not exceed the rated limit.
:::

### Mechanical Data {#mechanical_data}

- **Dimensions:** 6.5 x 3.82 x 1.47in (165 x 97 x 37mm), including the mounting flanges and the `J3` SMA connector
- **Mounting hole spacing:** 6.10 x 2.95in (155 x 75mm), 4 x Ø0.17in (4.3mm) through holes
- **Weight:** approx. 386g (with enclosure)
- **Operating temperature:** -20°C to 71°C
- **Storage temperature:** -40°C to 85°C

![Atlas dimensions in inches (6.50 x 3.82 x 1.47)](../../assets/flight_controller/allocortech_atlas/atlas_dimensions.png)

![Atlas mounting interface: four 0.17in through holes](../../assets/flight_controller/allocortech_atlas/atlas_mounting.png)

## Where to Buy {#store}

Contact [Allocortech](https://www.allocor.tech/contact) (US).

## Pinouts {#pinouts}

| Connector | Description                                  | Type                                                   |
| --------- | -------------------------------------------- | ------------------------------------------------------ |
| `J1`      | PWM, serial comms, GPIO                      | DD78S3S600X (78-pin D-Sub, socket); mate DD78M00000/AA |
| `J2`      | Power in/out, Ethernet, CAN, USB, RC-IO, ADC | DD78M3S600X (78-pin D-Sub, pin); mate DD78S00000/AA    |
| `J3`      | GPS antenna                                  | SMA female                                             |

![78-pin high-density D-Sub connector face](../../assets/flight_controller/allocortech_atlas/atlas_db78_connector.png)

### J1: GPIO and Serial Comms

| Pin   | Name              | Origin           | Voltage | Notes                              |
| ----- | ----------------- | ---------------- | ------- | ---------------------------------- |
| 1-8   | `PWM_OUT_1`-`8`   | I/O processor    | 0-5V    | PX4 `MAIN` 1-8                     |
| 9-12  | `PWM_OUT_9`-`12`  | FMU              | 0-5V    | PX4 `AUX` 1-4                      |
| 13-16 | `GPO_1`-`4`       | FMU              | 0-5V    | PX4 `AUX` 5-8 (PWM capable)        |
| 17-18 | `GPO_5`-`6`       | Mission computer | 0-5V    |                                    |
| 19    | `FREE-232-TX`     | FMU              | RS-232  | `TELEM4` in PX4                    |
| 20    | `FREE-232-RX`     | FMU              | RS-232  | `TELEM4` in PX4                    |
| 21-39 | `GND`             |                  |         |                                    |
| 40-45 | `GPI_1`-`6`       | Mission computer | 0-50V   |                                    |
| 46    | `TELEM3-232-TX`   | FMU              | RS-232  |                                    |
| 47    | `TELEM3-232-RX`   | FMU              | RS-232  |                                    |
| 48    | `GPS1-232-TX`     | FMU              | RS-232  |                                    |
| 49    | `GPS1-232-RX`     | FMU              | RS-232  |                                    |
| 50    | `TORADEX-232-TX`  | Mission computer | RS-232  |                                    |
| 51    | `TORADEX-232-RX`  | Mission computer | RS-232  |                                    |
| 52    | `TELEM1-422-TX_P` | FMU              | RS-422  |                                    |
| 53    | `TELEM1-422-TX_N` | FMU              | RS-422  |                                    |
| 54    | `TELEM1-422-RX_P` | FMU              | RS-422  |                                    |
| 55    | `TELEM1-422-RX_N` | FMU              | RS-422  |                                    |
| 56    | `GPS2-422-TX_P`   | FMU              | RS-422  |                                    |
| 57    | `GPS2-422-TX_N`   | FMU              | RS-422  |                                    |
| 58    | `GPS2-422-RX_P`   | FMU              | RS-422  |                                    |
| 59    | `GPS2-422-RX_N`   | FMU              | RS-422  |                                    |
| 60-66 | `GND`             |                  |         |                                    |
| 67    | `H_MCU_Recovery`  | Wasp             |         | Reserved for factory use           |
| 68    | `GND`             |                  |         |                                    |
| 69    | `H_EEPROM_1WIRE`  | Wasp             |         | Reserved for factory use           |
| 70    | `GND`             |                  |         |                                    |
| 71    | RFU               |                  |         | Reserved for future use            |
| 72    | `GND`             |                  |         |                                    |
| 73-75 | RFU               |                  |         | Reserved for future use            |
| 76    | `GPS_PPS_P`       |                  | LVDS    | 1PPS input from external GPS, LVDS |
| 77    | `GPS_PPS_N`       |                  | LVDS    | 1PPS input from external GPS, LVDS |
| 78    | `GND`             |                  |         |                                    |

### J2: Power, Ethernet, CAN

| Pin   | Name                 | Origin           | Voltage  | Notes                                                    |
| ----- | -------------------- | ---------------- | -------- | -------------------------------------------------------- |
| 1     | `ETH1_A_P`           | Ethernet switch  | Ethernet | 1Gb/s port                                               |
| 2     | `ETH1_A_N`           | Ethernet switch  | Ethernet |                                                          |
| 3     | `ETH1_B_P`           | Ethernet switch  | Ethernet |                                                          |
| 4     | `ETH1_B_N`           | Ethernet switch  | Ethernet |                                                          |
| 5     | `ETH1_C_P`           | Ethernet switch  | Ethernet |                                                          |
| 6     | `ETH1_C_N`           | Ethernet switch  | Ethernet |                                                          |
| 7     | `ETH1_D_N`           | Ethernet switch  | Ethernet |                                                          |
| 8     | `ETH1_D_P`           | Ethernet switch  | Ethernet |                                                          |
| 9     | `ETH2_TX_P`          | Ethernet switch  | Ethernet | 10/100Mb/s port                                          |
| 10    | `ETH2_TX_N`          | Ethernet switch  | Ethernet |                                                          |
| 11    | `ETH2_RX_N`          | Ethernet switch  | Ethernet |                                                          |
| 12    | `ETH2_RX_P`          | Ethernet switch  | Ethernet |                                                          |
| 13    | `ETH3_RX_N`          | Ethernet switch  | Ethernet | 10/100Mb/s port                                          |
| 14    | `ETH3_RX_P`          | Ethernet switch  | Ethernet |                                                          |
| 15    | `ETH3_TX_N`          | Ethernet switch  | Ethernet |                                                          |
| 16    | `ETH3_TX_P`          | Ethernet switch  | Ethernet |                                                          |
| 17    | `GND`                |                  |          |                                                          |
| 18    | `CAN1_N`             |                  | CAN      |                                                          |
| 19    | `CAN1_P`             |                  | CAN      |                                                          |
| 20    | `GND`                |                  |          |                                                          |
| 21    | `+5V_OUT-A`          |                  | 5V       | 500mA max recommended, 750mA E-fuse                      |
| 22    | `GND`                |                  |          |                                                          |
| 23    | `+5V_OUT-B`          |                  | 5V       | 500mA max recommended, 750mA E-fuse                      |
| 24    | `GND`                |                  |          |                                                          |
| 25    | `+28V_OUT-A`         |                  | 9-36V    | 2A max recommended, 3A E-fuse                            |
| 26    | `GND`                |                  |          |                                                          |
| 27    | `+28V_OUT-B`         |                  | 9-36V    | 2A max recommended, 3A E-fuse                            |
| 28    | `GND`                |                  |          |                                                          |
| 29    | `F_USB_P`            | FMU              | USB      |                                                          |
| 30    | `F_USB_N`            | FMU              | USB      |                                                          |
| 31    | `F_USB_VBUS`         | FMU              | 5V       | USB power for all processors (`F_VBUS_SENSE` in the ICD) |
| 32    | `GND`                |                  |          |                                                          |
| 33    | `T_USB1_VBUS`        | Mission computer | 5V       |                                                          |
| 34    | `T_USB1_ID`          | Mission computer |          |                                                          |
| 35    | `T_USB1_D_P`         | Mission computer | USB      |                                                          |
| 36    | `T_USB1_D_N`         | Mission computer | USB      |                                                          |
| 37-39 | `GND`                |                  |          |                                                          |
| 40-43 | `VIN-A`              |                  | 9-36V    | Primary power input                                      |
| 44-47 | `GND`                |                  |          | Input power ground                                       |
| 48-51 | `VIN-B`              |                  | 9-36V    | Backup power input                                       |
| 52    | `GND`                |                  |          |                                                          |
| 53    | `F_FMU_SAFETY_IN`    | FMU              |          |                                                          |
| 54    | `F_FMU_nSAFETY_LED`  | FMU              |          |                                                          |
| 55    | `F_IO_VDD_SERVO1`    | I/O processor    | 0-9.9V   | Servo rail voltage sense input                           |
| 56    | `F_DSM_INPUT`        | I/O processor    |          |                                                          |
| 57    | `F_RC_INPUT`         | I/O processor    |          |                                                          |
| 58    | `F_SBUS_OUT_RSSI_IN` | I/O processor    |          |                                                          |
| 59    | `F_nARMED`           | FMU              |          |                                                          |
| 60-63 | `VIN-A`              |                  | 9-36V    | Primary power input                                      |
| 64-67 | `GND`                |                  |          | Input power ground                                       |
| 68-71 | `VIN-B`              |                  | 9-36V    | Backup power input                                       |
| 72    | `GND`                |                  |          |                                                          |
| 73    | `CAN2_N`             |                  | CAN      | Shared with the Wasp                                     |
| 74    | `CAN2_P`             |                  | CAN      | Shared with the Wasp                                     |
| 75-78 | `ADC_IN0`-`3`        | FMU              | 0-5V     |                                                          |

### J3: GPS Antenna

| Pin  | Name  | Notes                                  |
| ---- | ----- | -------------------------------------- |
| Ring | `GND` |                                        |
| Pin  | `RF`  | Optional 3.3V bias for active antennas |

## Power {#power}

The Atlas has two power inputs, `VIN-A` (primary) and `VIN-B` (backup).
It runs from `VIN-A` when it is present, and switches to `VIN-B` automatically if `VIN-A` fails.

It also supplies two 28V outputs (`+28V_OUT-A`/`B`), which follow the input voltage, and two 5V outputs (`+5V_OUT-A`/`B`).
All four outputs are protected by E-fuses, and can be switched on or off with the Wasp [power output parameters](#power_outputs).

![Atlas power distribution block diagram](../../assets/flight_controller/allocortech_atlas/atlas_power_distribution.png)

::: warning
The Atlas does not report battery voltage or current to PX4.
Without a battery monitor, PX4 does not show the battery level and cannot trigger low-battery warnings or [battery failsafes](../config/safety.md#battery-failsafes).
To enable them, connect a [DroneCAN power monitor](../dronecan/index.md) to `CAN1`, [enable DroneCAN](#enable_dronecan) and set [UAVCAN_SUB_BAT](../advanced_config/parameter_reference.md#UAVCAN_SUB_BAT) to `2`.
See [Battery and Power Module Setup](../config/battery.md) for more information.
:::

## Voltage Ratings {#voltage_ratings}

**Normal Operation Maximum Ratings**

Under these conditions all power sources will be used in this order to power the system:

1. `VIN-A` input (9V to 36V, 28V nominal)
2. `VIN-B` input (9V to 36V, 28V nominal)
3. `F_USB_VBUS` USB input (4.75V to 5.25V), which powers all of the processors

**Absolute Maximum Ratings**

1. `VIN-A` and `VIN-B` inputs: 36V
2. `F_USB_VBUS` USB input (`J2` pin 31): 0V to 6V undamaged
3. `F_IO_VDD_SERVO1` servo rail sense input (`J2` pin 55): 0V to 9.9V measurement range, 0V to 12V undamaged

::: warning
The absolute maximum input voltage is the same as the normal operation maximum.
Do not exceed 36V on `VIN-A` or `VIN-B`.
:::

The PWM and general purpose outputs are 5V signals: the Atlas does not supply power to servos through them.

`F_IO_VDD_SERVO1` (`J2` pin 55) is a servo rail voltage sense input, not a power input or output.
It measures 0V to 9.9V, and the I/O processor reports the measurement to PX4.

::: warning
Do not connect `VIN-A`, `VIN-B` or a `+28V_OUT` output to `F_IO_VDD_SERVO1`.
Anything above 12V on this pin can damage the I/O processor.
:::

## PWM Outputs {#pwm_outputs}

The Atlas has 12 PWM outputs, plus 4 general purpose outputs that can also be used as PWM outputs.

| Signal           | Processor     | PX4 output |
| ---------------- | ------------- | ---------- |
| `PWM_OUT_1`-`8`  | I/O processor | `MAIN` 1-8 |
| `PWM_OUT_9`-`12` | FMU           | `AUX` 1-4  |
| `GPO_1`-`4`      | FMU           | `AUX` 5-8  |

[DShot](../peripherals/dshot.md) and [bidirectional DShot](../peripherals/dshot.md#bidirectional-dshot-telemetry) are supported on `AUX` 1-6 only (`PWM_OUT_9`-`12`, `GPO_1` and `GPO_2`).

The FMU outputs are in the following groups:

- `AUX` 1-4 (Timer5): `PWM_OUT_9`-`12`
- `AUX` 5-6 (Timer4): `GPO_1`-`2`
- `AUX` 7-8 (Timer12): `GPO_3`-`4`

All outputs within a group must use the same protocol and rate.

## Ethernet {#ethernet}

The Atlas has an internal 5-port Ethernet switch that connects the FMU (10/100Mb/s), the mission computer (1Gb/s) and three external ports on `J2` (one 1Gb/s, two 10/100Mb/s).

PX4 is configured for Ethernet by default:

- FMU IP address: `10.41.10.2` (gateway `10.41.10.254`)
- MAVLink: UDP port `14550`, broadcast ([MAV_2_CONFIG](../advanced_config/parameter_reference.md#MAV_2_CONFIG) = `1000`)
- [uXRCE-DDS](../middleware/uxrce_dds.md) client: connects to an agent at `10.41.10.1` ([UXRCE_DDS_CFG](../advanced_config/parameter_reference.md#UXRCE_DDS_CFG) = `1000`)

See [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md) for more information.

## Serial Port Mapping {#serial_port_mapping}

| UART   | Device     | Port                                                      | Flow Control |
| ------ | ---------- | --------------------------------------------------------- | ------------ |
| USART1 | /dev/ttyS0 | `GPS1` (RS-232) or internal GPS, selected by `gps_sel_en` | No           |
| USART2 | /dev/ttyS1 | `TELEM3` (RS-232)                                         | No           |
| USART3 | /dev/ttyS2 | Debug console                                             | No           |
| UART4  | /dev/ttyS3 | `TELEM4` (RS-232, `FREE-232`)                             | No           |
| UART5  | /dev/ttyS4 | `TELEM2` (mission computer)                               | Yes          |
| USART6 | /dev/ttyS5 | PX4IO                                                     | No           |
| UART7  | /dev/ttyS6 | `TELEM1` (RS-422)                                         | No           |
| UART8  | /dev/ttyS7 | `GPS2` (RS-422)                                           | No           |

::: info
The bootloader enables only USART3 (the debug console), so firmware can be flashed over a serial port with [`px4_uploader.py`](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/px4_uploader.py) only on that port.
:::

## Assembly {#assembly}

All connections to the Atlas are made through the `J1` and `J2` D-Sub connectors (see [Pinouts](#pinouts)), so a wiring harness is needed for power, PX4 connections and peripherals.

### Power Wiring {#power_wiring}

Connect the primary supply to `VIN-A` and, optionally, a backup supply to `VIN-B` (see [Power](#power)).
Each input is spread over several `J2` pins to carry the full input current, and all of them should be connected:

| Signal             | `J2` pins    |
| ------------------ | ------------ |
| `VIN-A`            | 40-43, 60-63 |
| `VIN-B`            | 48-51, 68-71 |
| Input power ground | 44-47, 64-67 |

### Connecting to QGroundControl {#connecting_to_qgroundcontrol}

The Atlas does not have a USB connector on the enclosure.
To connect _QGroundControl_ over USB (for example to [load firmware](../config/firmware.md)), the harness must bring out the FMU USB signals `F_USB_P`, `F_USB_N` and `F_USB_VBUS` (`J2` pins 29-31).
USB powers all of the processors (the FMU, the I/O processor, the mission computer and the Wasp), so firmware can be loaded without connecting `VIN-A` or `VIN-B`.

Alternatively, connect over Ethernet: give the ground station computer a static IP address on the `10.41.10.x` network that is not already in use, and _QGroundControl_ will connect automatically to the MAVLink stream that the FMU broadcasts on UDP port `14550` (see [Ethernet](#ethernet)).

### Radio Control {#radio_control}

A [radio control (RC) system](../getting_started/rc_transmitter_receiver.md) is required if you want to manually control your vehicle (PX4 does not require a radio system for autonomous flight modes).

RC input is connected to the I/O processor, not directly to the FMU.
The I/O processor decodes the RC signal and passes it to PX4 over the PX4IO link (USART6).
Connect the receiver to `F_RC_INPUT` (PPM, S.Bus) or `F_DSM_INPUT` (Spektrum DSM) on `J2`.
The I/O processor detects the [protocols it supports](../modules/modules_driver.md#px4io) automatically, so no configuration is needed.
A PWM receiver needs a [PPM encoder](../getting_started/rc_transmitter_receiver.md#connecting-receivers).

Bind DSM receivers before connecting them: `J2` has no switched receiver supply, so they can't be bound from _QGroundControl_.

The I/O processor doesn't decode CRSF or GHST, and the default firmware doesn't include the FMU RC drivers, so CRSF and GHST receivers are not supported by the default firmware.

### GPS & Compass {#gps_compass}

The Atlas has an internal u-blox MAX-M10S GPS, with its antenna connected to the `J3` SMA connector.
The antenna bias voltage (3.3V) is off by default: if you use an active antenna, enable it with the Wasp `gps_ant_en` parameter (see [GPS and CAN](#gps_and_can)).

External GPS modules can be connected to `GPS1` (RS-232) or `GPS2` (RS-422) on `J1`.
The internal GPS and `GPS1` share the FMU's USART1 (`/dev/ttyS0`), and the Wasp `gps_sel_en` parameter selects which one is connected (the internal GPS by default).
`GPS2` (UART8, `/dev/ttyS7`) is always external.
The Wasp `pps_sel_en` parameter selects the 1PPS source in the same way.
An external 1PPS signal (LVDS) can be connected to `GPS_PPS_P`/`N` on `J1`.

The BMM350 magnetometer is inside the Atlas, on the FMU.
The Atlas has no external I2C port, so external compasses must be [DroneCAN](../dronecan/index.md) devices.

The GPS ports carry only serial data: the safety switch connects to `J2` (see [Safety Switch](#safety_switch)), and the buzzer is inside the Atlas.
The buzzer can be heard with the enclosure closed, and plays the standard [PX4 tunes](../getting_started/tunes.md).
The [status LEDs](../getting_started/led_meanings.md) are inside the enclosure and can't be seen.

For general mounting guidance, see [Mounting a GPS/Compass](../assembly/mount_gps_compass.md).

### Telemetry Radios (Optional) {#telemetry}

[Telemetry radios](../telemetry/index.md) can be connected to `TELEM1` (RS-422), `TELEM3` (RS-232) or `TELEM4` (RS-232, labelled `FREE-232` on `J1`).
A telemetry radio on `TELEM1` needs no further configuration.
`TELEM2` is connected internally to the mission computer, and is configured for MAVLink at 57600 baud by default.

::: warning
The Atlas serial ports use RS-232 and RS-422 signal levels, not 3.3V TTL.
Most telemetry radios and GPS modules have TTL serial ports, and need an RS-232 or RS-422 level converter.
:::

### Safety Switch {#safety_switch}

A safety switch and its LED can be connected to `F_FMU_SAFETY_IN` and `F_FMU_nSAFETY_LED` (`J2` pins 53-54).
PX4 does not require a safety switch by default.
To make it a precondition for arming, set [COM_SAFETY_MODE](../advanced_config/parameter_reference.md#COM_SAFETY_MODE) to `1` or `2` (see [Arming Sequence: Safety State](../advanced_config/prearm_arm_disarm.md#safety_state)).

### CAN {#can}

[DroneCAN](../dronecan/index.md) peripherals such as ESCs, power monitors and compasses can be connected to `CAN1` (`J2` pins 18-19).
DroneCAN is not enabled by default (see [Enable DroneCAN](#enable_dronecan)).

`CAN2` (`J2` pins 73-74) is shared with the internal [Wasp](#wasp_configuration), which uses node ID `100` by default.
If you connect other devices to `CAN2`, make sure that none of them use the Wasp's node ID.

## Building Firmware {#building_firmware}

::: tip
Most users will not need to build this firmware (from PX4 v2.0).
It is pre-built and automatically installed by _QGroundControl_ when appropriate hardware is connected.
:::

To [build PX4](../dev_setup/building_px4.md) for this target:

```sh
make allocortech_atlas-v6x_default
```

## Debug Port {#debug_port}

The debug connectors are on the circuit board, inside the enclosure.
They are not brought out to `J1` or `J2`, so they can only be reached by opening the Atlas.
Contact [Allocortech](https://www.allocor.tech/contact) if you need debug access.

The FMU has two debug connectors:

- **Pixhawk debug connector:** the [PX4 System Console](../debug/system_console.md) and [SWD interface](../debug/swd_debug.md).
  The pinout and connector comply with the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) interface defined in the [Pixhawk Connector Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-009%20Pixhawk%20Connector%20Standard.pdf) (JST SM10B-SRSS-TB connector).
- **STDC14 connector:** the System Console and SWD/JTAG, for an [STLINK-V3](../debug/probe_stlink.md) probe.
  The probe's virtual COM port gives access to the console.

Both connectors carry the same System Console, on USART3 (`/dev/ttyS2`) at 57600 baud.

The I/O processor has its own debug connector (JST BM10B-SRSS-TB).
It uses the [Pixhawk Debug Full](../debug/swd_debug.md#pixhawk-debug-full) pinout, except that console RX (pin 3) is not connected: the I/O processor's USART1 RX is used for the DSM receiver input, so its debug console is output only.

| Pin | Signal           | Volt  |
| --- | ---------------- | ----- |
| 1   | `Vtref`          | +3.3V |
| 2   | Console TX (OUT) | +3.3V |
| 3   | Not connected    |       |
| 4   | `SWDIO`          | +3.3V |
| 5   | `SWCLK`          | +3.3V |
| 6   | `SWO`            | +3.3V |
| 7   | Spare GPIO 1     | +3.3V |
| 8   | Spare GPIO 2     | +3.3V |
| 9   | nRST             | +3.3V |
| 10  | `GND`            | GND   |

## Wasp Configuration {#wasp_configuration}

The Wasp is a [DroneCAN](../dronecan/index.md) node on the `CAN2` bus, with node ID `100` by default.
It publishes the air data and magnetometer readings to PX4, and its parameters control the power outputs, GPS selection and CAN termination.

### Enable DroneCAN {#enable_dronecan}

To use the Wasp sensors, enable the PX4 DroneCAN driver and the matching sensor subscriptions:

1. In _QGroundControl_ set [UAVCAN_ENABLE](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) to `2` (or `3` if you also use [DroneCAN ESCs](../dronecan/escs.md)) and reboot.
2. Enable the subscriptions for the Wasp sensors:
   - [UAVCAN_SUB_BARO](../advanced_config/parameter_reference.md#UAVCAN_SUB_BARO): barometer
   - [UAVCAN_SUB_DPRES](../advanced_config/parameter_reference.md#UAVCAN_SUB_DPRES): differential pressure (airspeed)
   - [UAVCAN_SUB_MAG](../advanced_config/parameter_reference.md#UAVCAN_SUB_MAG): magnetometer (enabled by default)
3. Reboot the vehicle.

DroneCAN configuration in PX4 is explained in more detail in [DroneCAN > PX4 Configuration](../dronecan/index.md#px4-configuration).

### Wasp Parameters

The Wasp parameters are set on the Wasp node, not on PX4.
They can be changed in _QGroundControl_ (see [DroneCAN > QGC CANNODE Parameter Configuration](../dronecan/index.md#qgc-cannode-parameter-configuration)), or with any DroneCAN tool such as the [DroneCAN GUI Tool](https://dronecan.github.io/GUI_Tool/Overview/).

::: warning
The Wasp only applies the output, GPS and termination parameters at startup.
After changing them, restart the Wasp node (for example from the DroneCAN GUI Tool) or power-cycle the Atlas.
:::

#### Power Outputs {#power_outputs}

| Parameter   | Output       | Default |
| ----------- | ------------ | ------- |
| `load_0_en` | `+28V_OUT-A` | 1 (on)  |
| `load_1_en` | `+28V_OUT-B` | 1 (on)  |
| `load_2_en` | `+5V_OUT-A`  | 1 (on)  |
| `load_3_en` | `+5V_OUT-B`  | 1 (on)  |

Set a parameter to `0` to disable the output, or `1` to enable it.
The outputs cannot be switched in flight: they are set once, when the Wasp starts.

#### GPS and CAN {#gps_and_can}

| Parameter             | Description                                                                      | Default |
| --------------------- | -------------------------------------------------------------------------------- | ------- |
| `gps_sel_en`          | FMU USART1 source: `0` internal GPS, `1` external GPS on `GPS1`.                 | 0       |
| `pps_sel_en`          | FMU 1PPS input source: `0` internal GPS, `1` external GPS.                       | 0       |
| `gps_ant_en`          | Enables the bias voltage on the `J3` GPS antenna connector, for active antennas. | 0 (off) |
| `can1_term_en`        | `CAN1` bus termination.                                                          | 1 (on)  |
| `can2_term_en`        | `CAN2` bus termination.                                                          | 1 (on)  |
| `dronecan_node_id`    | Wasp DroneCAN node ID (1-125).                                                   | 100     |
| `dronecan_mag_select` | Magnetometers to publish: `0` or `1` primary, `2` secondary, `3` all.            | 0       |

The Atlas ships with the internal GPS selected for both the GPS data and the 1PPS signal.

#### Power Monitoring

The Wasp can report the input voltages (`VIN`, `VIN-A` and `VIN-B`) as DroneCAN [CircuitStatus](https://dronecan.github.io/Specification/7._List_of_standard_data_types/#circuitstatus) messages.
Reporting is off by default; enable it with `circuit_report` (a bitmask of the circuits to report) and `dronecan_circuit_stat_hz` (the message rate).

::: info
PX4 does not use `CircuitStatus` messages, so these voltages are not shown in _QGroundControl_.
Use a DroneCAN tool such as the [DroneCAN GUI Tool](https://dronecan.github.io/GUI_Tool/Overview/) to view them.
:::

## Further Information {#further_information}

- [Allocortech Atlas Product Page](https://www.allocor.tech/atlas-product-page)
- [Pixhawk Autopilot FMUv6X Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-012%20Pixhawk%20Autopilot%20v6X%20Standard.pdf)
