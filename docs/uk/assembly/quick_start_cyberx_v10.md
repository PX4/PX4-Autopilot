# CyberCraft CyberX-v10 Wiring Quick Start

<Badge type="tip" text="main (PX4 v2.0)" />

:::warning
PX4 не розробляє цей (або будь-який інший) автопілот.
Contact the [manufacturer](https://int.woocoo.vip/) for hardware support or compliance issues.
:::

This quick start guide shows how to power the [CyberX-v10](../flight_controller/cyberx_v10.md) flight controller and connect its most important peripherals.

## Огляд схеми підключення

На зображенні нижче показано, як підключити найважливіші датчики та периферійні пристрої.
Ми розглянемо кожну з них докладно в наступних розділах.

![CyberX-v10 wiring diagram](../../assets/flight_controller/cyberx_v10/cyberx_v10_wiring_diagram.png)

| Порт              | Функція                                                                                        |
| :---------------- | :--------------------------------------------------------------------------------------------- |
| `PWR1`            | Analog (ADC) power module                                                                      |
| `PWR2`            | I2C power module                                                                               |
| `GPS1`, `GPS2`    | GPS/[RTK](../gps_compass/rtk_gps.md) modules                                                   |
| `SW+BUZ`          | Safety switch, safety LED and buzzer (usually from the GPS module)                             |
| `TEL1`, `TEL2`    | Telemetry radios or other MAVLink devices                                                      |
| `Uart5`           | General-purpose serial port (EXT2)                                                             |
| `Uart8`           | RC input for CRSF and GHST receivers                                                           |
| `S.Bin`           | SBUS or PPM receiver (`SBUS_IN`) and RSSI input (`RSSI_IN`)                                    |
| `RCin`            | SBUS or PPM receiver (pin on the servo rail)                                                   |
| `I2C3`, `I2C4`    | I2C peripherals, such as an MS4525DO airspeed sensor                                           |
| `CAN1`, `CAN2`    | [DroneCAN](../dronecan/index.md) peripherals                                                   |
| `ETH`             | Ethernet devices, such as companion computers                                                  |
| `ADC`             | Two analog inputs (3.3V and 6.6V)                                                              |
| `S.Bout+SPI6`     | SBUS output and external SPI bus                                                               |
| `M1`–`M8`         | IO PWM outputs, for ESCs and servos                                                            |
| `M9`–`M16`        | FMU PWM outputs, for ESCs and servos; `M9`–`M14` also support [DShot](../peripherals/dshot.md) |
| `USB`             | Connection to a computer, for example to load firmware                                         |
| `DEBUG`           | [SWD](../debug/swd_debug.md) debug port for the FMU and IO processors                          |
| microSD card slot | Log storage (a card is pre-inserted at the factory)                                            |

## Передній бампер

Mount the CyberX-v10 with the arrow on its case pointing towards the front of the vehicle.

![CyberX-v10 top view, with the arrow on the case pointing towards the front of the vehicle](../../assets/flight_controller/cyberx_v10/cyberx_v10_front.webp)

:::info
Якщо контролер не може бути змонтований у рекомендованому/стандартному положенні (наприклад, через обмеження місця), вам потрібно буде налаштувати програмне забезпечення автопілота з орієнтацією, яку ви фактично використовували: [Орієнтація контролера польоту](../config/flight_controller_orientation.md).
:::

## GPS + компас + зумер + захисний вимикач + світлодіод

The CyberX-v10 can be purchased with a GPS module that has an integrated compass, safety switch, buzzer and LEDs.
The module has two 6-pin connectors: connect them to the `GPS1` and `SW+BUZ` ports.

A second GPS module (for example, an RTK or redundant GPS) can be connected to the `GPS2` port.
Set [GPS_2_CONFIG](../advanced_config/parameter_reference.md#GPS_2_CONFIG) to `GPS 2` to use it.

GPS/компас слід [монтувати на раму](../assembly/mount_gps_compass.md) якомога подалі від інших електронних пристроїв, з напрямком вперед транспортного засобу (відокремлення компаса від інших електронних пристроїв зменшить втручання).

:::info
The safety switch is disabled by default.
To use it, set [COM_SAFETY_MODE](../advanced_config/parameter_reference.md#COM_SAFETY_MODE) to `Physical safety switch only` or `Safety switch (physical or virtual via MAVLink)` and reboot (see [Finding/Updating Parameters](../advanced_config/parameters.md)).
When enabled, PX4 will not let you arm the vehicle until you press and hold the safety switch for 1 second.
For more information see [Arming Sequence: Safety State](../advanced_config/prearm_arm_disarm.md#safety_state).
:::

## Радіоуправління

A Radio Control (RC) system is required if you want to manually control your vehicle (PX4 does not require a radio system for autonomous flight modes).

You will need to [select a compatible transmitter/receiver](../getting_started/rc_transmitter_receiver.md) and then bind them so that they communicate (read the instructions that come with your specific transmitter/receiver).

- SBUS/PPM receivers connect to the `S.Bin` port or the `RCin` pin.
- CRSF and GHST receivers connect to the `Uart8` port: receiver `TX` to `RX`, and receiver `RX` to `TX`.
- Spektrum/DSM receivers are not supported.

Для отримання додаткової інформації про вибір радіосистеми, сумісність приймача та зв'язок вашої передавача/приймача, див. статтю: [Пульт керування передавачів & приймачів](../getting_started/rc_transmitter_receiver.md).

## Power

The CyberX-v10 is supplied with a PMU Lite power module that supports 2S to 20S lithium batteries.
The module has both an analog (ADC) and an I2C interface: connect its analog connector to `PWR1` and its I2C connector to `PWR2`.
Do not connect a different power module to each port.

The CyberX-v10 is configured by default for the analog power monitor on `PWR1`, which reports voltage and current.
The INA228 I2C power monitor on `PWR2` is not started by default.
The power module's VCC output must provide at least 3A continuous current, and should be 5.2V.
Нижчий напруга 5V все ще прийнятний, але не рекомендується.

## Телеметрійна (радіо) система

[Telemetry radios](../telemetry/index.md) may be used to communicate with and control a vehicle in flight from a ground station (for example, you can direct the UAV to a particular position, or upload a new mission).

The vehicle-based radio should be connected to the `TEL1` or `TEL2` port (if connected to `TEL1`, no further configuration is required).
Інша радіостанція підключається до вашого комп'ютера або мобільного пристрою наземної станції (зазвичай за допомогою USB).

## SD-карта

SD cards are highly recommended as they are needed to [log and analyse flight details](../getting_started/flight_reporting.md), to run missions, and to use DroneCAN peripherals.
An SD card is already installed in the CyberX-v10 when it leaves the factory.

:::tip
Для отримання додаткової інформації див. [Основні концепції > SD-карти (знімна пам'ять)](../getting_started/px4_basic_concepts.md#sd-cards-removable-memory).
:::

## Motors/Servos

Motors and servos can be connected to any of the `M1`–`M8` (IO) and `M9`–`M16` (FMU) outputs, and are then assigned to outputs in [Actuator Configuration](../config/actuators.md#actuator-outputs).
`M1`–`M8` appear there as **PWM MAIN** outputs, and `M9`–`M16` as **PWM AUX** outputs.

:::tip
Use the FMU outputs (`M9`–`M16`) for motors where possible: they have lower latency than the IO outputs, and `M9`–`M14` support [DShot](../peripherals/dshot.md).
:::

## Джерело живлення для сервоприводу

The CyberX-v10 does not supply power to the servo rail.
If the rail must power servos or other hardware, connect an external BEC (e.g. a BEC-equipped ESC or a separate 5V BEC) to one of the power (+) pins on `M1`–`M16`.
For more information see [PWM Servos and ESCs](../peripherals/pwm_escs_and_servo.md).

:::info
Напруга шини живлення повинна бути відповідною для використаного сервоприводу!
:::

## Інші периферійні пристрої

Підключення та конфігурація додаткових/менш поширених компонентів описано в темах для окремих [периферійних пристроїв](../peripherals/index.md).

## Схема розташування виводів

![CyberX-v10 pinout diagram](../../assets/flight_controller/cyberx_v10/cyberx_v10_pinout.png)

## Налаштування

Загальну інформацію про конфігурацію описано в: [Конфігурація автопілота](../config/index.md).

QuadPlane-specific configuration is covered here: [QuadPlane VTOL Configuration](../config_vtol/vtol_quad_configuration.md).

## Подальша інформація

- [CyberX-v10](../flight_controller/cyberx_v10.md) (PX4 Doc Overview page)
- [CyberCraft International Limited](https://int.woocoo.vip/)
