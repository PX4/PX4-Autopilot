# ESCs & Motors

Багато дронів PX4 використовують безшовні двигуни, які керуються контролером польотів через електронний контролер швидкості (ESC).
ESC бере сигнал від контролера польоту і використовує його для встановлення рівня потужності, яка постачається до двигуна.

PX4 supports a number of [common protocols](../esc/esc_protocols.md) for sending the signals to ESCs: [PWM ESCs](../peripherals/pwm_escs_and_servo.md), [OneShot ESCs](../peripherals/oneshot.md), [DShot ESCs](../peripherals/dshot.md), [DroneCAN ESCs](../dronecan/escs.md), PCA9685 ESC (via I2C), and some UART ESCs (from Yuneec).

## Supported ESC

The following list is non-exhaustive.

| ESC Device                     | Протоколи                            | Firmwares                | Примітки                                                                 |
| ------------------------------ | ------------------------------------ | ------------------------ | ------------------------------------------------------------------------ |
| [ARK 12S CAN ESC]              | [DroneCAN], [Dshot], [PWM]           | ARK32                    | CAN FD                                                                   |
| [ARK 4IN1 ESC]                 | [Dshot], [PWM]                       | [AM32]                   | Has versions with/without connectors                                     |
| [Hiwonder 4Ch Encoder Motor]   | I2C                                  |                          | Brushed-DC, 4 channels with encoder feedback (rovers) |
| [Holybro Kotleta 20]           | [DroneCAN], [PWM]                    | [PX4 Sapog ESC Firmware] |                                                                          |
| [NXP MR-ESC-AM32]              | [Dshot], [PWM]                       | [AM32]                   |                                                                          |
| [Vertiq Motor & ESC modules]   | [Dshot], [OneShot], Multishot, [PWM] | Vertiq firmware          | Larger modules support DroneCAN, ESC and Motor in one                    |
| [RaccoonLab CAN PWM ESC nodes] | [DroneCAN], Cyphal                   |                          | Cyphal and DroneCAN notes for PWM ESC                                    |
| [VESC ESCs]                    | [DroneCAN], [PWM]                    | VESC project firmware    |                                                                          |
| [Zubax Telega]                 | [DroneCAN], [PWM]                    | Telega-based             | ESC and Motor in one                                                     |

<!-- Links for table above -->

[ARK 12S CAN ESC]: https://docs.arkelectron.com/products/electronic-speed-controller/ark-12s-can-esc
[ARK 4IN1 ESC]: ../esc/ark_4in1_esc.md
[Hiwonder 4Ch Encoder Motor]: ../peripherals/hiwonder_emm.md
[NXP MR-ESC-AM32]: ../esc/nxp_mr_esc_am32.md
[AM32]: https://am32.ca/
[PX4 Sapog ESC Firmware]: ../dronecan/sapog.md
[VESC ESCs]: ../peripherals/vesc.md
[DroneCAN]: ../dronecan/escs.md
[Dshot]: ../peripherals/dshot.md
[OneShot]: ../peripherals/oneshot.md
[PWM]: ../peripherals/pwm_escs_and_servo.md
[Holybro Kotleta 20]: ../dronecan/holybro_kotleta.md
[Vertiq Motor & ESC modules]: ../peripherals/vertiq.md
[RaccoonLab CAN PWM ESC nodes]: ../dronecan/raccoonlab_nodes.md
[Zubax Telega]: ../dronecan/zubax_telega.md

## Дивіться також

Для додаткової інформації дивіться:

- [ESC Protocols](../esc/esc_protocols.md) — overview of main ESC/Servo protocols supported by PX4
- [PWM ESCs and Servos](../peripherals/pwm_escs_and_servo.md)
- [OneShot ESCs and Servos](../peripherals/oneshot.md)
- [DShot](../peripherals/dshot.md)
- [DroneCAN ESCs](../dronecan/escs.md)
- [ESC Calibration](../advanced_config/esc_calibration.md)
- [ESC Firmware and Protocols Overview](https://oscarliang.com/esc-firmware-protocols/) (oscarliang.com)
