# Приводи

У цьому розділі містяться теми про основні приводи, використовувані для керування польотом (ЕСП/двигуни та сервоприводи), а також про те, як вони призначаються виводам керуючого контролера, налаштовуються та калібруються.

- [Розподіл приводів](../config/actuators.md) — Налаштування виводів керуючого контролера для конкретних функцій та типів ЕСП/сервоприводів.

- [GPIO Outputs](../config/actuators.md#gpio-outputs) — Use individual FMU PWM (or PCA9685) outputs as plain on/off outputs, for example to switch a relay or LED.

- [ESCs & двигуни](../peripherals/esc_motors.md) — ESCs такі як[DShot](../peripherals/dshot.md) (рекомендовано) та DroneCAN.

- [ESC Калібрування](../advanced_config/esc_calibration.md) — Калібрування для ЕСП зі звичайним PWM (не потрібно для ESC/сервоприводів з DShot/CAN).

- [Internal Combustion Engines](../actuators/internal_combustion_engine.md) — Petrol/nitro engines, including start/stop sequencing and idle RPM control.

- [Motor Failure Detection](../config/motor_failure_detection.md) — Detect a motor that stops producing thrust, from the current its ESC reports.

- [Motor Failure Recovery](../config/motor_failure_recovery.md) — How allocation is reconfigured if a motor fails.

## Дивіться також

- [Периферійні пристрої](../peripherals/README.md) - включає неосновні приводи, такі як захвати, парашути, тощо.
