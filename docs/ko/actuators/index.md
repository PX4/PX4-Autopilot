# 액츄에이터

This section contains topics about the core actuators used for flight control (ESC/motors, and servos), and how they are assigned to the flight controller outputs, configured, and calibrated.

- [Actuator Allocation](../config/actuators.md) — Configure flight controller outputs for specific functions and ESC/servo types.

- [GPIO Outputs](../config/actuators.md#gpio-outputs) — Use individual FMU PWM (or PCA9685) outputs as plain on/off outputs, for example to switch a relay or LED.

- [ESCs & Motors](../peripherals/esc_motors.md) — ESCs such as [DShot](../peripherals/dshot.md) (recommended) and DroneCAN.

- [ESC Calibration](../advanced_config/esc_calibration.md) — Calibration for PWM ESC (not required for DShot/CAN ESC/servos).

- [Internal Combustion Engines](../actuators/internal_combustion_engine.md) — Petrol/nitro engines, including start/stop sequencing and idle RPM control.

- [Motor Failure Detection](../config/motor_failure_detection.md) — Detect a motor that stops producing thrust, from the current its ESC reports.

- [Motor Failure Recovery](../config/motor_failure_recovery.md) — How allocation is reconfigured if a motor fails.

## See Also

- [Peripherals](../peripherals/index.md) - includes non-core actuators such as grippers, parachutes, etc.
