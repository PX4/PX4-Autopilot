---
pageClass: is-wide-page
---

# SensorsStatusImu (повідомлення UORB)

Метрики перевірки датчика. This will be zero for a sensor that's primary or unpopulated.

**TOPICS:** sensors_status_imu

## Fields

| Назва                                                                                                                                                       | Тип          | Unit [Frame] | Range/Enum | Опис                                                                                                                                                                           |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------ | ---------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="fld_timestamp"></a>timestamp                                                                                                                         | `uint64`     |                                                                  |            | time since system start (microseconds)                                                                                                                      |
| <a id="fld_accel_device_id_primary"></a>accel_device_id_primary                              | `uint32`     |                                                                  |            | current primary accel device id for reference                                                                                                                                  |
| <a id="fld_accel_device_ids"></a>accel_device_ids                                                                 | `uint32[4]`  |                                                                  |            |                                                                                                                                                                                |
| <a id="fld_accel_inconsistency_m_s_s"></a>accel_inconsistency_m_s_s     | `float32[4]` |                                                                  |            | magnitude of acceleration difference between IMU instance and mean in m/s^2.                                                                                   |
| <a id="fld_accel_accumulated_error_m_s"></a>accel_accumulated_error_m_s | `float32[4]` |                                                                  |            | inconsistency above SENS_IMU_INC_ACC integrated over time in m/s, NAN for an absent sensor or without the check |
| <a id="fld_accel_health"></a>accel_health                                                                                              | `uint8[4]`   |                                                                  |            | HEALTH\_\* of each accelerometer                                                                                                                         |
| <a id="fld_accel_priority"></a>accel_priority                                                                                          | `uint8[4]`   |                                                                  |            |                                                                                                                                                                                |
| <a id="fld_gyro_device_id_primary"></a>gyro_device_id_primary                                | `uint32`     |                                                                  |            | current primary gyro device id for reference                                                                                                                                   |
| <a id="fld_gyro_device_ids"></a>gyro_device_ids                                                                   | `uint32[4]`  |                                                                  |            |                                                                                                                                                                                |
| <a id="fld_gyro_inconsistency_rad_s"></a>gyro_inconsistency_rad_s                            | `float32[4]` |                                                                  |            | magnitude of angular rate difference between IMU instance and mean in (rad/s).                                                              |
| <a id="fld_gyro_accumulated_error_rad"></a>gyro_accumulated_error_rad                        | `float32[4]` |                                                                  |            | inconsistency above SENS_IMU_INC_RAT integrated over time in rad, NAN for an absent sensor or without the check |
| <a id="fld_gyro_health"></a>gyro_health                                                                                                | `uint8[4]`   |                                                                  |            | HEALTH\_\* of each gyro                                                                                                                                  |
| <a id="fld_gyro_priority"></a>gyro_priority                                                                                            | `uint8[4]`   |                                                                  |            |                                                                                                                                                                                |

## Constants

| Назва                                                                      | Тип     | Значення | Опис                                                                                                                              |
| -------------------------------------------------------------------------- | ------- | -------- | --------------------------------------------------------------------------------------------------------------------------------- |
| <a id="#HEALTH_ABSENT"></a> HEALTH_ABSENT             | `uint8` | 0        |                                                                                                                                   |
| <a id="#HEALTH_OK"></a> HEALTH_OK                     | `uint8` | 1        |                                                                                                                                   |
| <a id="#HEALTH_FAULTY"></a> HEALTH_FAULTY             | `uint8` | 2        | no data, stale data, timeout or driver errors                                                                                     |
| <a id="#HEALTH_INCONSISTENT"></a> HEALTH_INCONSISTENT | `uint8` | 3        | differs from the other sensors by more than the SEN&#x53;_&#x49;MU_INC_\* limits                             |
| <a id="#HEALTH_DISAGREEMENT"></a> HEALTH_DISAGREEMENT | `uint8` | 4        | the sensors differ by more than the SEN&#x53;_&#x49;MU_INC_\* limits and the faulty one cannot be identified |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/SensorsStatusImu.msg)

:::details
Click here to see original file

```c
#
# Sensor check metrics. This will be zero for a sensor that's primary or unpopulated.
#
uint64 timestamp # time since system start (microseconds)

uint8 HEALTH_ABSENT = 0
uint8 HEALTH_OK = 1
uint8 HEALTH_FAULTY = 2 # no data, stale data, timeout or driver errors
uint8 HEALTH_INCONSISTENT = 3 # differs from the other sensors by more than the SENS_IMU_INC_* limits
uint8 HEALTH_DISAGREEMENT = 4 # the sensors differ by more than the SENS_IMU_INC_* limits and the faulty one cannot be identified

uint32 accel_device_id_primary       # current primary accel device id for reference

uint32[4] accel_device_ids
float32[4] accel_inconsistency_m_s_s # magnitude of acceleration difference between IMU instance and mean in m/s^2.
float32[4] accel_accumulated_error_m_s # inconsistency above SENS_IMU_INC_ACC integrated over time in m/s, NAN for an absent sensor or without the check
uint8[4] accel_health # HEALTH_* of each accelerometer
uint8[4] accel_priority

uint32 gyro_device_id_primary       # current primary gyro device id for reference

uint32[4] gyro_device_ids
float32[4] gyro_inconsistency_rad_s # magnitude of angular rate difference between IMU instance and mean in (rad/s).
float32[4] gyro_accumulated_error_rad # inconsistency above SENS_IMU_INC_RAT integrated over time in rad, NAN for an absent sensor or without the check
uint8[4] gyro_health # HEALTH_* of each gyro
uint8[4] gyro_priority
```

:::
