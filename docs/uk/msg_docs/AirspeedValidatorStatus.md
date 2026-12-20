---
pageClass: is-wide-page
---

# AirspeedValidatorStatus (UORB message)

Airspeed validator status (from airspeed_selector).

Contains the wind estimate, airspeed innovation and failed check information of one airspeed validator
in the airspeed selector module.

This message is published by the airspeed selector for debugging purposes, and is not
subscribed to by any other modules.

**TOPICS:** airspeed_validator_status

## Fields

| Назва                                                   | Тип       | Unit [Frame] | Range/Enum                        | Опис                                                                                                                      |
| ------------------------------------------------------- | --------- | ------------ | --------------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                     | `uint64`  | us           |                                   | Time since system start                                                                                                   |
| <a id="fld_timestamp_sample"></a>timestamp_sample       | `uint64`  | us           |                                   | Timestamp of the raw data                                                                                                 |
| <a id="fld_windspeed_north"></a>windspeed_north         | `float32` | m/s          |                                   | Wind component in north / X direction                                                                                     |
| <a id="fld_windspeed_east"></a>windspeed_east           | `float32` | m/s          |                                   | Wind component in east / Y direction                                                                                      |
| <a id="fld_variance_north"></a>variance_north           | `float32` | (m/s)^2      |                                   | Wind estimate error variance in north / X direction (Invalid: 0 if not estimated)                                         |
| <a id="fld_variance_east"></a>variance_east             | `float32` | (m/s)^2      |                                   | Wind estimate error variance in east / Y direction (Invalid: 0 if not estimated)                                          |
| <a id="fld_tas_innov"></a>tas_innov                     | `float32` | m/s          |                                   | True airspeed innovation                                                                                                  |
| <a id="fld_tas_innov_var"></a>tas_innov_var             | `float32` | m/s          |                                   | True airspeed innovation variance                                                                                         |
| <a id="fld_tas_scale_raw"></a>tas_scale_raw             | `float32` |              |                                   | Estimated true airspeed scale factor (not validated)                                                                      |
| <a id="fld_tas_scale_raw_var"></a>tas_scale_raw_var     | `float32` |              |                                   | True airspeed scale factor variance                                                                                       |
| <a id="fld_tas_scale_validated"></a>tas_scale_validated | `float32` |              |                                   | Estimated true airspeed scale factor after validation                                                                     |
| <a id="fld_beta_innov"></a>beta_innov                   | `float32` | rad          |                                   | Sideslip measurement innovation                                                                                           |
| <a id="fld_beta_innov_var"></a>beta_innov_var           | `float32` | rad^2        |                                   | Sideslip measurement innovation variance                                                                                  |
| <a id="fld_source"></a>source                           | `uint8`   |              |                                   | source of wind estimate                                                                                                   |
| <a id="fld_failed_checks"></a>failed_checks             | `uint8`   |              | [AIRSPEED_CHECK](#AIRSPEED_CHECK) | Bitmask of failed airspeed checks, bits as in ASPD_DO_CHECKS. 0 if the airspeed is valid or source is SOURCE_AS_BETA_ONLY |

## Enums

### AIRSPEED_CHECK {#AIRSPEED_CHECK}

Used in field(s): [failed_checks](#fld_failed_checks)

| Назва                                                                       | Тип     | Значення | Опис                  |
| --------------------------------------------------------------------------- | ------- | -------- | --------------------- |
| <a id="#AIRSPEED_CHECK_DATA_MISSING"></a> AIRSPEED_CHECK_DATA_MISSING       | `uint8` | 1        | Sensor data missing   |
| <a id="#AIRSPEED_CHECK_DATA_STUCK"></a> AIRSPEED_CHECK_DATA_STUCK           | `uint8` | 2        | Data stuck            |
| <a id="#AIRSPEED_CHECK_INNOVATION"></a> AIRSPEED_CHECK_INNOVATION           | `uint8` | 4        | Innovation check      |
| <a id="#AIRSPEED_CHECK_LOAD_FACTOR"></a> AIRSPEED_CHECK_LOAD_FACTOR         | `uint8` | 8        | Load factor check     |
| <a id="#AIRSPEED_CHECK_FIRST_PRINCIPLE"></a> AIRSPEED_CHECK_FIRST_PRINCIPLE | `uint8` | 16       | First principle check |

## Constants

| Назва                                                 | Тип     | Значення | Опис                                                                               |
| ----------------------------------------------------- | ------- | -------- | ---------------------------------------------------------------------------------- |
| <a id="#SOURCE_AS_BETA_ONLY"></a> SOURCE_AS_BETA_ONLY | `uint8` | 0        | Wind estimate only based on synthetic sideslip fusion                              |
| <a id="#SOURCE_AS_SENSOR_1"></a> SOURCE_AS_SENSOR_1   | `uint8` | 1        | Combined synthetic sideslip and airspeed fusion (data from first airspeed sensor)  |
| <a id="#SOURCE_AS_SENSOR_2"></a> SOURCE_AS_SENSOR_2   | `uint8` | 2        | Combined synthetic sideslip and airspeed fusion (data from second airspeed sensor) |
| <a id="#SOURCE_AS_SENSOR_3"></a> SOURCE_AS_SENSOR_3   | `uint8` | 3        | Combined synthetic sideslip and airspeed fusion (data from third airspeed sensor)  |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/AirspeedValidatorStatus.msg)

:::details
Click here to see original file

```c
# Airspeed validator status (from airspeed_selector)
#
# Contains the wind estimate, airspeed innovation and failed check information of one airspeed validator
# in the airspeed selector module.
#
# This message is published by the airspeed selector for debugging purposes, and is not
# subscribed to by any other modules.

uint64 timestamp # [us] Time since system start
uint64 timestamp_sample # [us] Timestamp of the raw data

float32 windspeed_north	# [m/s] Wind component in north / X direction
float32 windspeed_east # [m/s] Wind component in east / Y direction

float32 variance_north # [(m/s)^2] [@invalid 0 if not estimated] Wind estimate error variance in north / X direction
float32 variance_east # [(m/s)^2] [@invalid 0 if not estimated] Wind estimate error variance in east / Y direction

float32 tas_innov # [m/s] True airspeed innovation
float32 tas_innov_var # [m/s] True airspeed innovation variance

float32 tas_scale_raw # Estimated true airspeed scale factor (not validated)
float32 tas_scale_raw_var # True airspeed scale factor variance

float32 tas_scale_validated # Estimated true airspeed scale factor after validation

float32 beta_innov # [rad] Sideslip measurement innovation
float32 beta_innov_var # [rad^2] Sideslip measurement innovation variance

uint8 source # source of wind estimate

uint8 SOURCE_AS_BETA_ONLY = 0 # Wind estimate only based on synthetic sideslip fusion
uint8 SOURCE_AS_SENSOR_1 = 1 # Combined synthetic sideslip and airspeed fusion (data from first airspeed sensor)
uint8 SOURCE_AS_SENSOR_2 = 2 # Combined synthetic sideslip and airspeed fusion (data from second airspeed sensor)
uint8 SOURCE_AS_SENSOR_3 = 3 # Combined synthetic sideslip and airspeed fusion (data from third airspeed sensor)

uint8 failed_checks # [@enum AIRSPEED_CHECK] Bitmask of failed airspeed checks, bits as in ASPD_DO_CHECKS. 0 if the airspeed is valid or source is SOURCE_AS_BETA_ONLY
uint8 AIRSPEED_CHECK_DATA_MISSING = 1 # Sensor data missing
uint8 AIRSPEED_CHECK_DATA_STUCK = 2 # Data stuck
uint8 AIRSPEED_CHECK_INNOVATION = 4 # Innovation check
uint8 AIRSPEED_CHECK_LOAD_FACTOR = 8 # Load factor check
uint8 AIRSPEED_CHECK_FIRST_PRINCIPLE = 16 # First principle check
```

:::
