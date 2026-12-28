# Airspeed Validation

PX4 includes a set of airspeed validation checks that run continuously during fixed-wing flight to ensure the airspeed data is accurate and reliable.

If any check fails persistently, the system can declare airspeed as invalid.
When this happens, PX4 discards the sensor data and falls back to the option configured by [ASPD_FALLBACK](#aspd_fallback_table).

:::info
By default, the [Missing Data](#missing-data-check), [Data Stuck](#data-stuck-check), and [Innovation](#innovation-check) checks are enabled.
You can configure which checks are active using the [ASPD_DO_CHECKS](#aspd_do_checks_table) parameter.
Disabling a check clears its failure, for example to use the sensor again in flight.
:::

## CAS Scale Estimation

Calibrated Airspeed (CAS) is the measured Indicated Airspeed (IAS) scaled to correct for sensor-specific and installation-related errors.
CAS scaling plays an important role in keeping the [innovation check](#innovation-check) reliable, since a well-estimated CAS is key to spotting inconsistencies between measured and predicted airspeed.
If the estimated CAS scale is inaccurate, it can mask real airspeed faults or trigger false positives.

If you observe that the CAS scale estimate is consistently off, or if it is converging too slowly, follow the steps outlined in [Airspeed Scale Handling](../config_fw/airspeed_scale_handling.md#recommended-first-flight-process).

## Validation Checks

These checks are primarily designed to validate incoming airspeed sensor data and detect potential sensor failures during flight.
However, they may also trigger due to configuration issues, estimator inaccuracies, or specific flight conditions that lead to physically inconsistent measurements.

The following overview summarizes each check, common failure causes, and relevant configuration parameters.
The checks that currently fail for a sensor are logged as a bitmask in `failed_checks` of the [AirspeedValidatorStatus](../msg_docs/AirspeedValidatorStatus.md) topic instance of that sensor.

### Missing Data Check

:::info
This check is independent of the other validation checks and always enabled.
It must pass for any of the other checks to run.
:::

Triggers when no new airspeed data has been received for more than 1 second.

Common failure causes:

- Faulty or disconnected sensor.

### Data Stuck Check

Triggers when the measured indicated airspeed (IAS) has not changed for more than 2 seconds.

Common failure causes:

- Airspeed sensor driver issues.
- Very low sensor resolution.

### Innovation Check

Compares the estimated true airspeed (TAS) to the predicted GNSS-based airspeed (groundspeed minus windspeed).
If the difference exceeds a threshold ([ASPD_FS_INNOV](#aspd_fs_innov_table)) for a prolonged period ([ASPD_FS_INTEG](#aspd_fs_integ_table)), the check fails.

This check helps detect cases where the measured airspeed is inconsistent with the aircraft's predicted kinematic state, often indicating sensor drift, (partial) blockage, or sub-optimal sensor placement on the vehicle.

Common failure causes:

- Faulty or blocked airspeed sensor (_sensor fault_)
- Poor sensor placement on vehicle (_configuration issue_)
- Badly estimated CAS scale (or convergence of estimate too slow) (_estimator inaccuracy_)

Relevant parameters: [ASPD_FS_INNOV](#aspd_fs_innov_table), [ASPD_FS_INTEG](#aspd_fs_integ_table)

### Load Factor Check

:::info
This check is disabled by default because it often triggers during manual landings, where the vehicle naturally slows down and may momentarily "stall" near touchdown.
Since the system cannot reliably distinguish between a real in-flight stall and this expected behaviour, false positives are common.
:::

Checks whether the measured airspeed is physically consistent with the aircraft's current load factor.
If the measured airspeed is too low to plausibly generate the required lift, the sensor reading is considered invalid.

This check helps detect cases where the airspeed sensor may be under-reading during flight.

Common failure causes:

- Faulty or blocked airspeed sensor (_sensor fault_)
- The vehicle is stalling (_flight condition_)
- Uncalibrated airspeed sensor (_configuration issue_)
- Poor sensor placement on vehicle (_configuration issue_)
- Incorrect stall speed configuration (_configuration issue_)

Relevant parameters: [FW_AIRSPD_STALL](#fw_airspd_stall_table)

### First Principle Check

Validates whether the measured airspeed is consistent with the throttle and pitch integrators of the altitude and airspeed controller (TECS).
It is designed to detect slow decreases of the airspeed scale, typically seen when ice grows on the pitot tube.

If the sensor reads too low, the throttle integrator increases and the pitch integrator decreases to trim for the higher airspeed.

The check fails when:

```txt
tecs_status.throttle_integ > ASPD_FP_THR && tecs_status.pitch_integ < ASPD_FP_PTCH
```

The check only runs after 60 seconds of level flight on the selected airspeed sensor with [FW_USE_AIRSPD](#fw_use_airspd_table) enabled.
A failure persists until bit 4 of [ASPD_DO_CHECKS](#aspd_do_checks_table) is cleared, also with [ASPD_FS_T_START](#aspd_fs_t_start_table) > 0.

To tune the limits, plot `tecs_status.pitch_integ` against `tecs_status.throttle_integ` from healthy flights (after 60 seconds of level flight).
Set `ASPD_FP_THR` (positive) and `ASPD_FP_PTCH` (negative) such that no sample has the throttle integrator above and the pitch integrator below its limit at the same time.
Flights with a faulty sensor should end up beyond both limits.
A fault can be emulated by slowly reducing [ASPD_SCALE_n](#aspd_scale_n_table) while [ASPD_SCALE_APPLY](#aspd_scale_apply_table) is 0.

Common failure causes:

- Faulty or blocked airspeed sensor (_sensor fault_)
- Changed trim settings after tuning the limits (_configuration issue_)

Relevant parameters: [ASPD_FP_THR](#aspd_fp_thr_table), [ASPD_FP_PTCH](#aspd_fp_ptch_table), [FW_USE_AIRSPD](#fw_use_airspd_table), [FW_PSP_OFF](#fw_psp_off_table), [FW_THR_TRIM](#fw_thr_trim_table)

## Additional Configuration

To configure the delay before PX4 starts or stops using airspeed sensor data after it passes or fails validation, use:

[ASPD_FS_T_START](#aspd_fs_t_start_table): Delay after passing validation before the sensor is considered valid.

[ASPD_FS_T_STOP](#aspd_fs_t_stop_table): Delay after failing validation before the sensor is considered invalid.

## Приклади

### Flight 1: Blocked Pitot Tube during Rainy Conditions

During a fixed-wing flight in rainy conditions, the pitot tube became blocked.
The following configuration was used:

[ASPD_DO_CHECKS](#aspd_do_checks_table) = 5 ([missing data check](#missing-data-check) and [innovation check](#innovation-check) enabled) \
[ASPD_FS_INNOV](#aspd_fs_innov_table) = 4 \
[ASPD_FS_INTEG](#aspd_fs_integ_table) = 10 \
[FW_AIRSPD_STALL](#fw_airspd_stall_table) = 12 \
[ASPD_FS_T_STOP](#aspd_fs_t_stop_table) = 2

The figure below shows the incoming airspeed data, and the moment it was flagged invalid (1):

![Example 1: Rain Blockage](../../assets/advanced_config/airspeed_validation/rain_1.png)

In this scenario, the airspeed sensor was flagged as invalid by the innovation check.
The TAS scale innovation (2) exceeded the threshold specified by `ASPD_FS_INNOV`.
This exceedence is integrated until the `ASPD_FS_INTEG` threshold is reached (3).
This check triggered four seconds after the blockage occurred.
This delay consisted of:

- two seconds to accumulate enough error in the innovation integrator (per `ASPD_FS_INTEG`)
- two seconds to satisfy the `ASPD_FS_T_STOP` hold time before the failure was declared

![Example 1: Rain Blockage (Innovation Check)](../../assets/advanced_config/airspeed_validation/rain_2.png)

Had the [load factor check](#load-factor-check) been enabled, the check would have been triggered immediately.
The left plot shows that at the time of failure, the vehicle was flying more or less level (load factor 1).
When the airspeed suddenly dropped, the check would have triggered (4), as the measured airspeed would not have been enough for the observed flight condition:

![Example 1: Rain Blockage (Load Factor Check)](../../assets/advanced_config/airspeed_validation/rain_3.png)

## Параметри

Listed below are all the relevant parameters.

| Parameter                                                                                                                                                                     | Опис                                                                                                                                     | Used In                                                             |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------- |
| <a id="aspd_do_checks_table"></a>[ASPD_DO_CHECKS](../advanced_config/parameter_reference.md#ASPD_DO_CHECKS)                         | Bitmask to enable/disable individual airspeed validation checks.                                                         |                                                                     |
| <a id="aspd_fs_innov_table"></a>[ASPD_FS_INNOV](../advanced_config/parameter_reference.md#ASPD_FS_INNOV)                            | Innovation threshold between estimated and predicted TAS.                                                                | [Innovation Check](#innovation-check)                               |
| <a id="aspd_fs_integ_table"></a>[ASPD_FS_INTEG](../advanced_config/parameter_reference.md#ASPD_FS_INTEG)                            | Threshold the integral of the innovation must exceed before triggering failure.                                          | [Innovation Check](#innovation-check)                               |
| <a id="fw_airspd_stall_table"></a>[FW_AIRSPD_STALL](../advanced_config/parameter_reference.md#FW_AIRSPD_STALL)                      | Estimated stall speed of vehicle. If misconfigured, the load factor check may trigger.                   | [Load Factor Check](#load-factor-check)                             |
| <a id="fw_psp_off_table"></a>[FW_PSP_OFF](../advanced_config/parameter_reference.md#FW_PSP_OFF)                                     | Pitch at level flight. If misconfigured, the first principle check may not work as expected.             | [First Principle Check](#first-principle-check)                     |
| <a id="fw_thr_trim_table"></a>[FW_THR_TRIM](../advanced_config/parameter_reference.md#FW_THR_TRIM)                                  | Throttle trim value. If misconfigured, the first principle check may not work as expected.               | [First Principle Check](#first-principle-check)                     |
| <a id="aspd_fp_thr_table"></a>[ASPD_FP_THR](../advanced_config/parameter_reference.md#ASPD_FP_THR)                                  | Throttle integrator limit of the first principle check.                                                                  | [First Principle Check](#first-principle-check)                     |
| <a id="aspd_fp_ptch_table"></a>[ASPD_FP_PTCH](../advanced_config/parameter_reference.md#ASPD_FP_PTCH)                               | Pitch integrator limit of the first principle check.                                                                     | [First Principle Check](#first-principle-check)                     |
| <a id="fw_use_airspd_table"></a>[FW_USE_AIRSPD](../advanced_config/parameter_reference.md#FW_USE_AIRSPD)                            | Use airspeed for control. The first principle check only runs while enabled.                             | [First Principle Check](#first-principle-check)                     |
| <a id="aspd_fs_t_start_table"></a>[ASPD_FS_T_START](../advanced_config/parameter_reference.md#ASPD_FS_T_START) | Delay after passing validation before using sensor data. Affects how soon a recovered sensor is trusted. | All Checks                                                          |
| <a id="aspd_fs_t_stop_table"></a>[ASPD_FS_T_STOP](../advanced_config/parameter_reference.md#ASPD_FS_T_STOP)    | Delay after failure before declaring data invalid. Affects how quickly faults lead to rejection.         | All Checks                                                          |
| <a id="aspd_fallback_table"></a>[ASPD_FALLBACK](../advanced_config/parameter_reference.md#ASPD_FALLBACK)                                                 | Fallback mode when airspeed data is lost or invalid.                                                                     | System behavior (post-check)                     |
| <a id="aspd_scale_apply_table"></a>[ASPD_SCALE_APPLY](../advanced_config/parameter_reference.md#ASPD_SCALE_APPLY)                   | Controls if/when to apply estimated CAS scaling. Poor scaling can cause false innovation failures.       | [Innovation Check](#innovation-check) (indirect) |
| <a id="aspd_scale_n_table"></a>[ASPD_SCALE_n](../advanced_config/parameter_reference.md#ASPD_SCALE_1)                               | User-defined IAS to CAS scale override per sensor. May help when auto-scale estimation is unreliable.    | [Innovation Check](#innovation-check) (indirect) |
