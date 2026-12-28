---
pageClass: is-wide-page
---

# MagnetometerBiasEstimate (UORB message)

**TOPICS:** magnetometer_bias_estimate

## Fields

| 명칭                                                 | 형식           | Unit [Frame] | Range/Enum | 설명                                                                             |
| -------------------------------------------------- | ------------ | ---------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------ |
| <a id="fld_timestamp"></a>timestamp                | `uint64`     |                                                                  |            | time since system start (microseconds)                      |
| <a id="fld_bias_x"></a>bias_x | `float32[4]` |                                                                  |            | estimated X-bias of all the sensors                                            |
| <a id="fld_bias_y"></a>bias_y | `float32[4]` |                                                                  |            | estimated Y-bias of all the sensors                                            |
| <a id="fld_bias_z"></a>bias_z | `float32[4]` |                                                                  |            | estimated Z-bias of all the sensors                                            |
| <a id="fld_valid"></a>valid                        | `bool[4]`    |                                                                  |            | true if the estimate has converged on the observed axes, unobserved axes are 0 |
| <a id="fld_stable"></a>stable                      | `bool[4]`    |                                                                  |            | true after 4 consecutive passed windows with rotation                          |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/MagnetometerBiasEstimate.msg)

:::details
Click here to see original file

```c
uint64 timestamp                # time since system start (microseconds)

float32[4] bias_x		# estimated X-bias of all the sensors
float32[4] bias_y		# estimated Y-bias of all the sensors
float32[4] bias_z		# estimated Z-bias of all the sensors

bool[4] valid			# true if the estimate has converged on the observed axes, unobserved axes are 0
bool[4] stable			# true after 4 consecutive passed windows with rotation
```

:::
