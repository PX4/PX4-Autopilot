---
pageClass: is-wide-page
---

# RtlTimeEstimate (UORB message)

**TOPICS:** rtl_time_estimate

## Fields

| Назва                                                                                                                        | Тип       | Unit [Frame] | Range/Enum | Опис                                                                                                                                                |
| ---------------------------------------------------------------------------------------------------------------------------- | --------- | ---------------------------------------------------------------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                                                                                          | `uint64`  |                                                                  |            | time since system start (microseconds)                                                                                           |
| <a id="fld_valid"></a>valid                                                                                                  | `bool`    |                                                                  |            | Flag indicating whether the time estimates are valid                                                                                                |
| <a id="fld_time_estimate"></a>time_estimate                                                             | `float32` | s                                                                |            | Estimated time for Return                                                                                                                           |
| <a id="fld_safe_time_estimate"></a>safe_time_estimate                              | `float32` | s                                                                |            | Same as time_estimate, but with safety factor and safety margin included (factor\*t + margin)               |
| <a id="fld_min_safe_time_estimate"></a>min_safe_time_estimate | `float32` | s                                                                |            | Lowest safe_time_estimate of the possible Return destinations, used by the distance-aware return failsafe |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/RtlTimeEstimate.msg)

:::details
Click here to see original file

```c
uint64 timestamp # time since system start (microseconds)

bool valid # Flag indicating whether the time estimates are valid
float32 time_estimate # [s] Estimated time for Return
float32 safe_time_estimate # [s] Same as time_estimate, but with safety factor and safety margin included (factor*t + margin)
float32 min_safe_time_estimate # [s] Lowest safe_time_estimate of the possible Return destinations, used by the distance-aware return failsafe
```

:::
