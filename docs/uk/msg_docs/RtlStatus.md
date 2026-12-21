---
pageClass: is-wide-page
---

# RtlStatus (UORB повідомлення)

**TOPICS:** rtl_status

## Fields

| Назва                                                                                                 | Тип      | Unit [Frame] | Range/Enum | Опис                                                                                                                                                               |
| ----------------------------------------------------------------------------------------------------- | -------- | ---------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| <a id="fld_timestamp"></a>timestamp                                                                   | `uint64` |                                                                  |            | time since system start (microseconds)                                                                                                          |
| <a id="fld_safe_points_id"></a>safe_points_id               | `uint32` |                                                                  |            | unique ID of active set of safe_point_items                                                                              |
| <a id="fld_is_evaluation_pending"></a>is_evaluation_pending | `bool`   |                                                                  |            | flag if the return point needs reevaluation (e.g. new safe points available, but need loading). |
| <a id="fld_has_vtol_approach"></a>has_vtol_approach         | `bool`   |                                                                  |            | flag if approaches are defined for current RTL_TYPE parameter setting                                                                         |
| <a id="fld_rtl_type"></a>rtl_type                                                | `uint8`  |                                                                  |            | Selected Return type                                                                                                                                               |
| <a id="fld_safe_point_index"></a>safe_point_index           | `uint8`  |                                                                  |            | index of the chosen safe point, UINT8_MAX if no rally point was chosen                                                                        |

## Constants

| Назва                                                                                                                                                                                                                           | Тип     | Значення | Опис                                                                                                                                                                                        |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------- | -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="#RTL_STATUS_TYPE_NONE"></a> RTL_STATUS_TYPE_NONE                                                                                                          | `uint8` | 0        | Evaluation pending (e.g. rally points loading), or RTL_TYPE 7 has no route                                          |
| <a id="#RTL_STATUS_TYPE_DIRECT_SAFE_POINT"></a> RTL_STATUS_TYPE_DIRECT_SAFE_POINT                                      | `uint8` | 1        | chosen to directly go to a safe point or home position                                                                                                                                      |
| <a id="#RTL_STATUS_TYPE_DIRECT_MISSION_LAND"></a> RTL_STATUS_TYPE_DIRECT_MISSION_LAND                                  | `uint8` | 2        | going straight to the beginning of the mission landing                                                                                                                                      |
| <a id="#RTL_STATUS_TYPE_FOLLOW_MISSION"></a> RTL_STATUS_TYPE_FOLLOW_MISSION                                                                 | `uint8` | 3        | Following the mission from start index to mission landing. Start index is current WP if in Mission mode, and closest WP otherwise.                          |
| <a id="#RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE"></a> RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE                            | `uint8` | 4        | Following the mission in reverse from start index to the beginning of the mission. Start index is previous WP if in Mission mode, and closest WP otherwise. |
| <a id="#RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT"></a> RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT | `uint8` | 5        | Following the mission route to a rally point, the mission landing or Home (RTL_TYPE 7). NONE while it has no route. |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/RtlStatus.msg)

:::details
Click here to see original file

```c
uint64 timestamp                      # time since system start (microseconds)

uint32 safe_points_id 		      # unique ID of active set of safe_point_items
bool is_evaluation_pending 	      # flag if the return point needs reevaluation (e.g. new safe points available, but need loading).

bool has_vtol_approach 		      # flag if approaches are defined for current RTL_TYPE parameter setting

uint8 rtl_type	      		      # Selected Return type
uint8 safe_point_index 		      # index of the chosen safe point, UINT8_MAX if no rally point was chosen

uint8 RTL_STATUS_TYPE_NONE=0       		# Evaluation pending (e.g. rally points loading), or RTL_TYPE 7 has no route
uint8 RTL_STATUS_TYPE_DIRECT_SAFE_POINT=1 	# chosen to directly go to a safe point or home position
uint8 RTL_STATUS_TYPE_DIRECT_MISSION_LAND=2 	# going straight to the beginning of the mission landing
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION=3 		# Following the mission from start index to mission landing. Start index is current WP if in Mission mode, and closest WP otherwise.
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE=4 	# Following the mission in reverse from start index to the beginning of the mission. Start index is previous WP if in Mission mode, and closest WP otherwise.
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT=5 # Following the mission route to a rally point, the mission landing or Home (RTL_TYPE 7). NONE while it has no route.
```

:::
