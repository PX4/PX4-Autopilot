---
pageClass: is-wide-page
---

# CameraTrigger (повідомлення UORB)

**TOPICS:** camera_trigger

## Fields

| Назва                                                                                         | Тип      | Unit [Frame] | Range/Enum | Опис                                                                             |
| --------------------------------------------------------------------------------------------- | -------- | ---------------------------------------------------------------- | ---------- | -------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                                                           | `uint64` |                                                                  |            | time since system start (microseconds)                        |
| <a id="fld_timestamp_utc"></a>timestamp_utc                              | `uint64` |                                                                  |            | UTC timestamp                                                                    |
| <a id="fld_seq"></a>seq                                                                       | `uint32` |                                                                  |            | Image sequence number                                                            |
| <a id="fld_feedback"></a>feedback                                                             | `bool`   |                                                                  |            | Trigger feedback from camera                                                     |
| <a id="fld_seq_reset_counter"></a>seq_reset_counter | `uint8`  |                                                                  |            | Incremented each time the trigger sequence is reset, not set if feedback is true |

## Constants

| Назва                                                                                     | Тип      | Значення | Опис |
| ----------------------------------------------------------------------------------------- | -------- | -------- | ---- |
| <a id="#ORB_QUEUE_LENGTH"></a> ORB_QUEUE_LENGTH | `uint32` | 2        |      |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/CameraTrigger.msg)

:::details
Click here to see original file

```c
uint64 timestamp	# time since system start (microseconds)
uint64 timestamp_utc # UTC timestamp

uint32 seq		# Image sequence number
bool feedback	# Trigger feedback from camera
uint8 seq_reset_counter	# Incremented each time the trigger sequence is reset, not set if feedback is true

uint32 ORB_QUEUE_LENGTH = 2
```

:::
