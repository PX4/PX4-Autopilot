---
pageClass: is-wide-page
---

# CanInterfaceStatus (повідомлення UORB)

**TOPICS:** can_interface_status

## Fields

| Назва                                                    | Тип       | Unit [Frame] | Range/Enum | Опис                                                        |
| -------------------------------------------------------- | --------- | ---------------------------------------------------------------- | ---------- | ----------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp                      | `uint64`  |                                                                  |            | time since system start (microseconds)   |
| <a id="fld_interface"></a>interface                      | `uint8`   |                                                                  |            |                                                             |
| <a id="fld_io_errors"></a>io_errors | `uint64`  |                                                                  |            |                                                             |
| <a id="fld_frames_tx"></a>frames_tx | `uint64`  |                                                                  |            |                                                             |
| <a id="fld_frames_rx"></a>frames_rx | `uint64`  |                                                                  |            |                                                             |
| <a id="fld_bus_load"></a>bus_load   | `float32` |                                                                  |            | estimated fraction of the bitrate in use, filtered over 3 s |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/CanInterfaceStatus.msg)

:::details
Click here to see original file

```c
uint64 timestamp		# time since system start (microseconds)
uint8 interface

uint64 io_errors
uint64 frames_tx
uint64 frames_rx

float32 bus_load	# estimated fraction of the bitrate in use, filtered over 3 s
```

:::
