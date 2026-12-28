---
pageClass: is-wide-page
---

# DronecanTunnel (UORB message)

Opaque byte stream carried over the DroneCAN tunnel (uavcan.tunnel.Broadcast).

dronecan_tunnel_tx holds data a CAN node sends, in order. dronecan_tunnel_rx holds the data a flight controller
received, one message per DroneCAN transfer.

**TOPICS:** dronecan_tunnel_tx dronecan_tunnel_rx

## Fields

| Назва                                         | Тип         | Unit [Frame] | Range/Enum            | Опис                                                                                                                    |
| --------------------------------------------- | ----------- | ------------ | --------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| <a id="fld_timestamp"></a>timestamp           | `uint64`    | us           |                       | Time since system start                                                                                                 |
| <a id="fld_node_id"></a>node_id               | `uint8`     |              |                       | Node ID of the sender, 0 for data to send                                                                               |
| <a id="fld_protocol"></a>protocol             | `uint8`     |              | [PROTOCOL](#PROTOCOL) | Protocol of the tunneled data                                                                                           |
| <a id="fld_channel_id"></a>channel_id         | `uint8`     |              |                       | Stream of the sender within the protocol (GNSS receiver instance for PROTOCOL_GPS_GENERIC)                              |
| <a id="fld_transfers_lost"></a>transfers_lost | `uint8`     |              |                       | Transfers from this sender lost before this one, at least; not counted after a silence over 1 s                         |
| <a id="fld_sequence"></a>sequence             | `uint16`    |              |                       | Message count for this sender, gaps are messages lost after reception; starts over at 0 when the sender is tracked anew |
| <a id="fld_len"></a>len                       | `uint8`     |              |                       | Number of valid bytes in data                                                                                           |
| <a id="fld_data"></a>data                     | `uint8[60]` |              |                       | Tunneled bytes                                                                                                          |

## Enums

### PROTOCOL {#PROTOCOL}

Used in field(s): [protocol](#fld_protocol)

| Назва                                                   | Тип     | Значення | Опис                                                    |
| ------------------------------------------------------- | ------- | -------- | ------------------------------------------------------- |
| <a id="#PROTOCOL_MAVLINK"></a> PROTOCOL_MAVLINK         | `uint8` | 0        | MAVLink                                                 |
| <a id="#PROTOCOL_MAVLINK2"></a> PROTOCOL_MAVLINK2       | `uint8` | 1        | MAVLink 2                                               |
| <a id="#PROTOCOL_GPS_GENERIC"></a> PROTOCOL_GPS_GENERIC | `uint8` | 2        | Byte stream of a GNSS receiver, in any of its protocols |
| <a id="#PROTOCOL_UNDEFINED"></a> PROTOCOL_UNDEFINED     | `uint8` | 255      | Undefined                                               |

## Constants

| Назва                                           | Тип     | Значення | Опис |
| ----------------------------------------------- | ------- | -------- | ---- |
| <a id="#ORB_QUEUE_LENGTH"></a> ORB_QUEUE_LENGTH | `uint8` | 128      |      |

## Source Message

[Source file (GitHub)](https://github.com/PX4/PX4-Autopilot/blob/main/msg/DronecanTunnel.msg)

:::details
Click here to see original file

```c
# Opaque byte stream carried over the DroneCAN tunnel (uavcan.tunnel.Broadcast)
#
# dronecan_tunnel_tx holds data a CAN node sends, in order. dronecan_tunnel_rx holds the data a flight controller
# received, one message per DroneCAN transfer.

uint64 timestamp # [us] Time since system start

uint8 node_id # [-] Node ID of the sender, 0 for data to send

uint8 protocol # [@enum PROTOCOL] Protocol of the tunneled data
uint8 PROTOCOL_MAVLINK = 0 # MAVLink
uint8 PROTOCOL_MAVLINK2 = 1 # MAVLink 2
uint8 PROTOCOL_GPS_GENERIC = 2 # Byte stream of a GNSS receiver, in any of its protocols
uint8 PROTOCOL_UNDEFINED = 255 # Undefined

uint8 channel_id # [-] Stream of the sender within the protocol (GNSS receiver instance for PROTOCOL_GPS_GENERIC)

uint8 transfers_lost # [-] Transfers from this sender lost before this one, at least; not counted after a silence over 1 s
uint16 sequence # [-] Message count for this sender, gaps are messages lost after reception; starts over at 0 when the sender is tracked anew

uint8 len # [-] Number of valid bytes in data
uint8[60] data # [-] Tunneled bytes

uint8 ORB_QUEUE_LENGTH = 128

# TOPICS dronecan_tunnel_tx dronecan_tunnel_rx
```

:::
