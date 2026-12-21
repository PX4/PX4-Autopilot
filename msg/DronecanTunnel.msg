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
