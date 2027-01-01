# DroneCAN node parameter acknowledgement
#
# Sent by the logger after it handled a dronecan_node_parameter, so that the sender does not overflow the topic queue.

uint64 timestamp # [us] Time since system start

uint32 sequence # [-] Sequence of the acknowledged dronecan_node_parameter
