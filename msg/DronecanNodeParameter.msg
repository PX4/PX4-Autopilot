# DroneCAN node parameter
#
# Parameters of every known node are read once per log file and published for logging.

uint64 timestamp # [us] Time since system start

uint32 sequence    # [-] Increases with every message, echoed in DronecanNodeParameterAck

uint8 node_id      # [-] DroneCAN node ID
uint16 param_count # [-] Number of parameters exposed by the node

char[92] name # [-] Parameter name

uint8 value_type # [@enum VALUE_TYPE] Type of the parameter value
uint8 VALUE_TYPE_EMPTY = 0
uint8 VALUE_TYPE_INTEGER = 1
uint8 VALUE_TYPE_REAL = 2
uint8 VALUE_TYPE_BOOLEAN = 3
uint8 VALUE_TYPE_STRING = 4

int64 int_value       # [-] Value if value_type is INTEGER or BOOLEAN
float32 real_value    # [-] Value if value_type is REAL
char[32] string_value # [-] Value if value_type is STRING, truncated

uint8 ORB_QUEUE_LENGTH = 8
