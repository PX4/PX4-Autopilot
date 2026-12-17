# Local setpoint constraints in NED frame
# setting something to NaN means that no limit is provided

uint32 MESSAGE_VERSION = 0

uint64 timestamp	# time since system start (microseconds)

float32[2] original_setpoint   # velocities demanded
float32[2] adapted_setpoint    # velocities allowed
