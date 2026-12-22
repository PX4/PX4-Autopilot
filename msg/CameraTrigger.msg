uint64 timestamp	# time since system start (microseconds)
uint64 timestamp_utc # UTC timestamp

uint32 seq		# Image sequence number
bool feedback	# Trigger feedback from camera
uint8 seq_reset_counter	# Incremented each time the trigger sequence is reset, not set if feedback is true

uint32 ORB_QUEUE_LENGTH = 2
