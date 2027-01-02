uint64 timestamp	# time since system start (microseconds)

uint8 ORB_QUEUE_LENGTH = 8
uint8 RETRY = 128	# Set on a retry in request_type. Responses carry the original type.

uint16 client_id
uint8 request_type	# id/read/write/clear
uint8 item			# dm_item_t
uint32 index
uint8[56] data
uint32 data_length

uint8[4] request_id	# Opaque operation token. Zero is untagged. Keep it on retry.
