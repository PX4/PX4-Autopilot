uint64 timestamp # time since system start (microseconds)

# Request to PX4 to get the hash of a message, to check for message compatibility
#
# PX4 uses only the part of topic_name after the last '/', and matches it against the unversioned uORB topic name.
# DDS topic names with a version suffix (e.g. /fmu/out/vehicle_status_v<N>) are not matched and return success=false.
# The response hash describes the message definition in the running firmware (the latest version),
# not older versions that the ROS 2 message translation node converts.

uint16 LATEST_PROTOCOL_VERSION = 1 # Current version of this protocol. Increase this whenever the MessageFormatRequest or MessageFormatResponse changes.

uint16 protocol_version           # Must be set to LATEST_PROTOCOL_VERSION. Do not change this field, it must be the first field after the timestamp

char[50] topic_name  # Topic name without version suffix, e.g. /fmu/in/vehicle_command. Must contain a '/' and be null-terminated
