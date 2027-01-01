uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample

uint32 device_id          # unique device ID for the sensor that does not change between power cycles
bool is_external          # true if the sensor is not mounted on the flight controller board itself

float32 x                 # angular velocity in the FRD board frame X-axis in rad/s
float32 y                 # angular velocity in the FRD board frame Y-axis in rad/s
float32 z                 # angular velocity in the FRD board frame Z-axis in rad/s

float32 temperature       # temperature in degrees Celsius

uint32 error_count

uint8[3] clip_counter     # clip count per axis in the sample period

float32 vibration_metric  # amplitude of raw angular velocity above 50 Hz, sqrt(2) * RMS of the norm of the 1st order high-passed vector (rad/s)

uint8 samples             # number of raw samples that went into this message

uint8 ORB_QUEUE_LENGTH = 8
