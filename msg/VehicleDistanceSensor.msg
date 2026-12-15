# Downward range along the selected sensor beam, including invalid returns.
# The estimator applies the attitude at the measurement time.

uint64 timestamp        # [us] Publication time
uint64 timestamp_sample # [us] Measurement time corrected for SENS_RNG_DELAY
uint32 device_id        # Selected sensor device ID
uint8 source            # [@enum SOURCE] Origin of the measurement
uint8 SOURCE_DISTANCE_SENSOR = 0
uint8 SOURCE_OPTICAL_FLOW = 1
uint8 selection_count   # Counts changes of the selected source

float32 distance        # [m] Unprojected distance
float32 variance        # [m^2] [@invalid NaN] Reported measurement variance
float32 min_distance    # [m] Lower measurement limit
float32 max_distance    # [m] Upper measurement limit
int8 signal_quality     # [%] [@range -1, 100] Unknown quality is -1

uint8 state             # [@enum STATE] Result of the range and signal checks
uint8 STATE_VALID = 0
uint8 STATE_TOO_CLOSE = 1
uint8 STATE_NO_RETURN = 2
uint8 STATE_BAD_QUALITY = 3

float32[3] beam_direction # [-] [@frame FRD] Unit vector along the beam
float32[3] position       # [m] [@frame FRD] Sensor position relative to the vehicle centre of gravity

uint8 ORB_QUEUE_LENGTH = 4

# TOPICS vehicle_distance_sensor
