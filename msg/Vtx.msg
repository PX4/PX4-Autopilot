uint64 timestamp # time since system start (microseconds)

uint8 BAND_NAME_LENGTH = 12
uint8 POWER_LABEL_LENGTH = 4

uint8 PROTOCOL_NONE = 0              # No protocol is detected, usually an error
uint8 PROTOCOL_SMART_AUDIO_V1 = 10
uint8 PROTOCOL_SMART_AUDIO_V2 = 20
uint8 PROTOCOL_SMART_AUDIO_V2_1 = 21
uint8 PROTOCOL_TRAMP = 100
uint8 protocol

uint8 DEVICE_UNKNOWN = 0
uint8 DEVICE_PEAK_THOR = 20
uint8 device

uint8 MODE_NORMAL = 0
uint8 MODE_PIT = 1
uint8 mode

# Band and Channel are 0-indexed! But the user expects a 1-indexed display!
int8 band        # Band number (0-23), negative values indicate frequency mode
int8 channel     # Channel number (0-15), negative values indicate frequency mode
uint16 frequency # Frequency in MHz, zero indicates unknown

uint8 band_letter   # Band letter as ASCII
uint8[12] band_name # Band name in ASCII without null termination

# Also 0-indexed, but the user expects a 1-indexed display!
int8 power_level     # Current power level (0-15), negative values indicate unknown
uint8[4] power_label # Current power label in ASCII without null termination

# Whether the VTX took the commanded frequency (band/channel or VTX_FREQUENCY)
uint8 FREQUENCY_STATE_UNKNOWN = 0   # nothing read back yet, or the VTX stopped answering
uint8 FREQUENCY_STATE_PENDING = 1   # a frequency was commanded and has not been read back since
uint8 FREQUENCY_STATE_CONFIRMED = 2 # read back after it was sent: the frequency, or the band and channel a VTX sets by index (SmartAudio FACTORY bands)
uint8 FREQUENCY_STATE_FAILED = 3    # the VTX refused it three times in a row or reads back another one, or the table has no frequency for it
uint8 frequency_state
uint64 readback_timestamp # time of the last settings readback from the VTX, 0 if there was none
