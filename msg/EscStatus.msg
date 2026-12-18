uint64 timestamp # [us] Time since system start
uint8 CONNECTED_ESC_MAX = 12 # The number of ESCs supported (Motor1-Motor12)

uint8 ESC_CONNECTION_TYPE_PPM = 0 # Traditional PPM ESC
uint8 ESC_CONNECTION_TYPE_SERIAL = 1 # Serial Bus connected ESC
uint8 ESC_CONNECTION_TYPE_ONESHOT = 2 # One Shot PPM
uint8 ESC_CONNECTION_TYPE_I2C = 3 # I2C
uint8 ESC_CONNECTION_TYPE_CAN = 4 # CAN-Bus
uint8 ESC_CONNECTION_TYPE_DSHOT = 5 # DShot

uint16 counter # [-] Incremented by the writing thread everytime new data is stored

uint8 esc_count # [-] Number of connected ESCs. Their esc[] entries can have gaps, so this is not an index limit
uint8 esc_connectiontype # [@enum ESC_CONNECTION_TYPE] How ESCs connected to the system

uint16 esc_online_flags # [-] Bitmask of the ESCs that are online (bit 0 is esc[0])
uint16 esc_armed_flags # [-] Bitmask of the ESCs that are armed (bit 0 is esc[0])

EscReport[12] esc # One entry per ESC in actuator output order. actuator_function is the motor it drives
