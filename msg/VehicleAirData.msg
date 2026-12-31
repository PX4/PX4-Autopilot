# Vehicle air data
#
# Data from the currently selected barometer (plus ambient temperature from the source specified in temperature_source).
# Includes calculated data such as barometric altitude and air density.

uint64 timestamp             # [us] Time since system start
uint64 timestamp_sample      # [us] Timestamp of the raw data
uint32 baro_device_id        # Unique device ID for the selected barometer
float32 baro_alt_meter       # [m] Altitude above MSL calculated from temperature compensated baro sensor data using an ISA corrected for sea level pressure SENS_BARO_QNH. If SENS_OAT_SRC is not 0 (Disabled), the change from the takeoff altitude is scaled for the outside air temperature.
float32 baro_pressure_pa     # [Pa] Absolute pressure
float32 ambient_temperature  # [degC] Ambient temperature
uint8 temperature_source     # [@enum SOURCE] Source of ambient_temperature
uint8 SOURCE_DEFAULT = 0 # Default temperature (15°C)
uint8 SOURCE_EXTERNAL_BARO = 1 # External barometer
uint8 SOURCE_AIRSPEED = 2 # Airspeed (differential pressure) sensor
uint8 SOURCE_OUTSIDE_AIR = 3 # Outside air temperature at takeoff (SENS_OAT_SRC), adjusted for height at the standard lapse rate
float32 rho                  # [kg/m^3] Air density
uint8 calibration_count      # Calibration changed counter. Monotonically increases whenever calibration changes.
