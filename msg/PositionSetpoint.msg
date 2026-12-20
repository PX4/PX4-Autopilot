# Global position setpoint
#
# A single setpoint of the PositionSetpointTriplet (previous, current, next).
# Only used as a nested type of PositionSetpointTriplet: it is not published on its own.
# Set by the navigator and consumed by the position controllers and flight tasks.

uint64 timestamp # [us] Time since system start

bool valid # True if the setpoint is valid
uint8 type # [@enum SETPOINT_TYPE] Setpoint type, adjusts the behavior of the position controller
uint8 SETPOINT_TYPE_POSITION = 0 # Position setpoint
uint8 SETPOINT_TYPE_VELOCITY = 1 # Velocity setpoint
uint8 SETPOINT_TYPE_LOITER = 2 # Loiter setpoint
uint8 SETPOINT_TYPE_TAKEOFF = 3 # Takeoff setpoint
uint8 SETPOINT_TYPE_LAND = 4 # Land setpoint, altitude must be ignored, descend until landing
uint8 SETPOINT_TYPE_IDLE = 5 # Do nothing, switch off motors or keep at idle speed (multicopter)

uint8 frame # [@enum FRAME] Frame the position fields below (lat/lon/alt or x/y/z) are given in
uint8 FRAME_GLOBAL = 0                  # WGS84 (MSL altitude)
uint8 FRAME_LOCAL_NED = 1               # NED local tangent frame (x: North, y: East, z: Down)
uint8 FRAME_GLOBAL_RELATIVE_ALT = 3     # Altitude is relative to home
uint8 FRAME_GLOBAL_INT = 5              # Same as FRAME_GLOBAL but coordinates are int32
uint8 FRAME_GLOBAL_RELATIVE_ALT_INT = 6 # Same as FRAME_GLOBAL_RELATIVE_ALT but int32 coords
uint8 FRAME_GLOBAL_TERRAIN_ALT = 10     # Altitude is meters above terrain (AGL)
uint8 FRAME_GLOBAL_TERRAIN_ALT_INT = 11 # Same as FRAME_GLOBAL_TERRAIN_ALT but int32 coords

float32 vx # [m/s] [@frame NED] Velocity setpoint along the north axis
float32 vy # [m/s] [@frame NED] Velocity setpoint along the east axis
float32 vz # [m/s] [@frame NED] Velocity setpoint along the down axis

float64 lat # [deg] Latitude, only used when frame is global
float64 lon # [deg] Longitude, only used when frame is global
float32 alt # [m] [@invalid NaN If unused] Altitude setpoint, in the reference given by alt_ref. Only used when frame is global
uint8 alt_ref # [@enum ALT_REF] Reference of alt. An unset reference means the setpoint has no valid altitude
uint8 ALT_REF_UNSET = 0 # Not set: alt is not valid
uint8 ALT_REF_AMSL = 1 # Above mean sea level
uint8 ALT_REF_TERRAIN = 2 # Above the terrain below the vehicle, which follows the terrain along the whole leg

float32 x # [m] [@frame NED] North from local frame. Only used when frame is FRAME_LOCAL_NED
float32 y # [m] [@frame NED] East from local frame. Only used when frame is FRAME_LOCAL_NED
float32 z # [m] [@frame NED] Down from local frame. Only used when frame is FRAME_LOCAL_NED

float32 yaw # [rad] [@range -pi, pi] [@invalid NaN Leave to flight task] Heading setpoint, only used in hover

float32 loiter_radius # [m] [@range 0, INF] Loiter major axis radius
float32 loiter_minor_radius # [m] [@range 0, INF] Loiter minor axis radius (used for non-circular loiter shapes)
bool loiter_direction_counter_clockwise # Loiter direction is clockwise by default and can be changed using this field
float32 loiter_orientation # [rad] [@range -pi, pi] Orientation of the loiter major axis with respect to true north
uint8 loiter_pattern # [@enum LOITER_TYPE] Loiter pattern to follow
uint8 LOITER_TYPE_ORBIT = 0 # Circular pattern
uint8 LOITER_TYPE_FIGUREEIGHT = 1 # Pattern resembling an 8

float32 acceptance_radius # [m] Horizontal acceptance radius
float32 alt_acceptance_radius # [m] [@invalid NaN Let the navigator and guidance choose] Vertical acceptance radius

float32 course # [rad] [@range -pi, pi] [@invalid NaN If unused] Course setpoint: desired direction of motion over the ground
float32 cruising_speed # [m/s] [@invalid NaN or non-positive to use the default] Generally desired cruising speed (not a hard constraint)
bool gliding_enabled # Commands the vehicle to glide if the capability is available (fixed-wing only)
float32 cruising_throttle # [-] [@range 0, 1] [@invalid NaN or negative to use the default] Generally desired cruising throttle (not a hard constraint), only has an effect for rover
