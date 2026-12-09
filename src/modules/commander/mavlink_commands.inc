// MAV_CMDs commander acknowledges, for mavlink to check on receipt.
// Commander may only switch the mode and leave the rest to another module, e.g. navigator,
// so the rules cover what that module reads too.
// See src/modules/mavlink/mavlink_command_rules.hpp.

// Mode, main and sub mode are each taken as a uint8_t.
MAVLINK_COMMAND(Command(MAV_CMD_DO_SET_MODE).commandOnly()
		.param(1, Number().integer().range(0.f, 255.f))  // MAV_MODE_FLAG
		.param(2, Number().integer().range(0.f, 255.f))  // PX4_CUSTOM_MAIN_MODE
		.param(3, Number().integer().range(0.f, 255.f))) // PX4_CUSTOM_SUB_MODE

// Applied by navigator. The altitude is taken as AMSL, so the global frame is the only one that is not misread.
MAVLINK_COMMAND(Command(MAV_CMD_DO_REPOSITION).commandOnly()
		.frames(MAV_FRAME_GLOBAL)
		.param(1, Number().optional())                                   // ground speed, <= 0 or NaN: default
		.param(2, Number().bitmask(MAV_DO_REPOSITION_FLAGS_CHANGE_MODE)) // RELATIVE_YAW is not supported
		.param(3, Ignored())                                             // loiter radius, not supported
		.param(4, Number().optional())                                   // yaw, NaN: unchanged
		.param(5, Latitude().optional())                                 // NaN: keep the position
		.param(6, Longitude().optional())
		.param(7, Number().optional()))                                  // NaN: keep the altitude

// Applied by navigator. The altitude is taken as AMSL, so a frame in param2 other than the global one would be misread.
MAVLINK_COMMAND(Command(MAV_CMD_DO_CHANGE_ALTITUDE).commandOnly()
		.param(1, Number().optional()) // NaN: keep the altitude
		.param(2, Number().oneOf(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_INT)))

// Applied by the orbit flight task (multicopter) or navigator (fixed-wing, which only uses the radius and center).
// The altitude is taken as AMSL. Param4, the number of orbits, is not supported: only 0 (forever) or NaN pass.
MAVLINK_COMMAND(Command(MAV_CMD_DO_ORBIT).commandOnly()
		.frames(MAV_FRAME_GLOBAL)
		.param(1, Number().optional()) // radius, the sign is the direction; NaN: default
		.param(2, Number().optional()) // velocity; NaN: default
		.param(3, Number().optional().oneOf(ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER,
				ORBIT_YAW_BEHAVIOUR_HOLD_INITIAL_HEADING, ORBIT_YAW_BEHAVIOUR_UNCONTROLLED,
				ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE, ORBIT_YAW_BEHAVIOUR_RC_CONTROLLED,
				ORBIT_YAW_BEHAVIOUR_UNCHANGED))
		.param(5, Latitude().optional()) // NaN: the current position
		.param(6, Longitude().optional())
		.param(7, Number().optional()))  // NaN: the current altitude

// Applied by navigator. The altitude is taken as AMSL. As a mission item, navigator declares it.
MAVLINK_COMMAND(Command(MAV_CMD_NAV_TAKEOFF).commandOnly()
		.frames(MAV_FRAME_GLOBAL)
		.param(1, Ignored())             // minimum pitch, not used; QGC sends -1 for multicopters
		.param(4, Number().optional())   // yaw in degrees, the course after the climbout for fixed-wing
		.param(5, Latitude().optional()) // NaN or 0: the current position
		.param(6, Longitude().optional())
		.param(7, Number().optional()))
