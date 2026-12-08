// MAV_CMDs navigator acts on, for mavlink to check on receipt.
// See src/modules/mavlink/mavlink_command_rules.hpp.

// The altitude is taken as AMSL, so the global frame is the only one that is not misread.
MAVLINK_COMMAND(Command(MAV_CMD_DO_REPOSITION).commandOnly()
		.frames(MAV_FRAME_GLOBAL)
		.param(1, Number().optional())                                   // ground speed, <= 0 or NaN: default
		.param(2, Number().bitmask(MAV_DO_REPOSITION_FLAGS_CHANGE_MODE)) // RELATIVE_YAW is not supported
		.param(3, Ignored())                                             // loiter radius, not supported
		.param(4, Number().optional())                                   // yaw, NaN: unchanged
		.param(5, Latitude().optional())                                 // NaN: keep the position
		.param(6, Longitude().optional())
		.param(7, Number().optional()))                                  // NaN: keep the altitude
