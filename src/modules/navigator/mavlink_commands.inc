// MAV_CMDs navigator acknowledges, and the mission items it executes that differ
// from the command, for mavlink to check on receipt.
// See src/modules/mavlink/mavlink_command_rules.hpp.

MAVLINK_COMMAND(Command(MAV_CMD_DO_SET_MISSION_CURRENT).commandOnly()
		.param(1, Number().integer().min(-1.f))                   // -1: keep the current item
		.param(2, Number().oneOf(MAV_BOOL_FALSE, MAV_BOOL_TRUE))) // reset the jump counters

MAVLINK_COMMAND(Command(MAV_CMD_NAV_TAKEOFF).missionOnly()
		.frames(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT)
		.param(1, Ignored())             // minimum pitch, not used; QGC sets it
		.param(4, Number().optional())   // yaw in degrees
		.param(5, Latitude().optional())
		.param(6, Longitude().optional())
		.param(7, Number().optional()))
