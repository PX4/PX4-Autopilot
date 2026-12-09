// MAV_CMDs navigator acknowledges, for mavlink to check on receipt.
// See src/modules/mavlink/mavlink_command_rules.hpp.

MAVLINK_COMMAND(Command(MAV_CMD_DO_SET_MISSION_CURRENT).commandOnly()
		.param(1, Number().integer().min(-1.f))                   // -1: keep the current item
		.param(2, Number().oneOf(MAV_BOOL_FALSE, MAV_BOOL_TRUE))) // reset the jump counters
