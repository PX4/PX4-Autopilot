// MAV_CMDs commander acts on, for mavlink to check on receipt.
// See src/modules/mavlink/mavlink_command_rules.hpp.

// Mode, main and sub mode are each taken as a uint8_t.
MAVLINK_COMMAND(Command(MAV_CMD_DO_SET_MODE).commandOnly()
		.param(1, Number().integer().range(0.f, 255.f)) // MAV_MODE_FLAG
		.param(2, Number().integer().range(0.f, 255.f)) // PX4_CUSTOM_MAIN_MODE
		.param(3, Number().integer().range(0.f, 255.f))) // PX4_CUSTOM_SUB_MODE
