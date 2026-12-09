// MAV_CMDs payload_deliverer acknowledges, for mavlink to check on receipt.
// In a mission, navigator passes them on as a vehicle_command, so the rules cover mission items too.
// See src/modules/mavlink/mavlink_command_rules.hpp.

MAVLINK_COMMAND(Command(MAV_CMD_DO_GRIPPER)
		.param(1, Ignored()) // gripper ID: PX4 has one gripper and operates it for any ID
		.param(2, Number().oneOf(GRIPPER_ACTION_RELEASE, GRIPPER_ACTION_GRAB)))
