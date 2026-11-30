# Surface Vehicle Course Setpoint
#
# Course setpoint for surface vehicles, on land or on water (rovers, boats).
# Published by the position controllers of rover_ackermann, rover_differential and rover_mecanum,
# which follow surface_vehicle_position_setpoint by pure pursuit, and by their Guided Course mode.
# Can be sent from ROS 2 over uXRCE-DDS (/fmu/in/surface_vehicle_course_setpoint).
# The course controllers of these modules turn it into surface_vehicle_attitude_setpoint and
# surface_vehicle_speed_setpoint; rover_mecanum with a valid speed publishes only a body-frame
# speed setpoint along the course setpoint.
# The vehicle tries to make its course over ground follow the course setpoint, as with the fixed-wing
# course hold: vehicles that steer by heading correct their heading by the estimated drift angle, and so
# does rover_mecanum when the speed is NaN; with a speed, rover_mecanum drives along the course setpoint
# directly. There is no desired track, so a sideways offset is not corrected. To follow a desired track,
# publish surface_vehicle_position_setpoint instead.
#
# A valid course setpoint is held until a NaN one is received or the mode changes.
# With a NaN course setpoint and a valid speed, the speed is still commanded: rover_ackermann and
# rover_differential keep the current heading, rover_mecanum drives along its body x axis.
# With both NaN, the course controller stops.
#
# With a NaN speed, the speed controller is deactivated and the heading is turned so that the thrust
# commanded externally in surface_vehicle_thrust_setpoint drives the vehicle along the course setpoint
# (the sign of its x gives forwards or reverse; rover_mecanum also aligns any x/y thrust direction with
# the course setpoint). The publisher must then also publish surface_vehicle_thrust_setpoint, otherwise
# the last thrust of the speed controller stays applied.

uint64 timestamp # [us] Time since system start
float32 course # [rad] [@range -pi, pi] [@frame NED] [@invalid NaN No course setpoint; see description] Course over ground to hold
float32 speed # [m/s] [@range -inf, inf] [@invalid NaN Speed not controlled; thrust from surface_vehicle_thrust_setpoint] Cruising speed; a negative value drives the vehicle in reverse (rear first) along the course setpoint
float32 yaw # [rad] [@range -pi, pi] [@frame NED] [@invalid NaN Not considered] Currently unused. Only for omnidirectional vehicles: vehicle yaw while holding the course.
