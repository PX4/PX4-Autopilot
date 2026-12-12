uint64 timestamp                      # time since system start (microseconds)
uint64 mission_timestamp              # mission.timestamp used for the last RTL_TYPE 7 route evaluation, zero for other types

uint32 safe_points_id 		      # unique ID of active set of safe_point_items
bool is_evaluation_pending 	      # flag if the return point needs reevaluation (e.g. new safe points available, but need loading).

bool has_vtol_approach 		      # flag if approaches are defined for current RTL_TYPE parameter setting

uint8 rtl_type	      		      # Selected Return type
uint8 safe_point_index 		      # index of the chosen safe point, UINT8_MAX if no rally point was chosen

uint8 RTL_STATUS_TYPE_NONE=0       		# Evaluation pending (e.g. rally points loading), or RTL_TYPE 7 has no route
uint8 RTL_STATUS_TYPE_DIRECT_SAFE_POINT=1 	# chosen to directly go to a safe point or home position
uint8 RTL_STATUS_TYPE_DIRECT_MISSION_LAND=2 	# going straight to the beginning of the mission landing
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION=3 		# Following the mission from start index to mission landing. Start index is current WP if in Mission mode, and closest WP otherwise.
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE=4 	# Following the mission in reverse from start index to the beginning of the mission. Start index is previous WP if in Mission mode, and closest WP otherwise.
uint8 RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT=5 # Following the mission route to a rally point, the mission landing or Home (RTL_TYPE 7). NONE while it has no route.
