############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/..)

px4_add_functional_gtest(SRC test_geofence.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_mission_base.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_mission_vtol_transition.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_RTL.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_mission_block_yaw.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_prec_land.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_geofence_paths.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_geofence_margin.cpp LINKLIBS modules__navigator modules__dataman)
px4_add_functional_gtest(SRC test_contingency_geofence_breach.cpp LINKLIBS modules__navigator modules__dataman)
if(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	px4_add_functional_gtest(SRC test_mission_feasibility_geofence.cpp LINKLIBS modules__navigator modules__dataman)
endif()

if(CONFIG_MODULES_VISION_TARGET_ESTIMATOR)
	px4_add_functional_gtest(SRC test_prec_takeoff.cpp LINKLIBS modules__navigator modules__dataman)
	px4_add_functional_gtest(SRC test_prec_takeoff_integration.cpp LINKLIBS modules__navigator modules__dataman)
	# observes the precision landing state through prec_land_status, only published with the vision target estimator
	px4_add_functional_gtest(SRC test_prec_land_behavior.cpp LINKLIBS modules__navigator modules__dataman)
endif()

if(CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE)
	px4_add_functional_gtest(SRC test_mission_route_cache.cpp LINKLIBS modules__navigator navigator_mission_route modules__dataman)
	px4_add_functional_gtest(SRC test_mission_route_geofence.cpp LINKLIBS modules__navigator navigator_mission_route_planner modules__dataman)
	px4_add_functional_gtest(SRC test_mission_route_join.cpp LINKLIBS modules__navigator modules__dataman)
	px4_add_functional_gtest(SRC test_mission_route_projection.cpp LINKLIBS modules__navigator navigator_mission_route_planner)
	px4_add_functional_gtest(SRC test_mission_route_planner.cpp LINKLIBS modules__navigator navigator_mission_route_planner)
	px4_add_functional_gtest(SRC test_RTL_mission_safe_point_follow.cpp LINKLIBS modules__navigator modules__dataman)
endif()
