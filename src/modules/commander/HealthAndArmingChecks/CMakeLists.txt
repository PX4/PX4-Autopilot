############################################################################
#
#   Copyright (c) 2022-2026 PX4 Development Team. All rights reserved.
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

set(health_and_arming_checks_srcs
	Common.cpp
	HealthAndArmingChecks.cpp

	checks/accelerometerCheck.cpp
	checks/airspeedCheck.cpp
	checks/armPermissionCheck.cpp
	checks/baroCheck.cpp
	checks/batteryCheck.cpp
	checks/companionComputerCheck.cpp
	checks/cpuResourceCheck.cpp
	checks/distanceSensorChecks.cpp
	checks/opticalFlowCheck.cpp
	checks/escCheck.cpp
	checks/estimatorCheck.cpp
	checks/failureDetectorCheck.cpp
	checks/flightTimeCheck.cpp
	checks/geofenceCheck.cpp
	checks/gnssRedundancyCheck.cpp
	checks/gyroCheck.cpp
	checks/homePositionCheck.cpp
	checks/imuConsistencyCheck.cpp
	checks/loggerCheck.cpp
	checks/magnetometerCheck.cpp
	checks/manualControlCheck.cpp
	checks/missionCheck.cpp
	checks/modeCheck.cpp
	checks/rallyPointCheck.cpp
	checks/navigatorCheck.cpp
	checks/offboardCheck.cpp
	checks/openDroneIDCheck.cpp
	checks/parachuteCheck.cpp
	checks/powerCheck.cpp
	checks/rcAndDataLinkCheck.cpp
	checks/rcCalibrationCheck.cpp
	checks/sdcardCheck.cpp
	checks/systemCheck.cpp
	checks/trafficAvoidanceCheck.cpp
	checks/vtolCheck.cpp
	checks/windCheck.cpp

	checks/externalChecks.cpp
)

if(CONFIG_NAVIGATOR_ADSB)
	list(APPEND health_and_arming_checks_srcs checks/daaCheck.cpp)
endif()

if(CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE)
	list(APPEND health_and_arming_checks_srcs checks/rallyPointRouteCheck.cpp)
endif()

px4_add_library(health_and_arming_checks ${health_and_arming_checks_srcs})

set_property(GLOBAL APPEND PROPERTY PX4_MODULE_CONFIG_FILES ${CMAKE_CURRENT_SOURCE_DIR}/esc_check_params.yaml)
add_dependencies(health_and_arming_checks mode_util)
target_link_libraries(health_and_arming_checks PRIVATE geo hysteresis px4_platform MotorFailureDetector)

px4_add_functional_gtest(SRC HealthAndArmingChecksTest.cpp
	LINKLIBS health_and_arming_checks mode_util
	)

px4_add_functional_gtest(SRC gnssRedundancyChecksTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC estimatorChecksTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC escChecksTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC batteryChecksTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC rallyPointRouteCheckTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC geofenceCheckTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC failureDetectorCheckTest.cpp LINKLIBS health_and_arming_checks mode_util)
px4_add_functional_gtest(SRC rallyPointCheckTest.cpp LINKLIBS health_and_arming_checks mode_util)

px4_add_functional_gtest(SRC trafficAvoidanceCheckTest.cpp LINKLIBS health_and_arming_checks mode_util)
