############################################################################
#
#   Copyright (c) 2015-2023 PX4 Development Team. All rights reserved.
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

set(LIBDRONECAN_DIR ${PX4_SOURCE_DIR}/src/drivers/uavcan/libdronecan)
set(LIBDRONECAN_DIR_DRIVERS ${PX4_SOURCE_DIR}/src/drivers/uavcan/uavcan_drivers)

set(DSDLC_DIR "${PX4_SOURCE_DIR}/src/drivers/uavcan/libdronecan/dsdl")

px4_add_git_submodule(TARGET git_uavcan_dsdl PATH ${DSDLC_DIR})
px4_add_git_submodule(TARGET git_uavcan_pydronecan PATH ${LIBDRONECAN_DIR}/libuavcan/dsdl_compiler/pydronecan)

set(UAVCAN_PLATFORM "generic")

if(CONFIG_ARCH_CHIP)
	if(${CONFIG_NET_CAN} MATCHES "y")
		set(UAVCAN_DRIVER "socketcan")
	elseif(${CONFIG_ARCH_CHIP} MATCHES "kinetis")
		set(UAVCAN_DRIVER "kinetis")
	elseif(${CONFIG_ARCH_CHIP} MATCHES "stm32h7")
		set(UAVCAN_DRIVER "stm32h7")
	elseif(${CONFIG_ARCH_CHIP} MATCHES "stm32")
		set(UAVCAN_DRIVER "stm32")
	endif()
endif()

if(NOT DEFINED UAVCAN_DRIVER)
	message(FATAL_ERROR "UAVCAN_DRIVER not set")
endif()

if(NOT config_uavcan_num_ifaces)
	message(FATAL_ERROR "config_uavcan_num_ifaces not set")
endif()

if(CONFIG_LIB_TFLM)
	set(UAVCAN_IMPLEMENT_PLACEMENT_NEW 0)
else()
	set(UAVCAN_IMPLEMENT_PLACEMENT_NEW 1)
endif()

# A pool block holds a TX queue entry, which holds a whole frame. The stm32h7 driver and SocketCAN on a NuttX built
# with CAN FD run CAN FD, so other drivers build classic, allyes builds included.
if(CONFIG_UAVCAN_CANFD AND ("${UAVCAN_DRIVER}" STREQUAL "stm32h7" OR ("${UAVCAN_DRIVER}" STREQUAL "socketcan" AND CONFIG_NET_CAN_CANFD)))
	set(UAVCAN_SUPPORT_CANFD 1)
	set(UAVCAN_MEM_POOL_BLOCK_SIZE 96)
else()
	if(CONFIG_UAVCAN_CANFD)
		message(WARNING "UAVCAN_CANFD: the ${UAVCAN_DRIVER} UAVCAN driver has no CAN FD, building classic")
	endif()
	set(UAVCAN_SUPPORT_CANFD 0)
	set(UAVCAN_MEM_POOL_BLOCK_SIZE 48)
endif()

# SocketCAN can't signal transmit completion, so libuavcan refills the mailboxes only when PX4 spins it
if("${UAVCAN_DRIVER}" STREQUAL "socketcan")
	set(UAVCAN_TX_DRAIN_UNTIL_REFUSED 1)
else()
	set(UAVCAN_TX_DRAIN_UNTIL_REFUSED 0)
endif()

string(TOUPPER "${PX4_PLATFORM}" OS_UPPER)
string(TOUPPER "${UAVCAN_DRIVER}" UAVCAN_DRIVER_UPPER)
add_definitions(
	-DUAVCAN_${UAVCAN_DRIVER_UPPER}_${OS_UPPER}=1
	-DUAVCAN_${UAVCAN_DRIVER_UPPER}_NUM_IFACES=${config_uavcan_num_ifaces}
	-DUAVCAN_NUM_IFACES=${config_uavcan_num_ifaces}
	-DUAVCAN_CPP_VERSION=UAVCAN_CPP03
	-DUAVCAN_DRIVER=uavcan_${UAVCAN_DRIVER}
	-DUAVCAN_IMPLEMENT_PLACEMENT_NEW=${UAVCAN_IMPLEMENT_PLACEMENT_NEW}
	-DUAVCAN_MEM_POOL_BLOCK_SIZE=${UAVCAN_MEM_POOL_BLOCK_SIZE}
	-DUAVCAN_SUPPORT_CANFD=${UAVCAN_SUPPORT_CANFD}
	-DUAVCAN_TX_DRAIN_UNTIL_REFUSED=${UAVCAN_TX_DRAIN_UNTIL_REFUSED}
	-DUAVCAN_NO_ASSERTIONS
	-DUAVCAN_PLATFORM=${UAVCAN_PLATFORM}
)

add_compile_options(
	-Wno-cast-align # TODO: fix and enable
	-Wno-deprecated-copy # TODO: fix
	-Wno-address-of-packed-member
)
set(CMAKE_WARN_DEPRECATED OFF CACHE BOOL "" FORCE) # silence libuavcan deprecation warning for now (TODO: fix and remove)
add_subdirectory(${LIBDRONECAN_DIR} libdronecan EXCLUDE_FROM_ALL)
add_dependencies(uavcan prebuild_targets)

# driver
add_subdirectory(${LIBDRONECAN_DIR_DRIVERS}/${UAVCAN_DRIVER}/driver libuavcan_drivers EXCLUDE_FROM_ALL)
target_include_directories(uavcan_${UAVCAN_DRIVER}_driver PUBLIC
	${LIBDRONECAN_DIR}/libuavcan/include
	${LIBDRONECAN_DIR}/libuavcan/include/dsdlc_generated
)


# generated DSDL
set(DSDLC_INPUTS
	"${DSDLC_DIR}/ardupilot"
	"${DSDLC_DIR}/com"
	"${DSDLC_DIR}/cuav"
	"${DSDLC_DIR}/dronecan"
	"${DSDLC_DIR}/uavcan"
)
set(DSDLC_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/include/dsdlc_generated")

set(DSDLC_INPUT_FILES)
foreach(DSDLC_INPUT ${DSDLC_INPUTS})
	file(GLOB_RECURSE DSDLC_NEW_INPUT_FILES ${CMAKE_CURRENT_SOURCE_DIR} "${DSDLC_INPUT}/*.uavcan")
	list(APPEND DSDLC_INPUT_FILES ${DSDLC_NEW_INPUT_FILES})
endforeach(DSDLC_INPUT)
add_custom_command(OUTPUT px4_uavcan_dsdlc_run.stamp
	COMMAND
		${PYTHON_EXECUTABLE} ${LIBDRONECAN_DIR}/libuavcan/dsdl_compiler/libuavcan_dsdlc
			--outdir ${DSDLC_OUTPUT} ${DSDLC_INPUTS}
			#--verbose
	COMMAND ${CMAKE_COMMAND} -E touch px4_uavcan_dsdlc_run.stamp
	DEPENDS ${DSDLC_INPUT_FILES}
	COMMENT "PX4 UAVCAN dsdl compiler"
)
add_custom_target(px4_uavcan_dsdlc DEPENDS px4_uavcan_dsdlc_run.stamp)

if(CONFIG_UAVCAN_REMOTEID_CONTROLLER)
	# uses the Open Drone ID translations of MAVLink
	set(remoteid_srcs remoteid.cpp remoteid.hpp)
endif()

if(CONFIG_UAVCAN_FILE_FETCHER)
	set(file_fetcher_srcs file_fetcher.cpp file_fetcher.hpp file_sink.cpp file_sink.hpp)
endif()

set(uavcan_module_config module.yaml uavcan_params.yaml)
if(UAVCAN_SUPPORT_CANFD)
	list(APPEND uavcan_module_config uavcan_canfd_params.yaml)
endif()
if(CONFIG_UAVCAN_TUNNEL)
	list(APPEND uavcan_module_config uavcan_tunnel_params.yaml)
endif()

px4_add_module(
	MODULE drivers__uavcan
	MAIN uavcan
	STACK_MAIN 4096
	COMPILE_FLAGS
		#-O0
		#-DDEBUG_BUILD
	INCLUDES
		${DSDLC_OUTPUT}
		${LIBDRONECAN_DIR}/libuavcan/include
		${LIBDRONECAN_DIR}/libuavcan/include/dsdlc_generated
		${LIBDRONECAN_DIR_DRIVERS}/posix/include
		${LIBDRONECAN_DIR_DRIVERS}/${UAVCAN_DRIVER}/driver/include
	SRCS
		arming_status.cpp
		arming_status.hpp
		beep.cpp
		beep.hpp
		${file_fetcher_srcs}
		${remoteid_srcs}
		rgbled.cpp
		rgbled.hpp
		safety_state.cpp
		safety_state.hpp

		# Main
		uavcan_main.cpp
		uavcan_servers.cpp
		node_info.cpp

		# Actuators
		actuators/esc.cpp
		actuators/hardpoint.cpp
		actuators/servo.cpp

		# Sensors
		sensors/sensor_bridge.cpp
		sensors/differential_pressure.cpp
		sensors/baro.cpp
		sensors/battery.cpp
		sensors/airspeed.cpp
		sensors/flow.cpp
		sensors/fuel_tank_status.cpp
		sensors/gnss_relative.cpp
		sensors/gnss.cpp
		sensors/mag.cpp
		sensors/rangefinder.cpp
		sensors/accel.cpp
		sensors/gyro.cpp
		sensors/ice_status.cpp
		sensors/hygrometer.cpp
		sensors/safety_button.cpp
		sensors/tunnel.cpp
	MODULE_CONFIG
		${uavcan_module_config}
	DEPENDS
		px4_uavcan_dsdlc

		battery
		button_publisher
		circuit_breaker
		clock_offset_estimator
		drivers_rangefinder
		led
		mixer_module
		tunes
		version

		git_uavcan_dsdl
		git_uavcan_pydronecan
		uavcan_${UAVCAN_DRIVER}_driver

		drivers_rangefinder # Fix undefined reference when no distance sensors are selected

		# within libuavcan
		uavcan

		failure_injection
	)

if(CONFIG_UAVCAN_REMOTEID_CONTROLLER)
	# the MAVLink headers, generated by the mavlink module
	add_dependencies(drivers__uavcan mavlink_c_generate)
endif()

if(CONFIG_BOARD_HAS_RID_EEPROM)
	target_link_libraries(drivers__uavcan PRIVATE open_drone_id)
endif()
