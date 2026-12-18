############################################################################
#
#   Copyright (c) 2019-2022 PX4 Development Team. All rights reserved.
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

if(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
	px4_add_library(sih_imu_error_model imu/ImuErrorModel.cpp)
	target_link_libraries(sih_imu_error_model PRIVATE mathlib)

	list(APPEND SIH_MODULE_CONFIG imu/sih_imu_params.yaml)
	list(APPEND SIH_DEPENDS sih_imu_error_model)

	px4_add_unit_gtest(SRC imu/ImuErrorModelTest.cpp LINKLIBS sih_imu_error_model mathlib)
endif()

px4_add_module(
	MODULE modules__simulation__simulator_sih
	MAIN simulator_sih
	SRCS
		aero.hpp
		imu/SihImu.cpp
		imu/SihImu.hpp
		sih.cpp
		sih.hpp
	MODULE_CONFIG
		sih_params.yaml
		${SIH_MODULE_CONFIG}
	DEPENDS
		mathlib
		drivers_accelerometer
		drivers_gyroscope
		drivers_rangefinder
		failure_injection
		geo
		${SIH_DEPENDS}
	)

# optional terrain from a GeoTIFF DEM, SITL only (requires libtiff, libgeotiff and PROJ)
if(${PX4_BOARD_VENDOR}_${PX4_BOARD_MODEL} STREQUAL "px4_sitl")
	find_package(TIFF QUIET)
	find_package(PROJ CONFIG QUIET)

	if(NOT PROJ_FOUND)
		# PROJ < 9 from distribution packages (e.g. Ubuntu 22.04) ships no CMake config, only pkg-config
		find_package(PkgConfig QUIET)

		if(PKG_CONFIG_FOUND)
			pkg_check_modules(PROJ_PC QUIET IMPORTED_TARGET GLOBAL proj)

			if(PROJ_PC_FOUND AND NOT TARGET PROJ::proj)
				add_library(PROJ::proj ALIAS PkgConfig::PROJ_PC)
				set(PROJ_FOUND TRUE)
			endif()
		endif()
	endif()
	find_path(GEOTIFF_INCLUDE_DIR geotiff.h PATH_SUFFIXES geotiff libgeotiff)
	find_library(GEOTIFF_LIBRARY NAMES geotiff geotiff_i)

	if(TIFF_FOUND AND PROJ_FOUND AND GEOTIFF_INCLUDE_DIR AND GEOTIFF_LIBRARY)
		message(STATUS "SIH terrain (DEM) support enabled")

		px4_add_library(sih_terrain terrain/TerrainDem.cpp)
		target_include_directories(sih_terrain PRIVATE ${GEOTIFF_INCLUDE_DIR})
		target_link_libraries(sih_terrain PRIVATE ${GEOTIFF_LIBRARY} TIFF::TIFF PROJ::proj geo)

		target_link_libraries(modules__simulation__simulator_sih PRIVATE sih_terrain)
		target_compile_definitions(modules__simulation__simulator_sih PRIVATE SIH_TERRAIN_DEM)

		px4_add_unit_gtest(SRC terrain/TerrainDemTest.cpp
			INCLUDES ${GEOTIFF_INCLUDE_DIR}
			LINKLIBS sih_terrain geo ${GEOTIFF_LIBRARY} TIFF::TIFF
		)

	else()
		message(STATUS "SIH terrain (DEM) support disabled: libtiff, libgeotiff or PROJ not found")
	endif()
endif()

if(PX4_PLATFORM MATCHES "posix")
	# create targets for sihsim
	set(models
		airplane
		quadx
		quadx_flow
		xvert
		standard_vtol
		standard_vtol_flow
		hex
		rover_ackermann
		rover_differential
	)

	# find corresponding airframes
	file(GLOB sihsim_airframes
		RELATIVE ${PX4_SOURCE_DIR}/ROMFS/px4fmu_common/init.d-posix/airframes
		${PX4_SOURCE_DIR}/ROMFS/px4fmu_common/init.d-posix/airframes/*_sihsim_*
	)

	# remove any .post files
	foreach(sihsim_airframe IN LISTS sihsim_airframes)
		if(sihsim_airframe MATCHES ".post")
			list(REMOVE_ITEM sihsim_airframes ${sihsim_airframe})
		endif()
	endforeach()
	list(REMOVE_DUPLICATES sihsim_airframes)

	foreach(model ${models})

		# match model to airframe
		set(airframe_model_only)
		set(airframe_sys_autostart)
		set(sihsim_airframe_found)
		foreach(sihsim_airframe IN LISTS sihsim_airframes)

			string(REGEX REPLACE ".*_sihsim_" "" airframe_model_only ${sihsim_airframe})
			string(REGEX REPLACE "_sihsim_.*" "" airframe_sys_autostart ${sihsim_airframe})

			if(model STREQUAL ${airframe_model_only})
				set(sihsim_airframe_found ${sihsim_airframe})
				break()
			endif()
		endforeach()

		if(sihsim_airframe_found)
			#message(STATUS "sihsim model: ${model} (${airframe_model_only}), airframe: ${sihsim_airframe_found}, SYS_AUTOSTART: ${airframe_sys_autostart}")
		else()
			message(WARNING "sihsim missing model: ${model} (${airframe_model_only}), airframe: ${sihsim_airframe_found}, SYS_AUTOSTART: ${airframe_sys_autostart}")
		endif()

		add_custom_target(sihsim_${model}
			COMMAND ${CMAKE_COMMAND} -E env PX4_SIM_MODEL=sihsim_${model} PX4_SIMULATOR=sihsim $<TARGET_FILE:px4>
			WORKING_DIRECTORY ${SITL_WORKING_DIR}
			USES_TERMINAL
			DEPENDS px4
		)
	endforeach()

endif()
