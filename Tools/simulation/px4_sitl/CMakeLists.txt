# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# PX4 SITL as an object of a simulation program. Needs nothing of PX4 to build:
#
#	add_subdirectory(px4_sitl)
#	target_link_libraries(my_simulator PRIVATE px4_sitl::px4_sitl)

cmake_minimum_required(VERSION 3.15)
project(px4_sitl LANGUAGES CXX)

add_library(px4_sitl STATIC
	src/conversion.cpp
	src/library.cpp
	src/link.cpp
	src/socket.cpp
	src/topics.cpp
	src/vehicle.cpp
	$<IF:$<PLATFORM_ID:Windows>,src/process_windows.cpp,src/process_posix.cpp>
)
add_library(px4_sitl::px4_sitl ALIAS px4_sitl)
target_compile_features(px4_sitl PUBLIC cxx_std_17)
set_target_properties(px4_sitl PROPERTIES POSITION_INDEPENDENT_CODE ON) # for a plugin or a library around it
# link_protocol.hpp lies in PX4's module. If you copy this folder, copy that file into src
target_include_directories(px4_sitl PUBLIC include PRIVATE src ../../../src/modules/simulation/simulator_link)
target_link_libraries(px4_sitl PRIVATE $<$<PLATFORM_ID:Windows>:ws2_32> ${CMAKE_DL_LIBS})
target_compile_definitions(px4_sitl PRIVATE $<$<PLATFORM_ID:Windows>:_WIN32_WINNT=0x0A00>) # an older MinGW shows only Windows XP

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
	# The program at the top of px4_sitl.hpp, as somebody would copy it
	set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS include/px4_sitl/px4_sitl.hpp)
	file(READ include/px4_sitl/px4_sitl.hpp program)
	string(REGEX MATCH "#include <px4_sitl/messages.hpp>.*\n \\*     }\n" program "${program}")
	string(REGEX REPLACE "\n \\*(     )?" "\n" program "${program}")
	file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/header_example.cpp "${program}")
	add_executable(header_example ${CMAKE_CURRENT_BINARY_DIR}/header_example.cpp)
	add_executable(one_vehicle examples/one_vehicle.cpp)
	add_executable(four_vehicles examples/four_vehicles.cpp)
	add_executable(real_time examples/real_time.cpp)
	add_executable(same_flight_twice examples/same_flight_twice.cpp)

	foreach(example header_example one_vehicle four_vehicles real_time same_flight_twice)
		target_link_libraries(${example} PRIVATE px4_sitl)
	endforeach()

	option(BUILD_TESTING "Build the tests, for which CMake downloads GoogleTest" OFF)

	if(BUILD_TESTING)
		enable_testing()
		add_subdirectory(test)
	endif()
endif()
