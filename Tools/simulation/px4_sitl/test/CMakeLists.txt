# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# Most tests need no PX4, programs of their own stand in for it. The others get a real one:
#
#	cmake -S Tools/simulation/px4_sitl -B build/px4_sitl -DBUILD_TESTING=ON -DPX4=$PWD/build/px4_sitl_sih/bin/px4
#	cmake --build build/px4_sitl && ctest --test-dir build/px4_sitl

cmake_minimum_required(VERSION 3.22) # gtest_discover_tests(TEST_FILTER)

set(PX4 "" CACHE FILEPATH "The program bin/px4 of a build of PX4, or the library, for the tests that fly")
set(PX4_ETC "" CACHE PATH "PX4's folder etc for the library, if it does not lie next to bin")
set(PX4_LIBRARY "" CACHE FILEPATH "If PX4 is the program: the library of the same build, for the test that compares both")

include(FetchContent)
include(GoogleTest)
set(gtest_force_shared_crt ON CACHE BOOL "The same C library for all, with Visual C++" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "Not needed" FORCE)
FetchContent_Declare(googletest GIT_REPOSITORY https://github.com/google/googletest.git GIT_TAG v1.16.0) # as cmake/px4_add_gtest.cmake
FetchContent_MakeAvailable(googletest)

# [s] for each test, so that one that stands still tells its name. The slowest ones take 20 s. ctest reads this file
file(WRITE ${CMAKE_BINARY_DIR}/DartConfiguration.tcl "TimeOut: 300\n")

# The tests look behind the interface
add_library(test_tools INTERFACE)
target_include_directories(test_tools INTERFACE $<TARGET_PROPERTY:px4_sitl,INCLUDE_DIRECTORIES> ../examples)
target_compile_definitions(test_tools INTERFACE $<$<PLATFORM_ID:Windows>:_CRT_SECURE_NO_WARNINGS>)
find_package(Threads REQUIRED)
target_link_libraries(test_tools INTERFACE px4_sitl Threads::Threads $<$<PLATFORM_ID:Windows>:shell32>)

# In the place of px4, in the folders of a build of PX4, and in the place of the library
set(stand_in_build ${CMAKE_CURRENT_BINARY_DIR}/stand_in_build)
file(WRITE ${stand_in_build}/etc/init.d-posix/rcS "")
add_executable(stand_in stand_in.cpp)
set_target_properties(stand_in PROPERTIES OUTPUT_NAME px4 RUNTIME_OUTPUT_DIRECTORY ${stand_in_build}/$<1:bin>)
target_link_libraries(stand_in PRIVATE test_tools)
add_library(stand_in_library MODULE stand_in_library.cpp)
target_link_libraries(stand_in_library PRIVATE test_tools)

function(add_tests name)
	add_executable(${name} ${ARGN})
	target_link_libraries(${name} PRIVATE test_tools GTest::gtest_main)
	target_compile_definitions(${name} PRIVATE PX4_PROGRAM="${PX4}" STAND_IN="$<TARGET_FILE:stand_in>" STAND_IN_LIBRARY="$<TARGET_FILE:stand_in_library>"
				   HEADER_EXAMPLE="$<TARGET_FILE:header_example>" MESSAGES="${PROJECT_SOURCE_DIR}/include/px4_sitl/messages.hpp")
	add_dependencies(${name} stand_in stand_in_library header_example)
	# The first program in the simulator of a phone can take a minute to start, and CMake waits 5 s for the list of tests
	gtest_discover_tests(${name} NO_PRETTY_VALUES TEST_FILTER -HeaderExample.* DISCOVERY_TIMEOUT 300)
endfunction()

add_tests(unit_tests ConversionTest.cpp LibraryTest.cpp LinkTest.cpp ProcessTest.cpp SocketTest.cpp TopicsTest.cpp VehicleTest.cpp)

# Another language calls functions in C, and the object is in a library that somebody else has built
enable_language(C)
add_library(vehicle SHARED vehicle.cpp)
target_link_libraries(vehicle PRIVATE px4_sitl)
add_executable(program_in_c program_in_c.c)
target_link_libraries(program_in_c PRIVATE vehicle $<$<PLATFORM_ID:Linux>:m>)

if(PX4)
	add_tests(flight_tests FlightTest.cpp)
endif()

if(PX4 MATCHES "\\.(so|dylib)$|\\.framework/")
	target_compile_definitions(flight_tests PRIVATE PX4_IS_LIBRARY PX4_ETC="${PX4_ETC}")

elseif(PX4)
	add_tests(bad_program_tests BadProgramTest.cpp)
	target_include_directories(bad_program_tests PRIVATE ../../../../src/modules/simulation/simulator_link/test) # its other half
	add_tests(program_tests ProgramTest.cpp)

	if(PX4_LIBRARY)
		add_tests(inside_tests InsideTest.cpp)
		target_compile_definitions(inside_tests PRIVATE PX4_LIBRARY="${PX4_LIBRARY}")
	endif()

	add_test(NAME header_example COMMAND program_tests --gtest_filter=HeaderExample.*)
	add_test(NAME real_time COMMAND real_time ${PX4} "flight in real time" 2 2) # nobody flies it here

	foreach(example one_vehicle four_vehicles program_in_c same_flight_twice)
		add_test(NAME ${example} COMMAND ${example} ${PX4} "flight of ${example}")
	endforeach()

	set_tests_properties(header_example real_time one_vehicle four_vehicles program_in_c same_flight_twice PROPERTIES RESOURCE_LOCK "PX4 number 0")
endif()

# The interface next to headers that turn common words into macros, before and behind them. It only has to compile
foreach(order first last)
	add_library(other_headers_${order} OBJECT other_headers.cpp)
	target_link_libraries(other_headers_${order} PRIVATE px4_sitl)
endforeach()

target_compile_definitions(other_headers_first PRIVATE OTHERS_FIRST)

# GCC's library has two kinds of std::string. A program with the other one gets a sentence and no crash
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND UNIX AND NOT APPLE)
	add_executable(other_settings other_settings.cpp)
	target_compile_definitions(other_settings PRIVATE _GLIBCXX_USE_CXX11_ABI=0)
	target_link_libraries(other_settings PRIVATE px4_sitl)
	add_test(NAME other_settings COMMAND other_settings)
endif()
