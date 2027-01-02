# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# POSIX conformance tests for Linux, macOS and Windows
#
# The assertions are written from POSIX.1-2024. On Linux and macOS they run
# against the system's own functions, which proves the tests as well. On Windows
# the same assertions run against PX4's POSIX layer
# (platforms/posix/src/px4/windows).
#
# Inside PX4 the files are unit tests:
#
#   make tests TESTFILTER=test_poll
#
# On its own the directory is a project that needs a C++ compiler and CMake only:
#
#   cmake -S platforms/posix/test/conformance -B build/posix_conformance -G Ninja
#   cmake --build build/posix_conformance
#   ctest --test-dir build/posix_conformance

if(NOT COMMAND px4_add_unit_gtest)
	cmake_minimum_required(VERSION 3.14) # FetchContent_MakeAvailable

	get_filename_component(PX4_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../.. ABSOLUTE)
	set(PX4_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR})
	list(APPEND CMAKE_MODULE_PATH ${PX4_SOURCE_DIR}/platforms/posix/cmake ${PX4_SOURCE_DIR}/cmake)
	include(init NO_POLICY_SCOPE) # Windows sets policies that project() reads

	project(px4_posix_conformance C CXX)

	set(CMAKE_C_STANDARD 11)
	set(CMAKE_CXX_STANDARD 17)
	set(CMAKE_CXX_STANDARD_REQUIRED ON)

	# PX4's own functions register the tests, so GoogleTest has the version PX4 uses
	include(CTest)
	include(px4_parse_function_args)
	include(px4_add_gtest)
	add_custom_target(test_results ALL)

	set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
	set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
	set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
	px4_setup_gtest_without_fuzztest()

	# What PX4 refuses fails here, too: the options of its function that concern warnings, and no others
	include(px4_add_common_flags)
	px4_add_common_flags()
	get_directory_property(options COMPILE_OPTIONS)
	list(FILTER options INCLUDE REGEX "-W")
	set_directory_properties(PROPERTIES COMPILE_OPTIONS "${options};-Wpedantic" INCLUDE_DIRECTORIES "" COMPILE_DEFINITIONS "")

	if(WIN32)
		include(windows)
		px4_windows_add_flags() # adds the POSIX layer as well
	endif()

	if(MSVC)
		include(windows_msvc_options)
		cmake_language(DEFER CALL px4_msvc_translate_targets ${CMAKE_CURRENT_SOURCE_DIR}) # when every target exists
	endif()
endif()

# A sanitizer replaces parts of the C library and reports the wrong calls that the suite makes on purpose
if(NOT BUILD_TESTING OR CMAKE_BUILD_TYPE MATCHES "Sanitizer")
	return()
endif()

add_library(posix_conformance STATIC EXCLUDE_FROM_ALL conformance.cpp)
target_include_directories(posix_conformance PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(posix_conformance PUBLIC gtest)

if(WIN32)
	target_link_libraries(posix_conformance PUBLIC px4_windows_posix)
endif()

foreach(topic
		account
		barrier
		calendar
		cancel
		clock
		condition
		corners
		descriptor
		directory
		file
		interface
		jump
		key
		libc
		link
		lock
		mapping
		math
		misuse
		mutex
		name
		netdb
		pipe
		poll
		process
		px4
		px4_files
		rwlock
		semaphore
		signal
		sleep
		socket
		stream
		terminal
		thread
		timer
		values
	)
	px4_add_unit_gtest(SRC test_${topic}.cpp LINKLIBS posix_conformance)
endforeach()

# This program sends the most over the loopback interface, and macOS drops datagrams of others meanwhile
set_tests_properties(unit-test_socket PROPERTIES RUN_SERIAL ON)

target_sources(unit-test_values PRIVATE c_code.c)

if(CMAKE_C_COMPILER_ID STREQUAL "MSVC")
	# Without this option <stdatomic.h> stops the compiler. zenoh-pico uses it in C, too
	set_source_files_properties(c_code.c PROPERTIES COMPILE_OPTIONS /experimental:c11atomics)
endif()

# Each header works alone, twice, and in both languages
set(headers
	arpa/inet.h dirent.h dlfcn.h endian.h errno.h fcntl.h fnmatch.h getopt.h glob.h grp.h ifaddrs.h inttypes.h libgen.h
	limits.h locale.h math.h net/if.h netdb.h netinet/in.h netinet/tcp.h poll.h pthread.h pwd.h sched.h semaphore.h
	signal.h spawn.h stdio.h stdlib.h string.h strings.h sys/file.h sys/ioctl.h sys/mman.h sys/mount.h sys/param.h
	sys/poll.h sys/random.h sys/resource.h sys/select.h sys/socket.h sys/stat.h sys/statfs.h sys/statvfs.h
	sys/time.h sys/times.h sys/types.h sys/uio.h sys/un.h sys/utsname.h sys/vfs.h sys/wait.h syslog.h
	termios.h time.h unistd.h wchar.h
)

if(APPLE)
	list(REMOVE_ITEM headers endian.h sys/statfs.h sys/vfs.h)
endif()

foreach(header ${headers})
	string(MAKE_C_IDENTIFIER ${header} name)

	foreach(language c cpp)
		set(source ${CMAKE_CURRENT_BINARY_DIR}/headers/${name}.${language})
		file(GENERATE OUTPUT ${source} CONTENT "#include <${header}>\n#include <${header}>\nextern int not_empty;\n")
		target_sources(unit-test_values PRIVATE ${source})
	endforeach()
endforeach()

# The compiler knows many of these functions and would compute the results itself
if(NOT MSVC)
	set(call_the_library -fno-builtin)

elseif(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
	set(call_the_library /clang:-fno-builtin)

else()
	set(call_the_library /Oi-)
endif()

foreach(topic corners libc math stream)
	target_compile_options(unit-test_${topic} PRIVATE ${call_the_library})
endforeach()

if(WIN32)
	# Stops the build when the layer declares what it is meant to leave out
	target_sources(unit-test_values PRIVATE absent.cpp)

	# What the layer promises beyond POSIX. Only tests with this name include headers of Windows
	file(GLOB windows_topics RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS test_windows_*.cpp)

	foreach(source ${windows_topics})
		px4_add_unit_gtest(SRC ${source} LINKLIBS posix_conformance)
	endforeach()

elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND PROJECT_NAME STREQUAL "px4_posix_conformance")
	# The same file has to fail where those functions exist, or it would prove nothing
	try_compile(absent_compiles ${CMAKE_CURRENT_BINARY_DIR}/absent ${CMAKE_CURRENT_SOURCE_DIR}/absent.cpp)

	if(absent_compiles)
		message(FATAL_ERROR "absent.cpp does not notice functions that exist")
	endif()
endif()

# What test_libc.cpp loads while it runs, next to that program and with the ending of PX4's own modules
add_library(conformance_module MODULE EXCLUDE_FROM_ALL conformance_module.cpp)
set_target_properties(conformance_module PROPERTIES
	PREFIX ""
	SUFFIX ".px4mod"
	LIBRARY_OUTPUT_DIRECTORY $<TARGET_FILE_DIR:unit-test_libc>
	WINDOWS_EXPORT_ALL_SYMBOLS ON
)

if(NOT MSVC)
	target_compile_options(conformance_module PRIVATE -fvisibility=default)
endif()

add_dependencies(unit-test_libc conformance_module)
