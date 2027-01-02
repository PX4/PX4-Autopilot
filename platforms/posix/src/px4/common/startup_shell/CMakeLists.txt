# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# The shell that px4 runs inside of itself: on Windows, Android and iOS, and everywhere for a simulation program that steps
# px4. Otherwise px4 runs its startup scripts with /bin/sh. The shell does not depend on the rest of PX4.
add_library(px4_startup_shell STATIC
	arithmetic.cpp
	builtins.cpp
	expansion.cpp
	interpreter.cpp
	lexer.cpp
	parser.cpp
	programs.cpp
	shell.cpp
)

target_include_directories(px4_startup_shell INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

# PX4 builds with -fcheck-new for NuttX, where operator new returns null. Here it throws, and with that option GCC 15
# warns about std::map writing to a null pointer
target_compile_options(px4_startup_shell PRIVATE $<$<CXX_COMPILER_ID:GNU>:-fno-check-new>)

if(WIN32)
	target_link_libraries(px4_startup_shell PUBLIC px4_windows_posix)
elseif(NOT ANDROID) # it has threads in its C library
	target_link_libraries(px4_startup_shell PUBLIC pthread)
endif()

px4_add_unit_gtest(SRC test/ShellTest.cpp
	COMPILE_FLAGS -DPX4_SOURCE_DIR="${PX4_SOURCE_DIR}" $<$<CXX_COMPILER_ID:GNU>:-fno-check-new> # as above
	LINKLIBS px4_startup_shell)
