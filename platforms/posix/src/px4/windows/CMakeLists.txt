############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#   SPDX-License-Identifier: BSD-3-Clause
#
############################################################################

# POSIX layer for the native Windows build of SITL: the headers in include/
# declare it and these sources implement it on Win32.
add_library(px4_windows
	io.cpp
	process.cpp
	pthread.cpp
	time.cpp
)
target_link_libraries(px4_windows PUBLIC ws2_32 iphlpapi winmm dbghelp)
