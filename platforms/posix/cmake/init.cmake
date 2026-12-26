# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# Included by the top CMakeLists.txt before project(), without a policy scope of its own.

if(CMAKE_HOST_WIN32 OR CMAKE_SYSTEM_NAME STREQUAL "Windows")
	include(windows_init NO_POLICY_SCOPE)
endif()
