# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# Included at the end of the top CMakeLists.txt, when every target exists.

# cl.exe and clang-cl
if(MSVC)
	include(windows_msvc_options)
	px4_msvc_translate_targets(${PX4_SOURCE_DIR})

	# ubx.h packs a table of settings to save flash on the boards. Nothing depends on its layout
	if(TARGET drivers__gps)
		target_compile_definitions(drivers__gps PRIVATE PX4_IGNORE_PACKED)
	endif()
endif()
