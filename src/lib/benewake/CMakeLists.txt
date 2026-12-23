# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

px4_add_library(benewake
	benewake_parser.cpp
)
target_include_directories(benewake PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

px4_add_unit_gtest(SRC benewake_parser_test.cpp LINKLIBS benewake)
