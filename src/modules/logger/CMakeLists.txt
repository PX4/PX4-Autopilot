############################################################################
#
#   Copyright (c) 2016 PX4 Development Team. All rights reserved.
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

set(LOGGER_MODULE_PARAMS)

if(PX4_CRYPTO)
	list(APPEND LOGGER_MODULE_PARAMS module_params_crypto.yaml)
endif()

px4_add_module(
	MODULE modules__logger
	MAIN logger
	PRIORITY "SCHED_PRIORITY_MAX-30"
	STACK_MAIN 2500
	MODULE_CONFIG
		module.yaml
		${LOGGER_MODULE_PARAMS}
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
		-Wno-cast-align # TODO: fix and enable
	SRCS
		logged_topics.cpp
		logger.cpp
		log_writer.cpp
		log_writer_file.cpp
		log_writer_mavlink.cpp
		util.cpp
		util_parse.cpp
		watchdog.cpp
	DEPENDS
		version
		component_general_json # for checksums.h
	)

# Optimize topic setup and directory parsing for size in MinSizeRel builds.
set_property(SOURCE logged_topics.cpp util_parse.cpp APPEND PROPERTY
	COMPILE_OPTIONS "$<$<CONFIG:MinSizeRel>:-Os>"
)

px4_add_functional_gtest(SRC LogWriterFileStopTest.cpp LINKLIBS modules__logger version)
px4_add_unit_gtest(SRC ULogMessagesTest.cpp)
px4_add_functional_gtest(SRC LogWriterFileTest.cpp LINKLIBS modules__logger version)

if(BUILD_TESTING)
	# Separate library for pure parsing functions (testable without PX4 dependencies)
	add_library(logger_util_parse STATIC util_parse.cpp)
	target_include_directories(logger_util_parse PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
endif()

px4_add_unit_gtest(SRC loggerUtilTest.cpp LINKLIBS logger_util_parse)
