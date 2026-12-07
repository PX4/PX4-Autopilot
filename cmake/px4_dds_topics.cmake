############################################################################
#
# Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

include_guard(GLOBAL)

#=============================================================================
#
#	px4_get_dds_topics_files
#
#	Collect the topic files a uORB bridge (uxrce_dds_client, zenoh) generates
#	its topic list from: the bridge's own file, then
#	$EXTERNAL_MODULES_LOCATION/msg/dds_topics.yaml if it exists.
#
#	Usage:
#		px4_get_dds_topics_files(BASE_FILE <file> FILES <var> ARGS <var>)
#
#	Input:
#		BASE_FILE	: the bridge's own topics file
#
#	Output:
#		FILES		: the topic files, in order (for DEPENDS)
#		ARGS		: --dds-topics-file arguments for generate_dds_topics.py
#
function(px4_get_dds_topics_files)
	px4_parse_function_args(
		NAME px4_get_dds_topics_files
		ONE_VALUE BASE_FILE FILES ARGS
		REQUIRED BASE_FILE FILES ARGS
		ARGN ${ARGN})

	set(files ${BASE_FILE})
	if(EXTERNAL_MODULES_LOCATION AND EXISTS ${EXTERNAL_MODULES_LOCATION}/msg/dds_topics.yaml)
		list(APPEND files ${EXTERNAL_MODULES_LOCATION}/msg/dds_topics.yaml)
	endif()

	set(args)
	foreach(file ${files})
		list(APPEND args --dds-topics-file ${file})
	endforeach()

	set(${FILES} ${files} PARENT_SCOPE)
	set(${ARGS} ${args} PARENT_SCOPE)
endfunction()
