############################################################################
#
#   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

if(CONFIG_LIB_CDRSTREAM)
	set(BUILD_SHARED_LIBS NO)

	# CycloneDDS CDR serializer
	include(${CMAKE_CURRENT_LIST_DIR}/cyclonedds/src/core/cdr/CMakeLists.txt)
	target_compile_options(cdr PUBLIC
			       -Wno-cast-align
			       -Wno-double-promotion
			       $<$<COMPILE_LANGUAGE:C>:-Wno-implicit-function-declaration -Wno-nested-externs>
			       -DNDEBUG)
	px4_add_git_submodule(TARGET git_cyclonedds PATH "cyclonedds")
	px4_add_git_submodule(TARGET git_rosidl PATH "rosidl")
	add_dependencies(cdr git_cyclonedds git_rosidl uorb_headers parameters px4_platform)
	# bswap.c holds the external definitions of the inline byte-swap helpers,
	# needed when they are not inlined (e.g. -O0 sanitizer builds)
	target_sources(cdr PRIVATE
		       dds_serializer.c
		       ${CMAKE_CURRENT_LIST_DIR}/cyclonedds/src/ddsrt/src/bswap.c)
	target_include_directories(cdr PUBLIC ${CMAKE_CURRENT_LIST_DIR})
endif()

if(TARGET cdr AND BUILD_TESTING)
	# cdr is built when CONFIG_LIB_CDRSTREAM is enabled (zenoh). Standalone
	# test for the CDR normalization entry point the zenoh subscriber relies
	# on: the vendored deserializer's only bounds are asserts, which release
	# builds compile out, so reads on unvalidated (truncated) payloads run
	# out of bounds.
	add_executable(cdrstream_normalize_test
		tests/CdrstreamNormalizeTest.cpp)
	target_link_libraries(cdrstream_normalize_test PRIVATE cdr)
	add_dependencies(test_results cdrstream_normalize_test)
	add_test(NAME cdrstream_normalize_test
		 COMMAND cdrstream_normalize_test
		 WORKING_DIRECTORY ${PX4_BINARY_DIR})
endif()
