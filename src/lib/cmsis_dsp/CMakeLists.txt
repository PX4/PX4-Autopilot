############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

# vendor.py pins the Arm release and copies the kernels listed in manifest.txt.
# To add a kernel, list it there and rerun vendor.py. The library is EXCLUDE_FROM_ALL
# and static, so a board only builds it when a module links it and only links the
# functions that module calls.
set(CMSIS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/CMSIS_5/CMSIS)
set(manifest ${CMAKE_CURRENT_SOURCE_DIR}/manifest.txt)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${manifest})
file(STRINGS ${manifest} cmsis_sources REGEX "\\.c$")

set(bitreversal CMSIS_5/CMSIS/DSP/Source/TransformFunctions/arm_bitreversal.c)

# Only the legacy radix-4 entry point, which PX4 never calls, needs arm_bitreversal.c and its Q15-to-Q31 cast.
if(PX4_PLATFORM STREQUAL "nuttx")
	list(REMOVE_ITEM cmsis_sources ${bitreversal})
else()
	# Host links keep the unused entry point, so compile it without clang's cast-align error.
	set_source_files_properties(${bitreversal} PROPERTIES COMPILE_OPTIONS -Wno-cast-align)
endif()

# Replace Arm's full real-FFT coefficient tables with the pairs used by 256, 512 and 1024 points.
set(tables ${CMSIS_ROOT}/DSP/Source/CommonTables/arm_common_tables.c)
set(generator ${CMAKE_CURRENT_SOURCE_DIR}/generate_rfft_tables.py)
set(compact_tables ${CMAKE_CURRENT_BINARY_DIR}/RfftQ15Tables.cpp)
add_custom_command(OUTPUT ${compact_tables}
	COMMAND ${PYTHON_EXECUTABLE} ${generator} ${tables} ${compact_tables}
	DEPENDS ${generator} ${tables}
	VERBATIM
)

px4_add_library(cmsis_dsp ${cmsis_sources} ${compact_tables})

target_include_directories(cmsis_dsp SYSTEM PUBLIC
	${CMSIS_ROOT}/Core/Include
	${CMSIS_ROOT}/DSP/Include
)

# The 256/512/1024-point real transforms each use a half-length complex transform.
target_compile_definitions(cmsis_dsp PRIVATE
	ARM_MATH_LOOPUNROLL
	ARM_DSP_CONFIG_TABLES ARM_FFT_ALLOW_TABLES
	ARM_TABLE_TWIDDLECOEF_Q15_128 ARM_TABLE_BITREVIDX_FXT_128
	ARM_TABLE_TWIDDLECOEF_Q15_256 ARM_TABLE_BITREVIDX_FXT_256
	ARM_TABLE_TWIDDLECOEF_Q15_512 ARM_TABLE_BITREVIDX_FXT_512
)

target_compile_options(cmsis_dsp PRIVATE ${MAX_CUSTOM_OPT_LEVEL} $<$<COMPILE_LANGUAGE:C>:-Wno-nested-externs>)

if(BUILD_TESTING)
	# The full Arm tables are the numerical reference for the compact ones.
	target_compile_definitions(cmsis_dsp PRIVATE ARM_TABLE_REALCOEF_Q15)
	px4_add_unit_gtest(SRC RfftQ15Test.cpp LINKLIBS cmsis_dsp)
endif()

# The unused Cortex-M assembly in CMSIS 5 headers triggers clang warnings on arm64 hosts.
if(PX4_PLATFORM STREQUAL "posix" AND CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "arm64|aarch64")
	target_compile_options(cmsis_dsp PRIVATE -Wno-asm-operand-widths)
endif()
