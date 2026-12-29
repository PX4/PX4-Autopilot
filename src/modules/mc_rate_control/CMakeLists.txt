############################################################################
#
#   Copyright (c) 2019 PX4 Development Team. All rights reserved.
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

if(CONFIG_MC_RATE_CONTROL_GYROSCOPIC_COMPENSATION)
	set(GYROSCOPIC_COMPENSATION_SRCS RotorAngularMomentum.cpp RotorAngularMomentum.hpp)
	set(GYROSCOPIC_COMPENSATION_PARAMS gyroscopic_compensation_params.yaml)
endif()

px4_add_module(
	MODULE modules__mc_rate_control
	MAIN mc_rate_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		MulticopterRateControl.cpp
		MulticopterRateControl.hpp
		${GYROSCOPIC_COMPENSATION_SRCS}
	MODULE_CONFIG
		mc_acro_params.yaml
		mc_rate_control_params.yaml
		${GYROSCOPIC_COMPENSATION_PARAMS}
	DEPENDS
		circuit_breaker
		mathlib
		RateControl
		px4_work_queue
	)

if(CONFIG_MC_RATE_CONTROL_GYROSCOPIC_COMPENSATION)
	px4_add_functional_gtest(SRC RotorAngularMomentumTest.cpp EXTRA_SRCS RotorAngularMomentum.cpp)
endif()
