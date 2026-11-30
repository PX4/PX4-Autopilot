/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "LandGroundSource.hpp"

#include <px4_platform_common/defines.h>

LandGroundSourceSelector::LandGroundSourceSelector(ModuleParams *parent) :
	ModuleParams(parent)
{
#if defined(CONFIG_MODULES_NAVIGATOR) && CONFIG_MODULES_NAVIGATOR
	_param_pld_btout_handle = param_find("PLD_BTOUT");
#endif // CONFIG_MODULES_NAVIGATOR

	updateParams();
}

void LandGroundSourceSelector::updateParams()
{
	ModuleParams::updateParams();

	float target_timeout_s = 0.f;

	if ((_param_pld_btout_handle != PARAM_INVALID) && (param_get(_param_pld_btout_handle, &target_timeout_s) == PX4_OK)
	    && PX4_ISFINITE(target_timeout_s) && (target_timeout_s >= 0.f)) {
		_target_timeout = static_cast<hrt_abstime>(target_timeout_s * 1e6f);

	} else {
		_target_timeout = kDefaultLandGroundTargetTimeout;
	}
}
