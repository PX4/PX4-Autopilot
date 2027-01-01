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

/**
 * @file AuxChannel.hpp
 *
 * Header-only, so that modules which don't otherwise need Sticks (and its parameters) can use it.
 */

#pragma once

#include <math.h>
#include <uORB/topics/manual_control_setpoint.h>

/**
 * Pick a single aux channel value out of a manual_control_setpoint message
 * @param manual_control_setpoint message to read from
 * @param channel 1-based aux channel number (1-6), matching RC_MAP_AUXn / .auxN naming
 * @return the raw (possibly NaN) field value, or NaN if channel is out of range
 */
static inline float getAuxChannelValue(const manual_control_setpoint_s &manual_control_setpoint, int channel)
{
	switch (channel) {
	case 1: return manual_control_setpoint.aux1;

	case 2: return manual_control_setpoint.aux2;

	case 3: return manual_control_setpoint.aux3;

	case 4: return manual_control_setpoint.aux4;

	case 5: return manual_control_setpoint.aux5;

	case 6: return manual_control_setpoint.aux6;

	default: return NAN;
	}
}
