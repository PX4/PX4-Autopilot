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

#include "RoverControllerWorkItem.hpp"

#include <lib/mathlib/mathlib.h>

RoverControllerWorkItem::RoverControllerWorkItem(const char *name, const orb_metadata *trigger,
		const hrt_abstime max_time_step) :
	WorkItem(name, px4::wq_configurations::nav_and_controllers),
	_trigger_sub{this, trigger},
	_max_time_step(max_time_step)
{
}

bool RoverControllerWorkItem::init()
{
	const bool registered = _trigger_sub.registerCallback();
	_trigger_sub.unregisterCallback();
	return registered;
}

bool RoverControllerWorkItem::setEnabled(bool enabled)
{
	if (enabled && !_enabled) {
		_enabled = _trigger_sub.registerCallback();

		if (_enabled) {
			// The first time step must not span the time spent disabled
			_timestamp = hrt_absolute_time();
			ScheduleNow();
		}

	} else if (!enabled && _enabled) {
		_trigger_sub.unregisterCallback();
		_enabled = false;
	}

	return _enabled == enabled;
}

bool RoverControllerWorkItem::reregisterTrigger()
{
	if (!_enabled) {
		return true; // Not registered, setEnabled() registers it at the end of the list
	}

	_trigger_sub.unregisterCallback();
	_enabled = _trigger_sub.registerCallback();

	if (_enabled) {
		// A trigger published while the callback was unregistered would be missed. Run once right away, as on enabling.
		// If the controller is already scheduled for the current trigger this does nothing.
		ScheduleNow();
	}

	return _enabled;
}

void RoverControllerWorkItem::Run()
{
	if (_enabled) {
		const hrt_abstime timestamp_prev = _timestamp;
		_timestamp = hrt_absolute_time();
		runController(math::constrain(_timestamp - timestamp_prev, kMinTimeStep, _max_time_step) * 1e-6f);
	}
}
