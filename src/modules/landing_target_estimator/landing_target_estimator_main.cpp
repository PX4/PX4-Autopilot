/****************************************************************************
 *
 *   Copyright (c) 2013-2026 PX4 Development Team. All rights reserved.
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
 * @file landing_target_estimator_main.cpp
 * Landing target position estimator. Filter and publish the position of a landing target on the ground as observed by an onboard sensor.
 *
 * @author Nicolas de Palezieux (Sunflower Labs) <ndepal@gmail.com>
 * @author Mohammed Kabir <kabir@uasys.io>
 *
 */

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <string.h>

#include "LandingTargetEstimator.h"

namespace landing_target_estimator
{

int LandingTargetEstimator::task_spawn(int argc, char *argv[])
{
	TargetSource source = TargetSource::IrLock;

	int ch;
	int myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "s:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 's':
			if (strcmp(myoptarg, "uwb") == 0) {
				source = TargetSource::Uwb;

			} else if (strcmp(myoptarg, "irlock") == 0) {
				source = TargetSource::IrLock;

			} else {
				print_usage("unknown target source");
				return PX4_ERROR;
			}

			break;

		default:
			print_usage("unrecognized flag");
			return PX4_ERROR;
		}
	}

	LandingTargetEstimator *instance = new LandingTargetEstimator(source);

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			PX4_INFO("target source: %s", source_name(source));
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int LandingTargetEstimator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int LandingTargetEstimator::print_status()
{
	PX4_INFO("running, target source: %s, filter %s", source_name(_source),
		 _estimator_initialized ? "initialized" : "not initialized");
	return 0;
}

int LandingTargetEstimator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Landing target position estimator. Filters the position of a landing target relative to the vehicle
and publishes `landing_target_pose`.

The target source is chosen explicitly at start-up and is fixed until the module is restarted:
- `irlock`: IR-LOCK beacon (`irlock_report`), uses the LTEST_SCALE_*, LTEST_SENS_ROT and LTEST_SENS_POS_* parameters.
- `uwb`: UWB range and angle of arrival (`sensor_uwb`), uses the orientation and offset fields of `sensor_uwb`.

The module runs at 50 Hz on the nav_and_controllers work queue.

### Examples
$ landing_target_estimator start -s uwb
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("landing_target_estimator", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('s', "irlock", "irlock|uwb", "Target source", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int landing_target_estimator_main(int argc, char *argv[])
{
	return ModuleBase::main(LandingTargetEstimator::desc, argc, argv);
}

} // namespace landing_target_estimator
