/****************************************************************************
 *
 *   Copyright (c) 2017-2019 PX4 Development Team. All rights reserved.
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

#include "CameraFeedback.hpp"

using namespace time_literals;

ModuleBase::Descriptor CameraFeedback::desc{task_spawn, custom_command, print_usage};

CameraFeedback::CameraFeedback() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
	_p_cam_cap_fback = param_find("CAM_CAP_FBACK");

	if (_p_cam_cap_fback != PARAM_INVALID) {
		param_get(_p_cam_cap_fback, (int32_t *)&_cam_cap_fback);
	}

	_p_cam_cap_report = param_find("CAM_CAP_REPORT");

	if (_p_cam_cap_report != PARAM_INVALID) {
		param_get(_p_cam_cap_report, &_cam_cap_report);
	}
}

bool
CameraFeedback::init()
{
	if (!_trigger_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	_capture_pub.advertise();

	return true;
}

void
CameraFeedback::Run()
{
	if (should_exit()) {
		_trigger_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	// Apply CAM_CAP_REPORT changes live (it only gates a MAVLink message, so no
	// reboot needed). Checked here because it is only used when publishing below.
	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);

		if (_p_cam_cap_report != PARAM_INVALID) {
			param_get(_p_cam_cap_report, &_cam_cap_report);
		}
	}

	camera_trigger_s trig{};

	while (_trigger_sub.update(&trig)) {

		// update geotagging subscriptions
		vehicle_global_position_s gpos{};
		_gpos_sub.copy(&gpos);

		vehicle_attitude_s att{};
		_att_sub.copy(&att);

		if (trig.timestamp == 0 ||
		    gpos.timestamp == 0 ||
		    att.timestamp == 0) {

			// reject until we have valid data
			continue;
		}

		if ((_cam_cap_fback >= 1) && !trig.feedback) {
			// Ignore triggers that are not feedback when camera capture feedback is enabled
			continue;
		}

		camera_capture_s capture{};

		// Fill timestamps
		capture.timestamp = trig.timestamp;
		capture.timestamp_utc = trig.timestamp_utc;

		// Fill image sequence
		capture.seq = trig.seq;

		// Fill position data
		capture.lat = gpos.lat;
		capture.lon = gpos.lon;
		capture.alt = gpos.alt;

		if (gpos.terrain_alt_valid) {
			capture.ground_distance = gpos.alt - gpos.terrain_alt;

		} else {
			capture.ground_distance = -1.0f;
		}

		// Fill attitude data
		gimbal_device_attitude_status_s gimbal{};

		if (_gimbal_sub.copy(&gimbal) && (hrt_elapsed_time(&gimbal.timestamp) < 1_s)) {
			const bool yaw_in_vehicle_frame = gimbal.device_flags
							  & gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME;
			const bool yaw_in_earth_frame = gimbal.device_flags
							& gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_IN_EARTH_FRAME;
			// Without an explicit yaw frame flag, the frame is implied by YAW_LOCK
			const bool legacy_yaw_lock = !yaw_in_vehicle_frame && !yaw_in_earth_frame
						     && (gimbal.device_flags & gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_LOCK);

			if ((yaw_in_earth_frame && !yaw_in_vehicle_frame) || legacy_yaw_lock) {
				// Gimbal yaw angle is absolute angle relative to North
				capture.q[0] = gimbal.q[0];
				capture.q[1] = gimbal.q[1];
				capture.q[2] = gimbal.q[2];
				capture.q[3] = gimbal.q[3];

			} else {
				// Gimbal quaternion frame is in the Earth frame rotated so that the x-axis is pointing
				// forward (yaw relative to vehicle). Get heading from the vehicle attitude and combine it
				// with the gimbal orientation.
				const matrix::Eulerf euler_vehicle(matrix::Quatf(att.q));
				const matrix::Quatf q_heading(matrix::Eulerf(0.0f, 0.0f, euler_vehicle(2)));
				matrix::Quatf q_gimbal(gimbal.q);
				q_gimbal = q_heading * q_gimbal;

				capture.q[0] = q_gimbal(0);
				capture.q[1] = q_gimbal(1);
				capture.q[2] = q_gimbal(2);
				capture.q[3] = q_gimbal(3);
			}

		} else {
			// No gimbal orientation, use vehicle attitude
			capture.q[0] = att.q[0];
			capture.q[1] = att.q[1];
			capture.q[2] = att.q[2];
			capture.q[3] = att.q[3];
		}

		capture.result = 1;

		// Cameras that report captures themselves (e.g. implementing the MAVLink
		// Camera Protocol) set CAM_CAP_REPORT to 0 so we don't emit a duplicate
		// CAMERA_IMAGE_CAPTURED.
		// The capture is still published and logged for geotagging regardless.
		capture.report = (_cam_cap_report != 0);

		_capture_pub.publish(capture);
	}
}

int
CameraFeedback::task_spawn(int argc, char *argv[])
{
	CameraFeedback *instance = new CameraFeedback();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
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

int
CameraFeedback::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int
CameraFeedback::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

The camera_feedback module publishes `CameraCapture` UORB topics when image capture has been triggered.

If camera capture is enabled, then trigger information from the camera capture pin is published;
otherwise trigger information at the point the camera was commanded to trigger is published
(from the `camera_trigger` module).

The `CAMERA_IMAGE_CAPTURED` message is then emitted (by streaming code) following `CameraCapture` updates,
unless `CAM_CAP_REPORT` is disabled (for cameras that report captures themselves, e.g. cameras
implementing the MAVLink Camera Protocol). `CameraCapture` topics are always logged and can be used
for geotagging regardless.

### Implementation

`CameraTrigger` topics are published by the `camera_trigger` module (`feedback` field set `false`)
when image capture is triggered, and may also be published by the  `camera_capture` driver
(with `feedback` field set `true`) if the camera capture pin is activated.

The `camera_feedback` module subscribes to `CameraTrigger`.
It discards topics from the `camera_trigger` module if camera capture is enabled.
For the topics that are not discarded it creates a `CameraCapture` topic with the timestamp information
from the `CameraTrigger` and position information from the vehicle.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("camera_feedback", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int camera_feedback_main(int argc, char *argv[])
{
	return ModuleBase::main(CameraFeedback::desc, argc, argv);
}
