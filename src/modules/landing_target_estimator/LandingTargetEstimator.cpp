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

/*
 * @file LandingTargetEstimator.cpp
 *
 * @author Nicolas de Palezieux (Sunflower Labs) <ndepal@gmail.com>
 * @author Mohammed Kabir <kabir@uasys.io>
 *
 */

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>

#include "LandingTargetEstimator.h"

namespace landing_target_estimator
{

ModuleBase::Descriptor LandingTargetEstimator::desc{task_spawn, custom_command, print_usage};

LandingTargetEstimator::LandingTargetEstimator(TargetSource source) :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_source(source)
{
}

bool LandingTargetEstimator::init()
{
	ScheduleOnInterval(20_ms); // 50 Hz, same rate as the previous task loop
	return true;
}

const char *LandingTargetEstimator::source_name(TargetSource source)
{
	return (source == TargetSource::Uwb) ? "uwb" : "irlock";
}

void LandingTargetEstimator::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);
		updateParams();
	}

	update();
}

void LandingTargetEstimator::update()
{
	_update_topics();

	/* predict */
	if (_estimator_initialized) {
		if (hrt_absolute_time() - _last_update > landing_target_estimator_TIMEOUT_US) {
			PX4_INFO("target lost, filter reset");
			_estimator_initialized = false;

		} else {
			const float dt = (hrt_absolute_time() - _last_predict) * 1e-6f; // [us] to [s]

			// predict target position with the help of accel data
			matrix::Vector3f a{_vehicle_acceleration.xyz};

			if (_vehicleAttitude_valid && _vehicle_acceleration_valid) {
				matrix::Quaternion<float> q_att(&_vehicleAttitude.q[0]);
				_R_att = matrix::Dcm<float>(q_att);
				a = _R_att * a;

			} else {
				a.zero();
			}

			_kalman_filter_x.predict(dt, -a(0), _param_ltest_acc_unc.get());
			_kalman_filter_y.predict(dt, -a(1), _param_ltest_acc_unc.get());

			_last_predict = hrt_absolute_time();
		}
	}

	if (!_new_measurement) {
		// nothing to do
		return;
	}

	// mark this sensor measurement as consumed
	_new_measurement = false;


	if (!_estimator_initialized) {
		float vx_init = _vehicleLocalPosition.v_xy_valid ? -_vehicleLocalPosition.vx : 0.f;
		float vy_init = _vehicleLocalPosition.v_xy_valid ? -_vehicleLocalPosition.vy : 0.f;
		PX4_INFO("Init %.2f %.2f", (double)vx_init, (double)vy_init);
		_kalman_filter_x.init(_target_position_report.rel_pos_x, vx_init, _param_ltest_pos_unc_in.get(), _param_ltest_vel_unc_in.get());
		_kalman_filter_y.init(_target_position_report.rel_pos_y, vy_init, _param_ltest_pos_unc_in.get(), _param_ltest_vel_unc_in.get());

		_estimator_initialized = true;
		_last_update = hrt_absolute_time();
		_last_predict = _last_update;

	} else {
		// update
		// variance is computed per measurement by the selected source (IR-LOCK or UWB)
		const float measurement_uncertainty = _target_position_report.variance;
		bool update_x = _kalman_filter_x.update(_target_position_report.rel_pos_x, measurement_uncertainty);
		bool update_y = _kalman_filter_y.update(_target_position_report.rel_pos_y, measurement_uncertainty);

		if (!update_x || !update_y) {
			if (!_faulty) {
				_faulty = true;
				PX4_INFO("Landing target measurement rejected:%s%s", update_x ? "" : " x", update_y ? "" : " y");
			}

		} else {
			_faulty = false;
		}

		if (!_faulty) {
			// only publish if both measurements were good

			_target_pose.timestamp = _target_position_report.timestamp;

			float x, xvel, y, yvel, covx, covx_v, covy, covy_v;
			_kalman_filter_x.getState(x, xvel);
			_kalman_filter_x.getCovariance(covx, covx_v);

			_kalman_filter_y.getState(y, yvel);
			_kalman_filter_y.getCovariance(covy, covy_v);

			_target_pose.is_static = (static_cast<TargetMode>(_param_ltest_mode.get()) == TargetMode::Stationary);

			_target_pose.rel_pos_valid = true;
			_target_pose.rel_vel_valid = true;
			_target_pose.rel_vel_ekf2_valid = _target_pose.is_static && _target_pose.rel_vel_valid;
			_target_pose.x_rel = x;
			_target_pose.y_rel = y;
			_target_pose.z_rel = _target_position_report.rel_pos_z ;
			_target_pose.vx_rel = xvel;
			_target_pose.vy_rel = yvel;

			_target_pose.cov_x_rel = covx;
			_target_pose.cov_y_rel = covy;

			_target_pose.cov_vx_rel = covx_v;
			_target_pose.cov_vy_rel = covy_v;

			if (_vehicleLocalPosition_valid && _vehicleLocalPosition.xy_valid) {
				_target_pose.x_abs = x + _vehicleLocalPosition.x;
				_target_pose.y_abs = y + _vehicleLocalPosition.y;
				_target_pose.z_abs = _target_position_report.rel_pos_z  + _vehicleLocalPosition.z;
				_target_pose.abs_pos_valid = true;

			} else {
				_target_pose.abs_pos_valid = false;
			}

			_targetPosePub.publish(_target_pose);

			_last_update = hrt_absolute_time();
			_last_predict = _last_update;
		}

		float innov_x, innov_cov_x, innov_y, innov_cov_y;
		_kalman_filter_x.getInnovations(innov_x, innov_cov_x);
		_kalman_filter_y.getInnovations(innov_y, innov_cov_y);

		_target_innovations.timestamp = _target_position_report.timestamp;
		_target_innovations.innov_x = innov_x;
		_target_innovations.innov_cov_x = innov_cov_x;
		_target_innovations.innov_y = innov_y;
		_target_innovations.innov_cov_y = innov_cov_y;

		_targetInnovationsPub.publish(_target_innovations);
	}
}

void LandingTargetEstimator::_update_topics()
{
	_vehicleLocalPosition_valid = _vehicleLocalPositionSub.update(&_vehicleLocalPosition);
	_vehicleAttitude_valid = _attitudeSub.update(&_vehicleAttitude);
	_vehicle_acceleration_valid = _vehicle_acceleration_sub.update(&_vehicle_acceleration);

	// Only the target source selected at start-up is read (no implicit priority between sources)
	if (_source == TargetSource::Uwb) {
		_update_uwb();

	} else {
		_update_irlock();
	}
}

void LandingTargetEstimator::_update_irlock()
{
	if (!_irlockReportSub.update(&_irlockReport)) {
		return;
	}

	if (!_vehicleAttitude_valid || !_vehicleLocalPosition_valid || !_vehicleLocalPosition.dist_bottom_valid) {
		// don't have the data needed for an update
		return;
	}

	if (!PX4_ISFINITE(_irlockReport.pos_y) || !PX4_ISFINITE(_irlockReport.pos_x)) {
		return;
	}

	matrix::Vector<float, 3> sensor_ray; // ray pointing towards target in body frame
	sensor_ray(0) = _irlockReport.pos_x * _param_ltest_scale_x.get(); // forward
	sensor_ray(1) = _irlockReport.pos_y * _param_ltest_scale_y.get(); // right
	sensor_ray(2) = 1.0f;

	// rotate unit ray according to sensor orientation
	_S_att = get_rot_matrix(static_cast<enum Rotation>(_param_ltest_sens_rot.get()));
	sensor_ray = _S_att * sensor_ray;

	// rotate the unit ray into the navigation frame
	matrix::Quaternion<float> q_att(&_vehicleAttitude.q[0]);
	_R_att = matrix::Dcm<float>(q_att);
	sensor_ray = _R_att * sensor_ray;

	if (fabsf(sensor_ray(2)) < min_irlock_ray_z) {
		// z component of measurement unsafe, don't use this measurement
		return;
	}

	_dist_z = _vehicleLocalPosition.dist_bottom - _param_ltest_sens_pos_z.get();

	// scale the ray so that its down component is equal to the height above the target
	_target_position_report.timestamp = _irlockReport.timestamp;
	_target_position_report.rel_pos_x = sensor_ray(0) / sensor_ray(2) * _dist_z;
	_target_position_report.rel_pos_y = sensor_ray(1) / sensor_ray(2) * _dist_z;
	_target_position_report.rel_pos_z = _dist_z;

	// Adjust relative position according to sensor offset
	_target_position_report.rel_pos_x += _param_ltest_sens_pos_x.get();
	_target_position_report.rel_pos_y += _param_ltest_sens_pos_y.get();

	// angular measurement noise (tan(rad)^2) scaled by the height above the target
	_target_position_report.variance = _param_ltest_meas_unc.get() * _dist_z * _dist_z;

	_new_measurement = true;
}

void LandingTargetEstimator::_update_uwb()
{
	if (!_sensorUwbSub.update(&_sensorUwb)) {
		return;
	}

	if (!_vehicleAttitude_valid || !_vehicleLocalPosition_valid) {
		// don't have the data needed for an update
		return;
	}

	const float r = _sensorUwb.distance;
	const float az = math::radians(_sensorUwb.aoa_azimuth_dev);
	const float el = math::radians(_sensorUwb.aoa_elevation_dev);

	if (!PX4_ISFINITE(r) || !PX4_ISFINITE(az) || !PX4_ISFINITE(el)) {
		PX4_DEBUG("UWB data is not finite");
		return;
	}

	// Reject angles outside of the usable measuring range of the antenna
	if (fabsf(_sensorUwb.aoa_azimuth_dev) > max_uwb_aoa_angle_degree
	    || fabsf(_sensorUwb.aoa_elevation_dev) > max_uwb_aoa_angle_degree) {
		return;
	}

	// Spherical (range, azimuth, elevation) to cartesian, in the UWB sensor frame.
	// The sensor frame is equal to body FRD for the reference mount: antennas facing down,
	// board parallel to the body, azimuth axis aligned with forward.
	//   x_s: forward, positive elevation tilts the ray forward
	//   y_s: right
	//   z_s: down, antenna boresight (az = el = 0)
	// Sign: the uwb_sr150 driver negates the raw SR150 angles. With that convention a
	// positive azimuth means the target is on the left, so y_s gets a minus sign.
	const matrix::Vector3f p_sensor{
		r * sinf(el),
		-r * cosf(el) *sinf(az),
		r * cosf(el) *cosf(az)};

	// Mount rotation (sensor frame to body frame), then the antenna lever arm in body frame.
	// orientation is limited to the valid Rotation range by the UWB_SENS_ROT parameter of the driver.
	const matrix::Dcmf R_mount = get_rot_matrix(static_cast<enum Rotation>(_sensorUwb.orientation));
	const matrix::Vector3f lever_arm{_sensorUwb.offset_x, _sensorUwb.offset_y, _sensorUwb.offset_z};
	const matrix::Vector3f p_body = R_mount * p_sensor + lever_arm;

	// Rotate into the navigation frame (NED)
	const matrix::Dcmf R_att{matrix::Quatf(_vehicleAttitude.q)};
	const matrix::Vector3f p_ned = R_att * p_body;

	_target_position_report.timestamp = _sensorUwb.timestamp;
	_target_position_report.rel_pos_x = p_ned(0);
	_target_position_report.rel_pos_y = p_ned(1);
	_target_position_report.rel_pos_z = p_ned(2);

	// angular measurement noise (tan(rad)^2) scaled by the UWB range
	_target_position_report.variance = _param_ltest_meas_unc.get() * r * r;

	_new_measurement = true;
}

} // namespace landing_target_estimator
