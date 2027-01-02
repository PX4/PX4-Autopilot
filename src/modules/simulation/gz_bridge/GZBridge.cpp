/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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

#include "GZBridge.hpp"

#include <uORB/Subscription.hpp>

#include <lib/atmosphere/atmosphere.h>
#include <lib/mathlib/mathlib.h>

#include <px4_platform_common/getopt.h>

#include <algorithm>
#include <iostream>
#include <string>

ModuleBase::Descriptor GZBridge::desc{task_spawn, custom_command, print_usage};

GZBridge::GZBridge(const std::string &world, const std::string &model_name) :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_world_name(world),
	_model_name(model_name)
{
	updateParams();
}

GZBridge::~GZBridge()
{
	for (auto &sub_topic : _node.SubscribedTopics()) {
		_node.Unsubscribe(sub_topic);
	}
}

int GZBridge::init()
{
	// REQUIRED:
	if (!subscribeClock(true)) {
		return PX4_ERROR;
	}

	// Sensor timestamps must be nonzero before the EKF starts receiving samples.
	if (!waitForClock(60_s)) {
		PX4_ERR("timed out waiting for the clock of Gazebo world %s", _world_name.c_str());
		return PX4_ERROR;
	}

	if (!subscribePoseInfo(true)) {
		return PX4_ERROR;
	}

	// OPTIONAL:
	if (_param_sim_gz_en_imu.get()) {
		if (!subscribeImu(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_mag.get()) {
		if (!subscribeMag(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_gps.get()) {
		if (!subscribeNavsat(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_baro.get()) {
		if (!subscribeAirPressure(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_lidar.get()) {
		if (!subscribeDistanceSensor(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_aspd.get()) {
		if (!subscribeAirspeed(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_flow.get()) {
		if (!subscribeOpticalFlow(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_odom.get()) {
		if (!subscribeOdometry(false)) {
			return PX4_ERROR;
		}
	}

	if (_param_sim_gz_en_lidar.get()) {
		if (!subscribeLaserScan(false)) {
			return PX4_ERROR;
		}
	}

	// ESC mixing interface
	if (!_mixing_interface_esc.init(_model_name)) {
		PX4_ERR("failed to init ESC output");
		return PX4_ERROR;
	}

	// Servo mixing interface
	if (!_mixing_interface_servo.init(_model_name)) {
		PX4_ERR("failed to init servo output");
		return PX4_ERROR;
	}

	// Wheel mixing interface
	if (!_mixing_interface_wheel.init(_model_name)) {
		PX4_ERR("failed to init motor output");
		return PX4_ERROR;
	}

#if defined(CONFIG_MODULES_GIMBAL)

	// Gimbal mixing interface
	if (!_gimbal.init(_world_name, _model_name)) {
		PX4_ERR("failed to init gimbal");
		return PX4_ERROR;
	}

#endif // CONFIG_MODULES_GIMBAL

	ScheduleNow();
	return OK;
}

void GZBridge::Run()
{
	if (should_exit()) {
		ScheduleClear();

		_mixing_interface_esc.stop();
		_mixing_interface_servo.stop();
		_mixing_interface_wheel.stop();
		_gimbal.stop();

		exit_and_cleanup(desc);
		return;
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);

		updateParams();

		_mixing_interface_esc.updateParams();
		_mixing_interface_servo.updateParams();
		_mixing_interface_wheel.updateParams();
		_gimbal.updateParams();
	}

	ScheduleDelayed(10_ms);
}

bool GZBridge::waitForClock(hrt_abstime timeout) const
{
	// A paused world cannot wake a lockstep sleep, even after the first clock message.
	const auto host_time = []() {
		struct timespec ts {};
		system_clock_gettime(CLOCK_MONOTONIC, &ts);
		return ts_to_abstime(&ts);
	};

	const hrt_abstime start = host_time();
	hrt_abstime first_tick = 0;

	while (host_time() - start < timeout) {
		if (_realtime_clock_set.load()) {
			// The first message sets only CLOCK_REALTIME. Wait for 25 ms of advancing
			// PX4 time. In lockstep, later Gazebo messages drive this clock.
			const hrt_abstime now = hrt_absolute_time();

			if (first_tick == 0 || now < first_tick) {
				first_tick = now;

			} else if (now - first_tick >= 25_ms) {
				return true;
			}
		}

		system_usleep(1_ms);
	}

	return false;
}

bool GZBridge::subscribeClock(bool required)
{
	std::string clock_topic = "/world/" + _world_name + "/clock";

	if (!_node.Subscribe(clock_topic, &GZBridge::clockCallback, this)) {
		PX4_ERR("failed to subscribe to %s", clock_topic.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribePoseInfo(bool required)
{
	std::string world_pose_topic = "/world/" + _world_name + "/pose/info";

	if (!_node.Subscribe(world_pose_topic, &GZBridge::poseInfoCallback, this)) {
		PX4_ERR("failed to subscribe to %s", world_pose_topic.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribeImu(bool required)
{
	uint8_t count = math::min(_MAX_IMU_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_imu.get()));

	for (uint8_t i = 0; i < _MAX_IMU_SENSORS; i++) {
		std::string imu_topic;

		if (i == 0) {
			imu_topic = buildBaseTopic() + "imu_sensor/imu";

		} else {
			imu_topic = buildBaseTopic() + "imu_sensor_" + std::to_string(i) + "/imu";
		}

		// Pass IMU index in the callback
		std::function<void(const gz::msgs::IMU &)> callback = [this, i](const gz::msgs::IMU & msg) {
			imuCallback(msg, i);
		};

		if (!_node.Subscribe(imu_topic, callback)) {
			// Only fail if instance 0 fails and it's marked as required
			if (i == 0 && required) {
				PX4_ERR("failed to subscribe to primary IMU topic: %s", imu_topic.c_str());
				return false;
			}

			if (i < count) { PX4_WARN("IMU instance %d topic not found: %s", i, imu_topic.c_str()); }

		} else {
			PX4_INFO("Subscribed to IMU[%d]: %s", i, imu_topic.c_str());
		}
	}

	return true;
}

bool GZBridge::subscribeMag(bool required)
{
	uint8_t count = math::min(_MAX_MAG_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_mag.get()));

	for (uint8_t i = 0; i < _MAX_MAG_SENSORS; i++) {
		std::string mag_topic;

		if (i == 0) {
			mag_topic = buildBaseTopic() + "magnetometer_sensor/magnetometer";

		} else {
			mag_topic = buildBaseTopic() + "magnetometer_sensor_" + std::to_string(i) + "/magnetometer";
		}

		// Pass Magnetometer index in the callback
		std::function<void(const gz::msgs::Magnetometer &)> callback = [this, i](const gz::msgs::Magnetometer & msg) {
			magnetometerCallback(msg, i);
		};

		if (!_node.Subscribe(mag_topic, callback)) {
			// Only fail if instance 0 fails and it's marked as required
			if (i == 0 && required) {
				PX4_ERR("failed to subscribe to primary Magnetometer topic: %s", mag_topic.c_str());
				return false;
			}

			if (i < count) { PX4_WARN("Magnetometer instance %d topic not found: %s", i, mag_topic.c_str()); }

		} else {
			PX4_INFO("Subscribed to Magnetometer[%d]: %s", i, mag_topic.c_str());
		}
	}

	return true;
}

bool GZBridge::subscribeOdometry(bool required)
{
	// odom: /world/$WORLD/model/$MODEL/link/base_link/odometry_with_covariance
	std::string odometry_topic = "/model/" + _model_name + "/odometry_with_covariance";

	if (!_node.Subscribe(odometry_topic, &GZBridge::odometryCallback, this)) {
		PX4_ERR("failed to subscribe to %s", odometry_topic.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribeLaserScan(bool required)
{
	std::string laser_scan_topic = buildBaseTopic("link") + "lidar_2d_v2/scan";

	if (!_node.Subscribe(laser_scan_topic, &GZBridge::laserScanCallback, this)) {
		PX4_WARN("failed to subscribe to %s", laser_scan_topic.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribeDistanceSensor(bool required)
{
	std::string lidar_sensor = buildBaseTopic("lidar_sensor_link") + "lidar/scan";

	// Find the lidar link orientation relative to the base_link
	gz::msgs::Empty req;
	gz::msgs::Scene scene;
	bool result = false;

	// Without the link orientation a down-facing lidar would be reported as forward-facing, so publish nothing
	if (!_node.Request("/world/" + _world_name + "/scene/info", req, 1000, scene, result) || !result) {
		PX4_WARN("scene/info request failed, lidar orientation unknown, not publishing distance_sensor");
		return required ? false : true;
	}

	const auto model = std::find_if(scene.model().begin(), scene.model().end(),
	[this](const gz::msgs::Model & m) { return m.name() == _model_name; });

	if (model == scene.model().end()) {
		PX4_WARN("%s not found in scene/info, lidar orientation unknown, not publishing distance_sensor", _model_name.c_str());
		return required ? false : true;
	}

	// link poses are relative to the model frame
	gz::math::Quaterniond q_model_base{gz::math::Quaterniond::Identity};
	gz::math::Quaterniond q_model_lidar{gz::math::Quaterniond::Identity};
	bool lidar_found = false;

	for (const auto &link : model->link()) {
		if (link.name() == "base_link") {
			q_model_base = gz::msgs::Convert(link.pose()).Rot();

		} else if (link.name() == "lidar_sensor_link") {
			q_model_lidar = gz::msgs::Convert(link.pose()).Rot();
			lidar_found = true;
		}
	}

	// models without a lidar have no lidar_sensor_link, nothing to subscribe to
	if (!lidar_found) {
		return true;
	}

	_lidar_link_q = q_model_base.Inverse() * q_model_lidar;

	// subscribe only once _lidar_link_q is set, so the callback never reads it mid-update
	if (!_node.Subscribe(lidar_sensor, &GZBridge::laserScantoLidarSensorCallback, this)) {
		PX4_WARN("failed to subscribe to %s", lidar_sensor.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribeAirspeed(bool required)
{
	std::string airspeed_topic = buildBaseTopic("airspeed_link") + "air_speed/air_speed";

	if (!_node.Subscribe(airspeed_topic, &GZBridge::airspeedCallback, this)) {
		PX4_ERR("failed to subscribe to %s", airspeed_topic.c_str());
		return required ? false : true;
	}

	return true;
}

bool GZBridge::subscribeAirPressure(bool required)
{
	uint8_t count = math::min(_MAX_BARO_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_baro.get()));

	for (uint8_t i = 0; i < _MAX_BARO_SENSORS; i++) {
		std::string baro_topic;

		if (i == 0) {
			baro_topic = buildBaseTopic() + "air_pressure_sensor/air_pressure";

		} else {
			baro_topic = buildBaseTopic() + "air_pressure_sensor_" + std::to_string(i) + "/air_pressure";
		}

		// Pass Barometer index in the callback
		std::function<void(const gz::msgs::FluidPressure &)> callback = [this, i](const gz::msgs::FluidPressure & msg) {
			airPressureCallback(msg, i);
		};

		if (!_node.Subscribe(baro_topic, callback)) {
			// Only fail if instance 0 fails and it's marked as required
			if (i == 0 && required) {
				PX4_ERR("failed to subscribe to primary Barometer topic: %s", baro_topic.c_str());
				return false;
			}

			if (i < count) { PX4_WARN("Barometer instance %d topic not found: %s", i, baro_topic.c_str()); }

		} else {
			PX4_INFO("Subscribed to Barometer[%d]: %s", i, baro_topic.c_str());
		}
	}

	return true;
}

bool GZBridge::subscribeNavsat(bool required)
{
	uint8_t count = math::min(_MAX_GNSS_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_gps.get()));

	for (uint8_t i = 0; i < _MAX_GNSS_SENSORS; i++) {
		std::string gnss_topic;

		if (i == 0) {
			gnss_topic = buildBaseTopic() + "navsat_sensor/navsat";

		} else {
			gnss_topic = buildBaseTopic() + "navsat_sensor_" + std::to_string(i) + "/navsat";
		}

		// Pass GPS index in the callback
		std::function<void(const gz::msgs::NavSat &)> callback = [this, i](const gz::msgs::NavSat & msg) {
			navSatCallback(msg, i);
		};

		if (!_node.Subscribe(gnss_topic, callback)) {
			// Only fail if instance 0 fails and it's marked as required
			if (i == 0 && required) {
				PX4_ERR("failed to subscribe to primary GPS topic: %s", gnss_topic.c_str());
				return false;
			}

			if (i < count) { PX4_WARN("GPS instance %d topic not found: %s", i, gnss_topic.c_str()); }

		} else {
			PX4_INFO("Subscribed to GPS[%d]: %s", i, gnss_topic.c_str());
		}
	}

	return true;
}

bool GZBridge::subscribeOpticalFlow(bool required)
{
	std::string flow_topic = buildBaseTopic("flow_link") + "optical_flow/optical_flow";

	if (!_node.Subscribe(flow_topic, &GZBridge::opticalFlowCallback, this)) {
		PX4_ERR("failed to subscribe to %s", flow_topic.c_str());
		return required ? false : true;
	}

	return true;
}

void GZBridge::clockCallback(const gz::msgs::Clock &msg)
{
	// NOTE: PX4-SITL time needs to stay in sync with gz, so this clock-sync will happen on every callback.
	struct timespec ts;
	ts.tv_sec = msg.sim().sec();
	ts.tv_nsec = msg.sim().nsec();

	if (!_realtime_clock_set.load()) {
		// Set initial real time clock at startup
		px4_clock_settime(CLOCK_REALTIME, &ts);
		_realtime_clock_set.store(true);

	} else {
		// Keep monotonic clock synchronized
		px4_clock_settime(CLOCK_MONOTONIC, &ts);
	}
}

void GZBridge::opticalFlowCallback(const px4::msgs::OpticalFlow &msg)
{
	sensor_optical_flow_s report = {};

	report.timestamp = hrt_absolute_time();
	report.timestamp_sample = msg.time_usec();
	report.pixel_flow[0] = msg.integrated_x();
	report.pixel_flow[1] = msg.integrated_y();
	report.quality = msg.quality();
	report.integration_timespan_us = msg.integration_time_us();

	// Static data
	device::Device::DeviceId id;
	id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
	id.devid_s.bus = 0;
	id.devid_s.address = 0;
	id.devid_s.devtype = DRV_FLOW_DEVTYPE_SIM;
	report.device_id = id.devid;

	// values taken from PAW3902
	report.mode = sensor_optical_flow_s::MODE_LOWLIGHT;
	report.max_flow_rate = 7.4f;
	report.min_ground_distance = 0.f;
	report.max_ground_distance = 30.f;
	report.error_count = 0;

	// No delta angle
	// No distance
	// This means that delta angle will come from vehicle gyro
	// Distance will come from vehicle distance sensor

	_optical_flow_pub.publish(report);
}

void GZBridge::magnetometerCallback(const gz::msgs::Magnetometer &msg, uint8_t instance_index)
{
	// Bounds check and safety guard
	uint8_t count = math::min(_MAX_MAG_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_mag.get()));

	if (instance_index >= count) {
		return;
	}

	const uint64_t timestamp = hrt_absolute_time();

	_px4_mag[instance_index].set_temperature(_temperature); // this will be static if no airspeed sensor is on the model.

	// The field is in tesla and in the sensor's FLU frame if the Magnetometer system is loaded with
	// use_units_gauss=false and use_earth_frame_ned=false (server.config, gz-sim >= 8.6).
	// Other setups (standalone gz, older gz-sim, worlds with their own systems) still get the legacy
	// output: gauss, with the NED field components placed on the ENU world axes.
	// Earth's field is 2.2e-5 to 6.7e-5 T (0.22 to 0.67 G), so a magnitude above 1e-2 can only be gauss.
	const gz::math::Vector3d field(msg.field_tesla().x(), msg.field_tesla().y(), msg.field_tesla().z());

	if (field.Length() > 1e-2) {
		static bool legacy_warned = false;

		if (!legacy_warned) {
			PX4_WARN("gz magnetometer is in legacy mode (gauss, NED components on ENU axes), heading will be wrong. "
				 "Set use_units_gauss and use_earth_frame_ned to false for the Magnetometer system");
			legacy_warned = true;
		}

		_px4_mag[instance_index].update(timestamp, -field.Y(), -field.X(), field.Z());
		return;
	}

	// Rotate FLU to FRD like the IMU and convert tesla to gauss
	static const auto q_FLU_to_FRD = gz::math::Quaterniond(0, 1, 0, 0);
	static constexpr double TESLA_TO_GAUSS = 1e4;

	const gz::math::Vector3d field_frd = q_FLU_to_FRD.RotateVector(field) * TESLA_TO_GAUSS;

	_px4_mag[instance_index].update(timestamp, field_frd.X(), field_frd.Y(), field_frd.Z());
}

void GZBridge::airPressureCallback(const gz::msgs::FluidPressure &msg, uint8_t instance_index)
{
	// Bounds check and safety guard
	uint8_t count = math::min(_MAX_BARO_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_baro.get()));

	if (instance_index >= count) {
		return;
	}

	_px4_baro[instance_index].set_temperature(_temperature); // this will be static if no airspeed sensor is on the model.
	_px4_baro[instance_index].update(hrt_absolute_time(), msg.pressure());
}

void GZBridge::airspeedCallback(const gz::msgs::AirSpeed &msg)
{
	const uint64_t timestamp = hrt_absolute_time();
	_failure_config.update();

	device::Device::DeviceId id{};
	id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
	id.devid_s.devtype = DRV_DIFF_PRESS_DEVTYPE_SIM;
	id.devid_s.bus = 1;
	id.devid_s.address = 1;

	differential_pressure_s report{};
	report.timestamp = timestamp;
	report.timestamp_sample = timestamp;
	report.device_id = id.devid;
	report.differential_pressure_pa = msg.diff_pressure(); // hPa to Pa;
	_temperature = static_cast<float>(msg.temperature()) + atmosphere::kAbsoluteNullCelsius; // K to C
	report.temperature = _temperature;
	report.pitot_temperature = NAN;

	if (failure_injection::process_airspeed(_failure_config, 0, report, _airspeed_failure)) {
		_differential_pressure_pub.publish(report);
	}
}

void GZBridge::imuCallback(const gz::msgs::IMU &msg, uint8_t instance_index)
{
	// Bounds check and safety guard
	uint8_t count = math::min(_MAX_IMU_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_imu.get()));

	if (instance_index >= count) {
		return;
	}

	const uint64_t timestamp_sample = msg.header().stamp().sec() * 1000000ULL + msg.header().stamp().nsec() / 1000ULL;

	// The simulated clock can be marginally behind the header stamp due to topic delivery ordering
	const uint64_t timestamp = std::min(timestamp_sample, hrt_absolute_time());

	// FLU -> FRD
	static const auto q_FLU_to_FRD = gz::math::Quaterniond(0, 1, 0, 0);

	gz::math::Vector3d accel_b = q_FLU_to_FRD.RotateVector(gz::math::Vector3d(
					     msg.linear_acceleration().x(),
					     msg.linear_acceleration().y(),
					     msg.linear_acceleration().z()));

	gz::math::Vector3d gyro_b = q_FLU_to_FRD.RotateVector(gz::math::Vector3d(
					    msg.angular_velocity().x(),
					    msg.angular_velocity().y(),
					    msg.angular_velocity().z()));

	// Update the specific IMU instance wrapper
	_px4_accel[instance_index].update(timestamp, accel_b.X(), accel_b.Y(), accel_b.Z());
	_px4_gyro[instance_index].update(timestamp, gyro_b.X(), gyro_b.Y(), gyro_b.Z());
}

void GZBridge::poseInfoCallback(const gz::msgs::Pose_V &msg)
{
	const uint64_t timestamp = hrt_absolute_time();
	const uint64_t timestamp_sample = msg.header().stamp().sec() * 1000000ULL + msg.header().stamp().nsec() / 1000;

	if (timestamp_sample <= _timestamp_prev) {
		return;
	}

	for (int p = 0; p < msg.pose_size(); p++) {
		if (msg.pose(p).name() == _model_name) {

			const bool have_previous_pose = _timestamp_prev != 0;
			const double dt = (timestamp_sample - _timestamp_prev) * 1e-6;
			_timestamp_prev = timestamp_sample;

			gz::msgs::Vector3d pose_position = msg.pose(p).position();
			gz::msgs::Quaternion pose_orientation = msg.pose(p).orientation();

			// ground truth
			gz::math::Quaterniond q_gr = gz::math::Quaterniond(
							     pose_orientation.w(),
							     pose_orientation.x(),
							     pose_orientation.y(),
							     pose_orientation.z());

			gz::math::Quaterniond q_nb;
			GZBridge::rotateQuaternion(q_nb, q_gr);

			// publish attitude groundtruth
			vehicle_attitude_s vehicle_attitude_groundtruth{};
			vehicle_attitude_groundtruth.timestamp_sample = timestamp_sample;
			vehicle_attitude_groundtruth.q[0] = q_nb.W();
			vehicle_attitude_groundtruth.q[1] = q_nb.X();
			vehicle_attitude_groundtruth.q[2] = q_nb.Y();
			vehicle_attitude_groundtruth.q[3] = q_nb.Z();
			vehicle_attitude_groundtruth.timestamp = timestamp;
			_attitude_ground_truth_pub.publish(vehicle_attitude_groundtruth);

			const matrix::Quatf attitude{vehicle_attitude_groundtruth.q};

			if (have_previous_pose) {
				// Use the shortest relative rotation expressed in the FRD body frame.
				const matrix::Quatf rotation = (_attitude_prev.inversed() * attitude).canonical();
				const matrix::Vector3f angular_velocity = matrix::AxisAnglef(rotation) / static_cast<float>(dt);
				vehicle_angular_velocity_s vehicle_angular_velocity_groundtruth{};
				vehicle_angular_velocity_groundtruth.timestamp_sample = timestamp_sample;
				vehicle_angular_velocity_groundtruth.timestamp = timestamp;
				angular_velocity.copyTo(vehicle_angular_velocity_groundtruth.xyz);
				_angular_velocity_ground_truth_pub.publish(vehicle_angular_velocity_groundtruth);
			}

			_attitude_prev = attitude;

			vehicle_local_position_s local_position_groundtruth{};
			local_position_groundtruth.timestamp_sample = timestamp_sample;
			// position ENU -> NED
			const matrix::Vector3d position{pose_position.y(), pose_position.x(), -pose_position.z()};
			const matrix::Vector3d velocity{(position - _position_prev) / dt};
			const matrix::Vector3d acceleration{(velocity - _velocity_prev) / dt};

			_position_prev = position;
			_velocity_prev = velocity;

			local_position_groundtruth.ax = acceleration(0);
			local_position_groundtruth.ay = acceleration(1);
			local_position_groundtruth.az = acceleration(2);
			local_position_groundtruth.vx = velocity(0);
			local_position_groundtruth.vy = velocity(1);
			local_position_groundtruth.vz = velocity(2);
			local_position_groundtruth.x = position(0);
			local_position_groundtruth.y = position(1);
			local_position_groundtruth.z = position(2);

			local_position_groundtruth.heading = matrix::Eulerf(attitude).psi();

			if (_pos_ref.isInitialized()) {

				local_position_groundtruth.ref_lat = _pos_ref.getProjectionReferenceLat(); // Reference point latitude in degrees
				local_position_groundtruth.ref_lon = _pos_ref.getProjectionReferenceLon(); // Reference point longitude in degrees
				local_position_groundtruth.ref_alt = _alt_ref;
				local_position_groundtruth.ref_timestamp = _pos_ref.getProjectionReferenceTimestamp();
				local_position_groundtruth.xy_global = true;
				local_position_groundtruth.z_global = true;

			} else {
				local_position_groundtruth.ref_lat = static_cast<double>(NAN);
				local_position_groundtruth.ref_lon = static_cast<double>(NAN);
				local_position_groundtruth.ref_alt = NAN;
				local_position_groundtruth.ref_timestamp = 0;
				local_position_groundtruth.xy_global = false;
				local_position_groundtruth.z_global = false;
			}

			local_position_groundtruth.timestamp = timestamp;
			_lpos_ground_truth_pub.publish(local_position_groundtruth);
			return;
		}
	}
}

void GZBridge::odometryCallback(const gz::msgs::OdometryWithCovariance &msg)
{
	const uint64_t timestamp = hrt_absolute_time();

	vehicle_odometry_s report{};
	report.timestamp_sample = timestamp;
	report.timestamp = timestamp;

	// gz odometry position is in ENU frame and needs to be converted to NED
	report.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
	report.position[0] = msg.pose_with_covariance().pose().position().y();
	report.position[1] = msg.pose_with_covariance().pose().position().x();
	report.position[2] = -msg.pose_with_covariance().pose().position().z();

	// gz odometry orientation is "body FLU->ENU" and needs to be converted in "body FRD->NED"
	gz::msgs::Quaternion pose_orientation = msg.pose_with_covariance().pose().orientation();
	gz::math::Quaterniond q_gr = gz::math::Quaterniond(
					     pose_orientation.w(),
					     pose_orientation.x(),
					     pose_orientation.y(),
					     pose_orientation.z());
	gz::math::Quaterniond q_nb;
	GZBridge::rotateQuaternion(q_nb, q_gr);
	report.q[0] = q_nb.W();
	report.q[1] = q_nb.X();
	report.q[2] = q_nb.Y();
	report.q[3] = q_nb.Z();

	// gz odometry linear velocity is in body FLU and needs to be converted in body FRD
	report.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_BODY_FRD;
	report.velocity[0] = msg.twist_with_covariance().twist().linear().x();
	report.velocity[1] = -msg.twist_with_covariance().twist().linear().y();
	report.velocity[2] = -msg.twist_with_covariance().twist().linear().z();

	// gz odometry angular velocity is in body FLU and need to be converted in body FRD
	report.angular_velocity[0] = msg.twist_with_covariance().twist().angular().x();
	report.angular_velocity[1] = -msg.twist_with_covariance().twist().angular().y();
	report.angular_velocity[2] = -msg.twist_with_covariance().twist().angular().z();

	// VISION_POSITION_ESTIMATE covariance
	//  pose 6x6 cross-covariance matrix
	//  (states: x, y, z, roll, pitch, yaw).
	//  If unknown, assign NaN value to first element in the array.
	report.position_variance[0] = msg.pose_with_covariance().covariance().data(7);  // Y  row 1, col 1
	report.position_variance[1] = msg.pose_with_covariance().covariance().data(0);  // X  row 0, col 0
	report.position_variance[2] = msg.pose_with_covariance().covariance().data(14); // Z  row 2, col 2

	report.orientation_variance[0] = msg.pose_with_covariance().covariance().data(21); // R  row 3, col 3
	report.orientation_variance[1] = msg.pose_with_covariance().covariance().data(28); // P  row 4, col 4
	report.orientation_variance[2] = msg.pose_with_covariance().covariance().data(35); // Y  row 5, col 5

	report.velocity_variance[0] = msg.twist_with_covariance().covariance().data(7);  // Y  row 1, col 1
	report.velocity_variance[1] = msg.twist_with_covariance().covariance().data(0);  // X  row 0, col 0
	report.velocity_variance[2] = msg.twist_with_covariance().covariance().data(14); // Z  row 2, col 2

	// report.reset_counter = vpe.reset_counter;

	_failure_config.update();

	if (failure_injection::process(_failure_config, failure_injection_s::FAILURE_UNIT_SENSOR_VIO, 0, report,
				       _visual_odometry_stuck)) {
		_visual_odometry_pub.publish(report);
	}
}

void GZBridge::addGpsNoise(double &latitude, double &longitude, double &altitude,
			   float &vel_north, float &vel_east, float &vel_down, uint8_t instance_index)
{
	_gnss_pos_noise_n[instance_index] = _pos_markov_time * _gnss_pos_noise_n[instance_index] +
					    _pos_random_walk * math::generate_wgn() * _pos_noise_amplitude -
					    0.02f * _gnss_pos_noise_n[instance_index];

	_gnss_pos_noise_e[instance_index] = _pos_markov_time * _gnss_pos_noise_e[instance_index] +
					    _pos_random_walk * math::generate_wgn() * _pos_noise_amplitude -
					    0.02f * _gnss_pos_noise_e[instance_index];

	_gnss_pos_noise_d[instance_index] = _pos_markov_time * _gnss_pos_noise_d[instance_index] +
					    _pos_random_walk * math::generate_wgn() * _pos_noise_amplitude * 1.5f -
					    0.02f * _gnss_pos_noise_d[instance_index];

	add_vector_to_global_position(latitude, longitude, _gnss_pos_noise_n[instance_index],
				      _gnss_pos_noise_e[instance_index], &latitude, &longitude);
	altitude += (double)_gnss_pos_noise_d[instance_index];

	_gnss_vel_noise_n[instance_index] = _vel_markov_time * _gnss_vel_noise_n[instance_index] +
					    _vel_noise_density * math::generate_wgn() * _vel_noise_amplitude;

	_gnss_vel_noise_e[instance_index] = _vel_markov_time * _gnss_vel_noise_e[instance_index] +
					    _vel_noise_density * math::generate_wgn() * _vel_noise_amplitude;

	_gnss_vel_noise_d[instance_index] = _vel_markov_time * _gnss_vel_noise_d[instance_index] +
					    _vel_noise_density * math::generate_wgn() * _vel_noise_amplitude * 1.2f;

	vel_north += _gnss_vel_noise_n[instance_index];
	vel_east += _gnss_vel_noise_e[instance_index];
	vel_down += _gnss_vel_noise_d[instance_index];
}

void GZBridge::navSatCallback(const gz::msgs::NavSat &msg, uint8_t instance_index)
{
	uint8_t count = math::min(_MAX_GNSS_SENSORS, static_cast<uint8_t>(_param_sim_gz_en_gps.get()));

	if (instance_index >= count) {
		return;
	}

	const uint64_t timestamp = hrt_absolute_time();
	_failure_config.update();

	// initialize gnss position
	if (!_pos_ref.isInitialized()) {
		_pos_ref.initReference(msg.latitude_deg(), msg.longitude_deg(), timestamp);
		_alt_ref = msg.altitude();
		return;
	}

	double latitude = msg.latitude_deg();
	double longitude = msg.longitude_deg();
	double altitude = msg.altitude();
	float vel_north = msg.velocity_north();
	float vel_east = msg.velocity_east();
	float vel_down = -msg.velocity_up();

	if (instance_index == 0) {
		vehicle_global_position_s gnss_truth{};
		gnss_truth.timestamp = timestamp;
		gnss_truth.timestamp_sample = timestamp;
		gnss_truth.lat = latitude;
		gnss_truth.lon = longitude;
		gnss_truth.alt = altitude;
		_gpos_ground_truth_pub.publish(gnss_truth);
	}

	// Apply noise model (based on ublox F9P)
	addGpsNoise(latitude, longitude, altitude, vel_north, vel_east, vel_down, instance_index);

	// Device ID
	device::Device::DeviceId id{};
	id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
	id.devid_s.devtype = DRV_GPS_DEVTYPE_SIM;
	id.devid_s.bus = 1;
	id.devid_s.address = instance_index + 1;

	sensor_gnss_s sensor_gnss{};

	if (_param_sim_gps_used.get() >= 4) {
		// fix
		sensor_gnss.fix_type = 3; // 3D fix
		sensor_gnss.speed_accuracy = 0.4f;
		sensor_gnss.course_accuracy = 0.1f;
		sensor_gnss.eph = 0.9f;
		sensor_gnss.epv = 1.78f;
		sensor_gnss.hdop = 0.7f;
		sensor_gnss.vdop = 1.1f;

	} else {
		// no fix
		sensor_gnss.fix_type = 0; // No fix
		sensor_gnss.speed_accuracy = 100.f;
		sensor_gnss.course_accuracy = 100.f;
		sensor_gnss.eph = 100.f;
		sensor_gnss.epv = 100.f;
		sensor_gnss.hdop = 100.f;
		sensor_gnss.vdop = 100.f;
	}

	sensor_gnss.timestamp = timestamp;
	sensor_gnss.timestamp_sample = timestamp;
	sensor_gnss.time_utc_usec = 0;
	sensor_gnss.device_id = id.devid;
	sensor_gnss.latitude = latitude;
	sensor_gnss.longitude = longitude;
	sensor_gnss.altitude_msl = altitude;
	sensor_gnss.altitude_ellipsoid = altitude;
	sensor_gnss.noise = 0;
	sensor_gnss.jamming_indicator = 0;
	sensor_gnss.ground_speed = sqrtf(vel_north * vel_north + vel_east * vel_east);
	sensor_gnss.vel_north = vel_north;
	sensor_gnss.vel_east = vel_east;
	sensor_gnss.vel_down = vel_down;
	sensor_gnss.course = atan2(vel_east, vel_north);
	sensor_gnss.timestamp_time_relative = 0;
	sensor_gnss.automatic_gain_control = 0;
	sensor_gnss.jamming_state = 0;
	sensor_gnss.spoofing_state = 0;
	sensor_gnss.vel_ned_valid = true;
	sensor_gnss.satellites_used = _param_sim_gps_used.get();

	// Receiver status set by a Gazebo plugin (e.g. a GNSS jammer) overrides the defaults above
	for (const auto &entry : msg.header().data()) {
		if (entry.value_size() == 0) {
			continue;
		}

		const std::string &key = entry.key();
		const char *value = entry.value(0).c_str();

		if (key == "jamming_state") {
			sensor_gnss.jamming_state = atoi(value);

		} else if (key == "jamming_indicator") {
			sensor_gnss.jamming_indicator = atoi(value);

		} else if (key == "fix_type") {
			sensor_gnss.fix_type = atoi(value);

		} else if (key == "eph") {
			sensor_gnss.eph = strtof(value, nullptr);

		} else if (key == "epv") {
			sensor_gnss.epv = strtof(value, nullptr);
		}
	}

	if (failure_injection::process_gnss(_failure_config, instance_index, sensor_gnss, _gnss_stuck[instance_index])) {
		_sensor_gnss_pub[instance_index].publish(sensor_gnss);
	}
}

void GZBridge::laserScantoLidarSensorCallback(const gz::msgs::LaserScan &msg)
{
	_px4_rangefinder.set_min_distance(static_cast<float>(msg.range_min()));
	_px4_rangefinder.set_max_distance(static_cast<float>(msg.range_max()));
	_px4_rangefinder.set_rangefinder_type(distance_sensor_s::MAV_DISTANCE_SENSOR_LASER);

	// despite its name, world_pose is the sensor pose relative to its parent link (lidar_sensor_link),
	// which is why it is composed with _lidar_link_q below to get the orientation in the body frame
	gz::msgs::Quaternion pose_orientation = msg.world_pose().orientation();
	gz::math::Quaterniond q_sensor = gz::math::Quaterniond(
			pose_orientation.w(),
			pose_orientation.x(),
			pose_orientation.y(),
			pose_orientation.z());

	const float distance = static_cast<float>(msg.ranges()[0]);

	const gz::math::Quaterniond q_body_flu = _lidar_link_q * q_sensor;

	// Gazebo uses FLU, distance_sensor.q is expected in FRD (rotate 180 deg about x on both sides)
	const gz::math::Quaterniond q_body(q_body_flu.W(), q_body_flu.X(), -q_body_flu.Y(), -q_body_flu.Z());
	const gz::math::Vector3d dir = q_body.RotateVector(gz::math::Vector3d::UnitX);

	auto points_like = [&](const gz::math::Vector3d & ref) {
		return dir.Dot(ref) > std::cos(3.0 * M_PI / 180.0);
	};

	if (points_like(gz::math::Vector3d::UnitX)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_FORWARD_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else if (points_like(gz::math::Vector3d::UnitZ)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_DOWNWARD_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else if (points_like(-gz::math::Vector3d::UnitZ)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_UPWARD_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else if (points_like(-gz::math::Vector3d::UnitY)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_LEFT_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else if (points_like(gz::math::Vector3d::UnitY)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_RIGHT_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else if (points_like(-gz::math::Vector3d::UnitX)) {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_BACKWARD_FACING);
		_px4_rangefinder.update(hrt_absolute_time(), distance);

	} else {
		_px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_CUSTOM);
		const float q[4] = {
			static_cast<float>(q_body.W()),
			static_cast<float>(q_body.X()),
			static_cast<float>(q_body.Y()),
			static_cast<float>(q_body.Z())
		};
		_px4_rangefinder.update(hrt_absolute_time(), distance, -1, q, 4);
	}
}

void GZBridge::laserScanCallback(const gz::msgs::LaserScan &msg)
{
	static constexpr int SECTOR_SIZE_DEG = 5; // PX4 Collision Prevention uses 5 degree sectors

	double angle_min_deg = msg.angle_min() * 180 / M_PI;
	double angle_step_deg = msg.angle_step() * 180 / M_PI;

	int samples_per_sector = std::round(SECTOR_SIZE_DEG / angle_step_deg);
	int number_of_sectors = msg.ranges_size() / samples_per_sector;

	std::vector<double> ds_array(number_of_sectors, UINT16_MAX);

	// Downsample -- take average of samples per sector
	for (int i = 0; i < number_of_sectors; i++) {

		double sum = 0;

		int samples_used_in_sector = 0;

		for (int j = 0; j < samples_per_sector; j++) {

			double distance = msg.ranges()[i * samples_per_sector + j];

			// inf values mean no object
			if (isinf(distance)) {
				continue;
			}

			sum += distance;
			samples_used_in_sector++;
		}

		// If all samples in a sector are inf then it means the sector is clear
		if (samples_used_in_sector == 0) {
			ds_array[i] = msg.range_max();

		} else {
			ds_array[i] = sum / samples_used_in_sector;
		}
	}

	// Publish to uORB
	obstacle_distance_s report {};

	// Initialize unknown
	for (auto &i : report.distances) {
		i = UINT16_MAX;
	}

	report.timestamp = hrt_absolute_time();
	report.frame = obstacle_distance_s::MAV_FRAME_BODY_FRD;
	report.sensor_type = obstacle_distance_s::MAV_DISTANCE_SENSOR_LASER;
	report.min_distance = static_cast<uint16_t>(msg.range_min() * 100.);
	report.max_distance = static_cast<uint16_t>(msg.range_max() * 100.);
	report.angle_offset = static_cast<float>(angle_min_deg);
	report.increment = static_cast<float>(SECTOR_SIZE_DEG);

	// Map samples in FOV into sectors in ObstacleDistance
	int index = 0;

	// Iterate in reverse because array is FLU and we need FRD
	for (std::vector<double>::reverse_iterator i = ds_array.rbegin(); i != ds_array.rend(); ++i) {

		uint16_t distance_cm = (*i) * 100.;

		if (distance_cm >= report.max_distance) {
			report.distances[index] = report.max_distance + 1;

		} else if (distance_cm < report.min_distance) {
			report.distances[index] = 0;

		} else {
			report.distances[index] = distance_cm;
		}

		index++;
	}

	_obstacle_distance_pub.publish(report);
}

void GZBridge::rotateQuaternion(gz::math::Quaterniond &q_FRD_to_NED, const gz::math::Quaterniond q_FLU_to_ENU)
{
	// FLU (ROS) to FRD (PX4) static rotation
	static const auto q_FLU_to_FRD = gz::math::Quaterniond(0, 1, 0, 0);

	/**
	 * @brief Quaternion for rotation between ENU and NED frames
	 *
	 * NED to ENU: +PI/2 rotation about Z (Down) followed by a +PI rotation around X (old North/new East)
	 * ENU to NED: +PI/2 rotation about Z (Up) followed by a +PI rotation about X (old East/new North)
	 * This rotation is symmetric, so q_ENU_to_NED == q_NED_to_ENU.
	 */
	static const auto q_ENU_to_NED = gz::math::Quaterniond(0, 0.70711, 0.70711, 0);

	// final rotation composition
	q_FRD_to_NED = q_ENU_to_NED * q_FLU_to_ENU * q_FLU_to_FRD.Inverse();
}

std::string GZBridge::buildBaseTopic(std::string sensor_link)
{
	return "/world/" + _world_name + "/model/" + _model_name + "/link/" + sensor_link + "/sensor/";
}

int GZBridge::task_spawn(int argc, char *argv[])
{
	std::string world_name;
	std::string model_name;

	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "w:n:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'w':
			world_name = myoptarg;
			break;

		case 'n':
			model_name = myoptarg;
			break;

		default:
			print_usage();
			return PX4_ERROR;
		}
	}

	PX4_INFO("world: %s, model: %s", world_name.c_str(), model_name.c_str());

	GZBridge *instance = new GZBridge(world_name, model_name);

	if (!instance) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;

	if (instance->init() != PX4_OK) {
		delete instance;
		desc.object.store(nullptr);
		desc.task_id = -1;
		return PX4_ERROR;
	}

	return PX4_OK;
}

int GZBridge::print_status()
{
	PX4_INFO_RAW("ESC outputs:\n");
	_mixing_interface_esc.mixingOutput().printStatus();

	PX4_INFO_RAW("Servo outputs:\n");
	_mixing_interface_servo.mixingOutput().printStatus();

	PX4_INFO_RAW("Wheel outputs:\n");
	_mixing_interface_wheel.mixingOutput().printStatus();

	return 0;
}

int GZBridge::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int GZBridge::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("gz_bridge", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('w', nullptr, nullptr, "World name", true);
	PRINT_MODULE_USAGE_PARAM_STRING('n', nullptr, nullptr, "Model name", false);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int gz_bridge_main(int argc, char *argv[])
{
	return ModuleBase::main(GZBridge::desc, argc, argv);
}
