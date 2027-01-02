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

#pragma once

#include "GZMixingInterfaceESC.hpp"
#include "GZMixingInterfaceServo.hpp"
#include "GZMixingInterfaceWheel.hpp"
#include "GZGimbal.hpp"

#include <mathlib/math/WhiteGaussianNoise.hpp>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <lib/drivers/device/Device.hpp>
#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>
#include <lib/drivers/magnetometer/PX4Magnetometer.hpp>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/drivers/barometer/PX4Barometer.hpp>
#include <lib/failure_injection/FailureInjection.hpp>
#include <lib/geo/geo.h>

#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/obstacle_distance.h>
#include <uORB/topics/wheel_encoders.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_odometry.h>

#include <gz/math.hh>
#include <gz/msgs.hh>
#include <gz/transport/Node.hh>

#include <gz/msgs/imu.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/air_speed.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry_with_covariance.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/scene.pb.h>
// Custom PX4 proto
#include <opticalflow.pb.h>

using namespace time_literals;

class GZBridge : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	GZBridge(const std::string &world, const std::string &model_name);
	~GZBridge() override;

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	int init();

	/** @see ModuleBase::print_status() */
	int print_status() override;

private:
	friend class GZBridgeTestPeer;

	void Run() override;

	bool waitForClock(hrt_abstime timeout) const;
	bool subscribeClock(bool required);
	bool subscribePoseInfo(bool required);
	bool subscribeImu(bool required);
	bool subscribeMag(bool required);
	bool subscribeOdometry(bool required);
	bool subscribeLaserScan(bool required);
	bool subscribeDistanceSensor(bool required);
	bool subscribeAirspeed(bool required);
	bool subscribeAirPressure(bool required);
	bool subscribeNavsat(bool required);
	bool subscribeOpticalFlow(bool required);

	void clockCallback(const gz::msgs::Clock &msg);
	void airspeedCallback(const gz::msgs::AirSpeed &msg);
	void airPressureCallback(const gz::msgs::FluidPressure &msg, uint8_t instance_index);
	void imuCallback(const gz::msgs::IMU &msg, uint8_t instance_index);
	void poseInfoCallback(const gz::msgs::Pose_V &msg);
	void odometryCallback(const gz::msgs::OdometryWithCovariance &msg);
	void navSatCallback(const gz::msgs::NavSat &msg, uint8_t instance_index);
	void laserScantoLidarSensorCallback(const gz::msgs::LaserScan &msg);
	void laserScanCallback(const gz::msgs::LaserScan &msg);
	void opticalFlowCallback(const px4::msgs::OpticalFlow &msg);
	void magnetometerCallback(const gz::msgs::Magnetometer &msg, uint8_t instance_index);

	static void rotateQuaternion(gz::math::Quaterniond &q_FRD_to_NED, const gz::math::Quaterniond q_FLU_to_ENU);
	std::string buildBaseTopic(std::string sensor_link = "base_link");

	void addGpsNoise(double &latitude, double &longitude, double &altitude,
			 float &vel_north, float &vel_east, float &vel_down, uint8_t instance_index);

	uORB::SubscriptionInterval                    _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// simulated sensors using the general-purpose driver wrappers
	static constexpr uint8_t _MAX_GNSS_SENSORS = 2;

	static constexpr uint8_t _MAX_IMU_SENSORS = 3;
	PX4Accelerometer _px4_accel[_MAX_IMU_SENSORS] {
		{1310988}, // 1310988: DRV_IMU_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION
		{1310996}, // 1310996: DRV_IMU_DEVTYPE_SIM, BUS: 2, ADDR: 1, TYPE: SIMULATION
		{1311004}  // 1311004: DRV_IMU_DEVTYPE_SIM, BUS: 3, ADDR: 1, TYPE: SIMULATION
	};

	PX4Gyroscope     _px4_gyro[_MAX_IMU_SENSORS] {
		{1310988}, // 1310988: DRV_IMU_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION
		{1310996}, // 1310996: DRV_IMU_DEVTYPE_SIM, BUS: 2, ADDR: 1, TYPE: SIMULATION
		{1311004}  // 1311004: DRV_IMU_DEVTYPE_SIM, BUS: 3, ADDR: 1, TYPE: SIMULATION
	};

	static constexpr uint8_t _MAX_MAG_SENSORS = 2;
	PX4Magnetometer  _px4_mag[_MAX_MAG_SENSORS] {
		{197388},  // 197388: DRV_MAG_DEVTYPE_MAGSIM, BUS: 1, ADDR: 3, TYPE: SIMULATION
		{197644}   // 197644: DRV_MAG_DEVTYPE_MAGSIM, BUS: 2, ADDR: 3, TYPE: SIMULATION
	};

	PX4Rangefinder   _px4_rangefinder{10092812}; // 10092812: DRV_DIST_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION

	static constexpr uint8_t _MAX_BARO_SENSORS = 2;
	PX4Barometer     _px4_baro[_MAX_BARO_SENSORS] {
		{6620172},  // 6620172: DRV_BARO_DEVTYPE_BAROSIM, BUS: 1, ADDR: 4, TYPE: SIMULATION
		{6620428}   // 6620428: DRV_BARO_DEVTYPE_BAROSIM, BUS: 2, ADDR: 4, TYPE: SIMULATION
	};

	uORB::Publication<differential_pressure_s>    _differential_pressure_pub{ORB_ID(differential_pressure)};
	uORB::Publication<obstacle_distance_s>        _obstacle_distance_pub{ORB_ID(obstacle_distance)};
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_ground_truth_pub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	uORB::Publication<vehicle_attitude_s>         _attitude_ground_truth_pub{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_global_position_s>  _gpos_ground_truth_pub{ORB_ID(vehicle_global_position_groundtruth)};
	uORB::Publication<vehicle_local_position_s>   _lpos_ground_truth_pub{ORB_ID(vehicle_local_position_groundtruth)};
	uORB::PublicationMulti<sensor_gnss_s> 	      _sensor_gnss_pub[_MAX_GNSS_SENSORS] {{ORB_ID(sensor_gnss)}, {ORB_ID(sensor_gnss)}};
	uORB::PublicationMulti<vehicle_odometry_s>    _visual_odometry_pub{ORB_ID(vehicle_visual_odometry)};
	uORB::PublicationMulti<sensor_optical_flow_s> _optical_flow_pub{ORB_ID(sensor_optical_flow)};

	failure_injection::Config _failure_config;
	failure_injection::Stuck<sensor_gnss_s> _gnss_stuck[_MAX_GNSS_SENSORS];
	failure_injection::Stuck<vehicle_odometry_s> _visual_odometry_stuck{};
	failure_injection::AirspeedState _airspeed_failure;

	GZMixingInterfaceESC   _mixing_interface_esc{_node};
	GZMixingInterfaceServo _mixing_interface_servo{_node};
	GZMixingInterfaceWheel _mixing_interface_wheel{_node};

	GZGimbal _gimbal{_node};

	MapProjection _pos_ref{};
	double _alt_ref{};

	matrix::Vector3d _position_prev{};
	matrix::Vector3d _velocity_prev{};
	matrix::Quatf _attitude_prev{};
	hrt_abstime _timestamp_prev{};

	const std::string _world_name;
	const std::string _model_name;
	gz::math::Quaterniond _lidar_link_q{gz::math::Quaterniond::Identity};

	float _temperature{15.0f}; // default temperature in Celsius

	px4::atomic<bool> _realtime_clock_set{false};
	gz::transport::Node _node;

	// GPS noise model
	float _gnss_pos_noise_n[_MAX_GNSS_SENSORS] {0.0f, 0.0f};
	float _gnss_pos_noise_e[_MAX_GNSS_SENSORS] {0.0f, 0.0f};
	float _gnss_pos_noise_d[_MAX_GNSS_SENSORS] {0.0f, 0.0f};
	float _gnss_vel_noise_n[_MAX_GNSS_SENSORS] {0.0f, 0.0f};
	float _gnss_vel_noise_e[_MAX_GNSS_SENSORS] {0.0f, 0.0f};
	float _gnss_vel_noise_d[_MAX_GNSS_SENSORS] {0.0f, 0.0f};

	// Gauss-Markov GNSS error, stepped at the 30 Hz NavSat rate. The position error settles at about 2.2 cm
	// horizontal and 3.3 cm vertical standard deviation with a 0.46 s correlation time, and the velocity error
	// at about 0.02 m/s. It is kept that small so SITL stays repeatable, while eph/epv report a standalone
	// receiver so EKF2 weights GNSS as it would in the field.
	const float _pos_noise_amplitude = 0.8f;
	const float _pos_random_walk = 0.01f;
	const float _pos_markov_time = 0.95f;
	const float _vel_noise_amplitude = 0.05f;
	const float _vel_noise_density = 0.2f;
	const float _vel_markov_time = 0.85f;

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SIM_GPS_USED>) _param_sim_gps_used,
		(ParamInt<px4::params::SIM_GZ_EN_LIDAR>) _param_sim_gz_en_lidar,
		(ParamInt<px4::params::SIM_GZ_EN_FLOW>) _param_sim_gz_en_flow,
		(ParamInt<px4::params::SIM_GZ_EN_ASPD>) _param_sim_gz_en_aspd,
		(ParamInt<px4::params::SIM_GZ_EN_BARO>) _param_sim_gz_en_baro,
		(ParamInt<px4::params::SIM_GZ_EN_ODOM>) _param_sim_gz_en_odom,
		(ParamInt<px4::params::SIM_GZ_EN_GPS>) _param_sim_gz_en_gps,
		(ParamInt<px4::params::SIM_GZ_EN_IMU>) _param_sim_gz_en_imu,
		(ParamInt<px4::params::SIM_GZ_EN_MAG>) _param_sim_gz_en_mag
	)
};
