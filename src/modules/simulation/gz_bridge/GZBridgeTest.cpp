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

#include <gtest/gtest.h>

#include "GZBridge.hpp"

#include <mathlib/mathlib.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/failure_injection.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/vehicle_odometry.h>

class GZBridgeTestPeer
{
public:
	static void poseInfoCallback(GZBridge &bridge, const gz::msgs::Pose_V &message)
	{
		bridge.poseInfoCallback(message);
	}

	static void navSatCallback(GZBridge &bridge, const gz::msgs::NavSat &message)
	{
		bridge.navSatCallback(message, 0);
	}

	static void odometryCallback(GZBridge &bridge, const gz::msgs::OdometryWithCovariance &message)
	{
		bridge.odometryCallback(message);
	}

	static void airspeedCallback(GZBridge &bridge, const gz::msgs::AirSpeed &message)
	{
		bridge.airspeedCallback(message);
	}
};

namespace
{

gz::msgs::Pose_V modelPose(const gz::math::Quaterniond &orientation, uint64_t timestamp_us)
{
	gz::msgs::Pose_V message;
	message.mutable_header()->mutable_stamp()->set_sec(timestamp_us / 1000000);
	message.mutable_header()->mutable_stamp()->set_nsec((timestamp_us % 1000000) * 1000);
	gz::msgs::Pose *pose = message.add_pose();
	pose->set_name("x500");
	pose->mutable_orientation()->set_w(orientation.W());
	pose->mutable_orientation()->set_x(orientation.X());
	pose->mutable_orientation()->set_y(orientation.Y());
	pose->mutable_orientation()->set_z(orientation.Z());
	return message;
}

gz::msgs::NavSat navSat(double latitude_deg, double longitude_deg)
{
	gz::msgs::NavSat message;
	message.set_latitude_deg(latitude_deg);
	message.set_longitude_deg(longitude_deg);
	message.set_altitude(500.0);
	message.set_velocity_north(1.0);
	message.set_velocity_east(2.0);
	message.set_velocity_up(0.5);
	return message;
}

gz::msgs::OdometryWithCovariance odometry(double east, double north, double up)
{
	gz::msgs::OdometryWithCovariance message;
	gz::msgs::Pose *pose = message.mutable_pose_with_covariance()->mutable_pose();
	pose->mutable_position()->set_x(east);
	pose->mutable_position()->set_y(north);
	pose->mutable_position()->set_z(up);
	pose->mutable_orientation()->set_w(1.0);
	message.mutable_twist_with_covariance()->mutable_twist()->mutable_linear()->set_x(1.0);

	for (int i = 0; i < 36; i++) {
		message.mutable_pose_with_covariance()->mutable_covariance()->add_data(0.01);
		message.mutable_twist_with_covariance()->mutable_covariance()->add_data(0.01);
	}

	return message;
}

gz::msgs::AirSpeed airSpeed(double diff_pressure)
{
	gz::msgs::AirSpeed message;
	message.set_diff_pressure(diff_pressure);
	message.set_temperature(288.15);
	return message;
}

failure_injection_s sensorFailure(uint8_t unit, uint8_t failure_type)
{
	failure_injection_s config{};
	config.timestamp = hrt_absolute_time();

	if (failure_type != failure_injection_s::FAILURE_TYPE_OK) {
		config.count = 1;
		config.unit[0] = unit;
		config.instance_mask[0] = 1;
		config.failure_type[0] = failure_type;
	}

	return config;
}

failure_injection_s gpsFailure(uint8_t failure_type)
{
	return sensorFailure(failure_injection_s::FAILURE_UNIT_SENSOR_GPS, failure_type);
}

failure_injection_s vioFailure(uint8_t failure_type)
{
	return sensorFailure(failure_injection_s::FAILURE_UNIT_SENSOR_VIO, failure_type);
}

failure_injection_s airspeedFailure(uint8_t failure_type)
{
	return sensorFailure(failure_injection_s::FAILURE_UNIT_SENSOR_AIRSPEED, failure_type);
}

} // namespace

TEST(GZBridge, GroundTruthAngularVelocityAcrossHeadingWrap)
{
	GZBridge bridge{"default", "x500"};
	uORB::Subscription angular_velocity_sub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	vehicle_angular_velocity_s angular_velocity{};
	angular_velocity_sub.copy(&angular_velocity);

	// Gazebo ENU angles of -89 and -91 degrees correspond to NED headings of +179 and -179 degrees.
	GZBridgeTestPeer::poseInfoCallback(bridge, modelPose(gz::math::Quaterniond{0., 0., math::radians(-89.)}, 1_s));
	EXPECT_FALSE(angular_velocity_sub.updated());

	GZBridgeTestPeer::poseInfoCallback(bridge, modelPose(gz::math::Quaterniond{0., 0., math::radians(-91.)}, 1_s + 20_ms));
	ASSERT_TRUE(angular_velocity_sub.update(&angular_velocity));
	EXPECT_EQ(angular_velocity.timestamp_sample, 1_s + 20_ms);
	EXPECT_NEAR(angular_velocity.xyz[0], 0.f, 1e-4f);
	EXPECT_NEAR(angular_velocity.xyz[1], 0.f, 1e-4f);
	EXPECT_NEAR(angular_velocity.xyz[2], math::radians(2.f) / .02f, 1e-4f);
}

TEST(GZBridge, GroundTruthAngularVelocityInBodyFrame)
{
	GZBridge bridge{"default", "x500"};
	uORB::Subscription angular_velocity_sub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	const gz::math::Quaterniond initial_orientation{0.4, 0.6, 0.8};
	const gz::math::Vector3d angular_velocity_flu{0.1, 0.15, -0.2};
	const gz::math::Quaterniond rotation{angular_velocity_flu.Normalized(), angular_velocity_flu.Length() * 0.02};
	const gz::math::Quaterniond final_orientation = initial_orientation * rotation;

	GZBridgeTestPeer::poseInfoCallback(bridge, modelPose(initial_orientation, 1_s));

	// Either quaternion sign represents the same final orientation.
	const gz::math::Quaterniond final_orientation_negated{-final_orientation.W(), -final_orientation.X(),
			-final_orientation.Y(), -final_orientation.Z()};
	GZBridgeTestPeer::poseInfoCallback(bridge, modelPose(final_orientation_negated, 1_s + 20_ms));

	vehicle_angular_velocity_s angular_velocity{};
	ASSERT_TRUE(angular_velocity_sub.update(&angular_velocity));
	EXPECT_NEAR(angular_velocity.xyz[0], 0.1f, 1e-4f);
	EXPECT_NEAR(angular_velocity.xyz[1], -0.15f, 1e-4f);
	EXPECT_NEAR(angular_velocity.xyz[2], 0.2f, 1e-4f);
}

TEST(GZBridge, AppliesGpsFailureInjectionAtNavSatPublication)
{
	GZBridge bridge{"default", "x500"};
	uORB::Publication<failure_injection_s> failure_pub{ORB_ID(failure_injection)};
	uORB::Subscription sensor_gnss_sub{ORB_ID(sensor_gnss)};

	// Initialize the map reference.
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.397742, 8.545594));
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.397742, 8.545594));

	sensor_gnss_s baseline{};
	ASSERT_TRUE(sensor_gnss_sub.update(&baseline));
	ASSERT_EQ(baseline.fix_type, sensor_gnss_s::FIX_TYPE_3D);

	ASSERT_TRUE(failure_pub.publish(gpsFailure(failure_injection_s::FAILURE_TYPE_STUCK)));
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.407742, 8.555594));

	sensor_gnss_s stuck{};
	ASSERT_TRUE(sensor_gnss_sub.update(&stuck));
	EXPECT_DOUBLE_EQ(stuck.latitude, baseline.latitude);
	EXPECT_DOUBLE_EQ(stuck.longitude, baseline.longitude);

	ASSERT_TRUE(failure_pub.publish(gpsFailure(failure_injection_s::FAILURE_TYPE_WRONG)));
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.407742, 8.555594));

	sensor_gnss_s wrong{};
	ASSERT_TRUE(sensor_gnss_sub.update(&wrong));
	EXPECT_EQ(wrong.fix_type, sensor_gnss_s::FIX_TYPE_2D);

	ASSERT_TRUE(failure_pub.publish(gpsFailure(failure_injection_s::FAILURE_TYPE_OFF)));
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.407742, 8.555594));
	EXPECT_FALSE(sensor_gnss_sub.updated());

	ASSERT_TRUE(failure_pub.publish(gpsFailure(failure_injection_s::FAILURE_TYPE_OK)));
	GZBridgeTestPeer::navSatCallback(bridge, navSat(47.407742, 8.555594));

	sensor_gnss_s recovered{};
	ASSERT_TRUE(sensor_gnss_sub.update(&recovered));
	EXPECT_EQ(recovered.fix_type, sensor_gnss_s::FIX_TYPE_3D);
	EXPECT_NE(recovered.latitude, baseline.latitude);
	EXPECT_NE(recovered.longitude, baseline.longitude);
}

TEST(GZBridge, OdometryKeepsBodyVelocityVarianceOnEachAxis)
{
	GZBridge bridge{"default", "x500"};
	uORB::Subscription odometry_sub{ORB_ID(vehicle_visual_odometry)};
	vehicle_odometry_s report{};
	odometry_sub.copy(&report);

	auto message = odometry(1.0, 2.0, 3.0);
	auto *pose_covariance = message.mutable_pose_with_covariance()->mutable_covariance();
	pose_covariance->set_data(0, 0.16);
	pose_covariance->set_data(7, 0.36);
	auto *twist = message.mutable_twist_with_covariance();
	twist->mutable_twist()->mutable_linear()->set_y(2.0);
	twist->mutable_twist()->mutable_linear()->set_z(3.0);
	twist->mutable_covariance()->set_data(0, 0.04);
	twist->mutable_covariance()->set_data(7, 0.25);
	twist->mutable_covariance()->set_data(14, 0.09);

	GZBridgeTestPeer::odometryCallback(bridge, message);
	ASSERT_TRUE(odometry_sub.update(&report));

	// World ENU to NED swaps X and Y. Body FLU to FRD does not.
	EXPECT_FLOAT_EQ(report.position_variance[0], 0.36f);
	EXPECT_FLOAT_EQ(report.position_variance[1], 0.16f);
	EXPECT_EQ(report.velocity_frame, vehicle_odometry_s::VELOCITY_FRAME_BODY_FRD);
	EXPECT_FLOAT_EQ(report.velocity[0], 1.f);
	EXPECT_FLOAT_EQ(report.velocity[1], -2.f);
	EXPECT_FLOAT_EQ(report.velocity[2], -3.f);
	EXPECT_FLOAT_EQ(report.velocity_variance[0], 0.04f);
	EXPECT_FLOAT_EQ(report.velocity_variance[1], 0.25f);
	EXPECT_FLOAT_EQ(report.velocity_variance[2], 0.09f);
}

TEST(GZBridge, AppliesVioFailureInjectionAtOdometryPublication)
{
	GZBridge bridge{"default", "x500"};
	uORB::Publication<failure_injection_s> failure_pub{ORB_ID(failure_injection)};
	uORB::Subscription visual_odometry_sub{ORB_ID(vehicle_visual_odometry)};

	// gz odometry is ENU; the bridge publishes NED (north, east, down).
	GZBridgeTestPeer::odometryCallback(bridge, odometry(1.0, 2.0, 3.0));

	vehicle_odometry_s baseline{};
	ASSERT_TRUE(visual_odometry_sub.update(&baseline));
	ASSERT_FLOAT_EQ(baseline.position[0], 2.f);
	ASSERT_FLOAT_EQ(baseline.position[1], 1.f);
	ASSERT_FLOAT_EQ(baseline.position[2], -3.f);

	ASSERT_TRUE(failure_pub.publish(vioFailure(failure_injection_s::FAILURE_TYPE_STUCK)));
	GZBridgeTestPeer::odometryCallback(bridge, odometry(11.0, 12.0, 13.0));

	// Stuck keeps publishing, with fresh timestamps, the last good sample.
	vehicle_odometry_s stuck{};
	ASSERT_TRUE(visual_odometry_sub.update(&stuck));
	EXPECT_FLOAT_EQ(stuck.position[0], baseline.position[0]);
	EXPECT_FLOAT_EQ(stuck.position[1], baseline.position[1]);
	EXPECT_FLOAT_EQ(stuck.position[2], baseline.position[2]);
	EXPECT_GE(stuck.timestamp_sample, baseline.timestamp_sample);

	ASSERT_TRUE(failure_pub.publish(vioFailure(failure_injection_s::FAILURE_TYPE_OFF)));
	GZBridgeTestPeer::odometryCallback(bridge, odometry(11.0, 12.0, 13.0));
	EXPECT_FALSE(visual_odometry_sub.updated());

	// A GPS failure must not affect visual odometry.
	ASSERT_TRUE(failure_pub.publish(gpsFailure(failure_injection_s::FAILURE_TYPE_OFF)));
	GZBridgeTestPeer::odometryCallback(bridge, odometry(11.0, 12.0, 13.0));

	vehicle_odometry_s unaffected{};
	ASSERT_TRUE(visual_odometry_sub.update(&unaffected));
	EXPECT_FLOAT_EQ(unaffected.position[0], 12.f);

	ASSERT_TRUE(failure_pub.publish(vioFailure(failure_injection_s::FAILURE_TYPE_OK)));
	GZBridgeTestPeer::odometryCallback(bridge, odometry(21.0, 22.0, 23.0));

	vehicle_odometry_s recovered{};
	ASSERT_TRUE(visual_odometry_sub.update(&recovered));
	EXPECT_FLOAT_EQ(recovered.position[0], 22.f);
	EXPECT_FLOAT_EQ(recovered.position[1], 21.f);
	EXPECT_FLOAT_EQ(recovered.position[2], -23.f);
}

TEST(GZBridge, AppliesAirspeedFailureInjectionAtAirspeedPublication)
{
	GZBridge bridge{"default", "x500"};
	uORB::Publication<failure_injection_s> failure_pub{ORB_ID(failure_injection)};
	uORB::Subscription differential_pressure_sub{ORB_ID(differential_pressure)};

	GZBridgeTestPeer::airspeedCallback(bridge, airSpeed(100.0));

	differential_pressure_s baseline{};
	ASSERT_TRUE(differential_pressure_sub.update(&baseline));
	EXPECT_FLOAT_EQ(baseline.differential_pressure_pa, 100.f);

	ASSERT_TRUE(failure_pub.publish(airspeedFailure(failure_injection_s::FAILURE_TYPE_STUCK)));
	GZBridgeTestPeer::airspeedCallback(bridge, airSpeed(200.0));

	differential_pressure_s stuck{};
	ASSERT_TRUE(differential_pressure_sub.update(&stuck));
	EXPECT_FLOAT_EQ(stuck.differential_pressure_pa, baseline.differential_pressure_pa);

	// Wrong starts the pitot blockage ramp, so the first sample is still unscaled
	// (the ramp itself is covered by the process_airspeed() tests).
	ASSERT_TRUE(failure_pub.publish(airspeedFailure(failure_injection_s::FAILURE_TYPE_WRONG)));
	GZBridgeTestPeer::airspeedCallback(bridge, airSpeed(200.0));

	differential_pressure_s wrong{};
	ASSERT_TRUE(differential_pressure_sub.update(&wrong));
	EXPECT_FLOAT_EQ(wrong.differential_pressure_pa, 200.f);

	ASSERT_TRUE(failure_pub.publish(airspeedFailure(failure_injection_s::FAILURE_TYPE_OFF)));
	GZBridgeTestPeer::airspeedCallback(bridge, airSpeed(200.0));
	EXPECT_FALSE(differential_pressure_sub.updated());

	ASSERT_TRUE(failure_pub.publish(airspeedFailure(failure_injection_s::FAILURE_TYPE_OK)));
	GZBridgeTestPeer::airspeedCallback(bridge, airSpeed(200.0));

	differential_pressure_s recovered{};
	ASSERT_TRUE(differential_pressure_sub.update(&recovered));
	EXPECT_FLOAT_EQ(recovered.differential_pressure_pa, 200.f);
}
