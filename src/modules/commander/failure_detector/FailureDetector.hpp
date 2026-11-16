/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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
* @file FailureDetector.hpp
* Base class for failure detection logic based on vehicle states
* for failsafe triggering.
*
* @author Mathieu Bresciani 	<brescianimathieu@gmail.com>
*
*/

#pragma once

#include <lib/failure_injection/FailureInjection.hpp>

#include <drivers/drv_hrt.h>
#include <lib/hysteresis/hysteresis.h>
#include <lib/mathlib/mathlib.h>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/module_params.h>

// subscriptions
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/failure_detector_status.h>
#include <uORB/topics/pwm_input.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_imu_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vtol_vehicle_status.h>

using namespace time_literals;

union failure_detector_status_u {
	struct {
		uint16_t tilt : 1;
		uint16_t alt : 1;
		uint16_t rate : 1;
		uint16_t ext : 1;
		uint16_t battery : 1;
		uint16_t imbalanced_prop : 1;
	} flags;
	uint16_t value {0};
};

using uORB::SubscriptionData;

class FailureDetector : public ModuleParams
{
public:
	FailureDetector(ModuleParams *parent);
	~FailureDetector() = default;

	bool update(const vehicle_status_s &vehicle_status, const vehicle_control_mode_s &vehicle_control_mode);
	const failure_detector_status_u &getStatus() const { return _failure_detector_status; }

	void publishStatus(bool esc_arm_status, uint16_t motor_failure_mask);

private:
	void updateAttitudeStatus(const vehicle_status_s &vehicle_status);
	void updateAltitudeStatus(const vehicle_status_s &vehicle_status,
				  const vehicle_control_mode_s &vehicle_control_mode);
	void updateRateTrackingStatus(const vehicle_status_s &vehicle_status);
	void updateExternalAtsStatus();
	void updateImbalancedPropStatus();

	failure_detector_status_u _failure_detector_status{};

	systemlib::Hysteresis _tilt_failure_hysteresis{false};
	bool checkVtolSkippedBackTransition(hrt_abstime now);
	uint8_t _vtol_state_prev{vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED};
	hrt_abstime _vtol_skipped_back_transition_timestamp{0}; // last switch to multicopter without back-transition, e.g. quad-chute
	systemlib::Hysteresis _alt_loss_hysteresis{false};
	systemlib::Hysteresis _rate_failure_hysteresis{false};
	float _rate_tracking_error{0.f}; // [rad/s]
	systemlib::Hysteresis _ext_ats_failure_hysteresis{false};

	float _alt_loss_ref_z{NAN}; // ratcheting NED-z reference for altitude loss detection
	uint8_t _alt_loss_z_reset_counter{0}; // tracks EKF z resets to avoid false altitude loss triggers
	hrt_abstime _alt_loss_timestamp_prev{0}; // used to integrate the commanded vertical velocity
	static constexpr hrt_abstime kAltLossSetpointTimeout{500_ms}; // commanded descent is ignored when older
	static constexpr float kAltLossDescentRateMargin{2.f}; // [m/s] tolerated descent faster than commanded

	static constexpr hrt_abstime kRateSetpointTimeout{100_ms}; // rate tracking is not checked against an older setpoint

	static constexpr hrt_abstime _imbalanced_prop_lpf_time_constant{5_s};
	AlphaFilter<float> _imbalanced_prop_lpf{};
	uint32_t _selected_accel_device_id{0};
	hrt_abstime _imu_status_timestamp_prev{0};


	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_local_position_setpoint_sub{ORB_ID(vehicle_local_position_setpoint)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _pwm_input_sub{ORB_ID(pwm_input)};
	uORB::Subscription _sensor_selection_sub{ORB_ID(sensor_selection)};
	uORB::Subscription _vehicle_imu_status_sub{ORB_ID(vehicle_imu_status)};
	uORB::Subscription _vtol_vehicle_status_sub{ORB_ID(vtol_vehicle_status)};

	uORB::Publication<failure_detector_status_s> _failure_detector_status_pub{ORB_ID(failure_detector_status)};

	failure_injection::Config _failure_injection_config;
	failure_injection::MotorFailureMasks _injected_motor_masks{};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::FD_TILT_ERROR>) _param_fd_tilt_error,
		(ParamFloat<px4::params::FD_TILT_ERROR_T>) _param_fd_tilt_error_t,
		(ParamBool<px4::params::FD_EXT_ATS_EN>) _param_fd_ext_ats_en,
		(ParamInt<px4::params::FD_EXT_ATS_TRIG>) _param_fd_ext_ats_trig,
		(ParamInt<px4::params::FD_IMB_PROP_THR>) _param_fd_imb_prop_thr,
		(ParamFloat<px4::params::FD_ALT_LOSS>) _param_fd_alt_loss,
		(ParamFloat<px4::params::FD_ALT_LOSS_T>) _param_fd_alt_loss_t,
		(ParamFloat<px4::params::FD_RATE_ERR>) _param_fd_rate_err,
		(ParamFloat<px4::params::FD_RATE_ERR_T>) _param_fd_rate_err_t
	)
};
