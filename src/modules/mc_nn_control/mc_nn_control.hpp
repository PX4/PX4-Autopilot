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

/**
 * @file mc_nn_control.h
 * Multicopter Neural Network Control module, from position setpoints to control allocator.
 *
 * @author Sindre Meyer Hegre <sindre.hegre@gmail.com>
 * @author Welf Rehberg <welf.rehberg@ntnu.no>
 */
#pragma once

#include <perf/perf_counter.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <matrix/matrix/math.hpp>

#include <tflite_micro/tensorflow/lite/micro/micro_mutable_op_resolver.h>
#include <tflite_micro/tensorflow/lite/micro/micro_interpreter.h>
#include <tflite_micro/tensorflow/lite/schema/schema_generated.h>

// Include model
#include "control_net.hpp"
#include "actions_rescale.hpp"
#include "nn_control_checks.hpp"
#include "nn_control_model.hpp"

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>

// Subscriptions
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/arming_check_request.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/manual_control_setpoint.h>

// Publications
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/neural_control.h>
#include <uORB/topics/register_ext_component_request.h>
#include <uORB/topics/unregister_ext_component.h>
#include <uORB/topics/setpoint_config.h>
#include <uORB/topics/arming_check_reply.h>

using namespace time_literals; // For the 1_s in the subscription interval
class MulticopterNeuralNetworkControl : public ModuleBase, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	friend class NnControlStartupTestPeer;


	static Descriptor desc;

	MulticopterNeuralNetworkControl();
	~MulticopterNeuralNetworkControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase */
	int print_status() override;

	bool init();

private:
	void Run() override;

	// Functions
	void PopulateInputTensor();
	void PublishOutput(float *command_actions);
	void RescaleActions();
	int InitializeNetwork();
	void UpdateMotorLimits();
	void CheckObservations();
	void HoldLastCommand();
	void ReportInvalidLimits();
	void ReportActionRange();
	int32_t GetTime();
	void RegisterNeuralFlightMode();
	void UnregisterNeuralFlightMode(int8 arming_check_id, int8 mode_id);
	void ConfigureNeuralFlightMode(int8 mode_id);
	void ReplyToArmingCheck(int8 request_id);
	void CheckModeRegistration();
	void generate_trajectory_setpoint(float dt);
	void reset_trajectory_setpoint(vehicle_local_position_s &_position);
	void check_setpoint_validity(vehicle_local_position_s &_position);

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _register_ext_component_reply_sub{ORB_ID(register_ext_component_reply)};
	uORB::Subscription _arming_check_request_sub{ORB_ID(arming_check_request)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::SubscriptionCallbackWorkItem _angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};

	// Publications
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<neural_control_s> _neural_control_pub{ORB_ID(neural_control)};
	uORB::Publication<register_ext_component_request_s> _register_ext_component_request_pub{ORB_ID(register_ext_component_request)};
	uORB::Publication<unregister_ext_component_s> _unregister_ext_component_pub{ORB_ID(unregister_ext_component)};
	uORB::Publication<setpoint_config_s> _setpoint_config_pub{ORB_ID(setpoint_config)};
	uORB::Publication<arming_check_reply_s> _arming_check_reply_pub{ORB_ID(arming_check_reply)};

	// Variables
	bool _use_neural{false};
	bool _sent_mode_registration{false};

	// Motor limits the mapping runs with. Only a set that passed validation is
	// copied here, so a bad parameter write cannot reach the motors. _motor_limits_valid
	// follows the current parameters and gates the arming check, _mapping_valid says a
	// set has been copied and gates the controller.
	bool _motor_limits_valid{false};
	bool _mapping_valid{false};

	// Why the network is not being run on the current observations, checked every
	// cycle so the arming check reply always describes the current state
	nn_control::ObservationFault _observation_fault{nn_control::ObservationFault::PositionInvalid};
	// The first fault of an outage, reported once. Everything goes stale together when
	// a sensor stops, so the later faults of the same outage are not reported.
	nn_control::ObservationFault _reported_observation_fault{nn_control::ObservationFault::None};

	// A network that produced a non finite output is not trusted again until the
	// mode is left
	bool _output_fault{false};

	// The last command sent in this session of the mode, repeated while the
	// commander leaves the mode after a fault. Cleared whenever the mode is not active.
	float _last_command[4] {};
	bool _have_last_command{false};
	hrt_abstime _last_invalid_limits_report{0};
	float _mapping_thrust_coeff{0.f};
	float _mapping_min_rpm{0.f};
	float _mapping_max_rpm{0.f};
	perf_counter_t _loop_perf; /**< loop duration performance counter */
	hrt_abstime _last_run{0};
	uint8 _mode_request_id{231}; //Random value
	int8 _arming_check_id{-1};
	int8 _mode_id{-1};
	tflite::MicroInterpreter *_interpreter{nullptr};
	TfLiteTensor *_input_tensor{nullptr};
	TfLiteTensor *_output_tensor{nullptr};
	float _input_data[15];
	trajectory_setpoint_s _trajectory_setpoint{};
	vehicle_angular_velocity_s _angular_velocity{};
	vehicle_local_position_s _position{};
	uint8_t _xy_reset_counter{0};
	uint8_t _z_reset_counter{0};
	bool _position_reset_counters_initialized{false};
	vehicle_attitude_s _attitude{};
	manual_control_setpoint_s _manual_control_setpoint{};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::MC_NN_MAX_RPM>) _param_mc_nn_max_rpm,
		(ParamInt<px4::params::MC_NN_MIN_RPM>) _param_mc_nn_min_rpm,
		(ParamFloat<px4::params::MC_NN_THRST_COEF>) _param_mc_nn_thrst_coef,
		(ParamBool<px4::params::MC_NN_MANL_CTRL>) _param_mc_nn_manl_ctrl
	)
};
