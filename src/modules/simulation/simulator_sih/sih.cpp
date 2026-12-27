/****************************************************************************
 *
 *   Copyright (c) 2019-2026 PX4 Development Team. All rights reserved.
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
 * @file sih.cpp
 * Simulator in Hardware
 *
 * @author Romain Chiappinelli      <romain.chiap@gmail.com>
 *
 * Coriolis g Corporation - January 2019
 */

#include "aero.hpp"
#include "sih.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>

#include <drivers/drv_pwm_output.h>         // to get PWM flags
#include <drivers/drv_sensor.h>             // to get the simulated sensor device types
#include <lib/drivers/device/Device.hpp>

using namespace math;
using namespace matrix;
using namespace time_literals;

ModuleBase::Descriptor Sih::desc{task_spawn, custom_command, print_usage};

#if defined(__PX4_POSIX)
// Poses for the orient command, named after the face pointing down as the calibration names them
static constexpr struct {
	const char *name;
	float roll;
	float pitch;
} orient_sides[] = {
	{"down", 0.f, 0.f},
	{"up", M_PI_F, 0.f},
	{"front", 0.f, -M_PI_F / 2.f},
	{"back", 0.f, M_PI_F / 2.f},
	{"left", -M_PI_F / 2.f, 0.f},
	{"right", M_PI_F / 2.f, 0.f},
};

static constexpr float ORIENT_RATE_MAX = M_PI_F;	// [rad/s] turn rate between poses
static constexpr float ORIENT_YAW_RATE = 1.5f;		// [rad/s] rotation about the vertical
static constexpr float ORIENT_WOBBLE = 0.4f;		// [rad] tilt swing while rotating, so the accel never reads still
static constexpr float ORIENT_WOBBLE_FREQ = 0.5f;	// [Hz]
static constexpr hrt_abstime ORIENT_ALL_HOLD = 10_s;	// still on each side for the accel calibration,
static constexpr hrt_abstime ORIENT_ALL_ROTATE = 10_s;	// then rotating for the mag calibration
#endif // __PX4_POSIX

Sih::Sih() :
	ModuleParams(nullptr)
{
	srand(1234); // initialize the random seed once before calling generate_wgn()

	device::Device::DeviceId device_id{};
	device_id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
	device_id.devid_s.bus = 0;
	device_id.devid_s.address = 0;
	device_id.devid_s.devtype = DRV_FLOW_DEVTYPE_SIM;
	_optical_flow_device_id = device_id.devid;
}

Sih::~Sih()
{
	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);

	for (uint8_t i = 0; i < SihImu::MAX_INSTANCES; i++) {
		delete _imu[i];
	}

	delete _terrain; // free the DEM
	_terrain = nullptr;
}

void Sih::run()
{
	// construct only the configured IMUs: each advertises on construction, and sensors starts a pipeline per advertised IMU
	const int32_t imu_count = constrain(_param_sih_imu_count.get(), static_cast<int32_t>(1),
					    static_cast<int32_t>(SihImu::MAX_INSTANCES));

	for (int32_t i = 0; i < imu_count; i++) {
		_imu[i] = new SihImu(static_cast<uint8_t>(i), T1_C);

		if (_imu[i] == nullptr) {
			PX4_ERR("IMU %" PRId32 " allocation failed", i + 1);
			break;
		}

		_imu_count++;
	}

	// the vehicle type is needed by parameters_updated() to place the vehicle on the terrain
	_vehicle = static_cast<VehicleType>(constrain(_param_sih_vehicle_type.get(),
					    static_cast<int32_t>(VehicleType::First),
					    static_cast<int32_t>(VehicleType::Last)));

	parameters_updated();

	if (_param_sih_of_en.get()) {
		// Advertise before the simulated clock starts running: the sensors module brings up its
		// optical flow pipeline when the topic first appears, and it only looks for it while
		// updating its parameters. Advertising here makes it visible for the startup scan even
		// though the first sample is only published once the control pipeline is alive.
		_optical_flow_pub.advertise();
	}

	const hrt_abstime task_start = hrt_absolute_time();
	_last_run = task_start;
	_airspeed_time = task_start;
	_dist_snsr_time = task_start;
	_optical_flow_time = task_start;
	_ranging_beacon_time = task_start;

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	lockstep_loop();
#else
	realtime_loop();
#endif
	exit_and_cleanup(desc);
}

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
// Host time in microseconds. Monotonic, so that pacing does not follow changes to the wall clock.
static uint64_t micros()
{
	struct timespec ts;
	system_clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * ((uint64_t)1000000) + ts.tv_nsec / 1000;
}

void Sih::lockstep_loop()
{
	int rate = math::min(_param_imu_gyro_ratemax.get(), _param_imu_integ_rate.get());

	// default to 400Hz (2500 us interval)
	if (rate <= 0) {
		rate = 400;
	}

	// 200 - 2000 Hz
	int sim_interval_us = math::constrain(int(roundf(1e6f / rate)), 500, 5000);

	if (px4_lockstep_has_program()) {
		int component = 0;

		while (!should_exit()) {
			// At multiples of the interval, so that the steps of the program and those of SIH meet
			component = px4_lockstep_sleep_until((hrt_absolute_time() / sim_interval_us + 1) * sim_interval_us, component);
			perf_count(_loop_interval_perf);
			perf_begin(_loop_perf);
			sensor_step();
			perf_end(_loop_perf);
		}

		px4_lockstep_unregister_component(component);
		return;
	}

	float speed_factor = 1.f;
	const char *speedup = getenv("PX4_SIM_SPEED_FACTOR");

	if (speedup) {
		speed_factor = atof(speedup);
	}

	int rt_interval_us = int(roundf(sim_interval_us / speed_factor));

	PX4_INFO("Simulation loop with %d Hz (%d us sim time interval)", rate, sim_interval_us);
	PX4_INFO("Simulation with %.1fx speedup. Loop with (%d us wall time interval)", (double)speed_factor, rt_interval_us);
	uint64_t pre_compute_wall_time_us;
	uint64_t next_step_wall_time_us = micros();
	uint64_t report_wall_time_us = 0;
	uint64_t report_simulation_time_us = 0;

	while (!should_exit()) {
		pre_compute_wall_time_us = micros();
		perf_count(_loop_interval_perf);

		_current_simulation_time_us += sim_interval_us;
		struct timespec ts;
		abstime_to_ts(&ts, _current_simulation_time_us);
		px4_clock_settime(CLOCK_MONOTONIC, &ts);

		perf_begin(_loop_perf);
		sensor_step();
		perf_end(_loop_perf);

		// Only do lock-step once we received the first actuator output
		int step_wall_interval_us = sim_interval_us; // real time until then

		if (_last_actuator_output_time <= 0) {
			PX4_DEBUG("SIH starting up - no lockstep yet");

		} else {
			px4_lockstep_wait_for_components();

			// Wait for the control pipeline to produce new actuator outputs.
			// Without this, under CPU load the controllers may not run between
			// SIH iterations, causing stale actuator data and sluggish response.
			uint64_t wait_start_us = micros();
			constexpr uint64_t actuator_wait_timeout_us = 10'000'000; // 10s wall time

			while (!_actuator_out_sub.updated() && !should_exit()) {
				if (micros() > wait_start_us + actuator_wait_timeout_us) {
					PX4_WARN("SIH lockstep: timed out waiting for actuator_outputs_sim");
					break;
				}

				usleep(100);
			}

			step_wall_interval_us = rt_interval_us;
		}

		// Simulated time over wall time across an interval, so that it includes what the sleeps really took.
		constexpr uint64_t report_interval_us = 500'000;

		if (pre_compute_wall_time_us >= report_wall_time_us + report_interval_us) {
			if (report_wall_time_us != 0) {
				_achieved_speedup = (float)(_current_simulation_time_us - report_simulation_time_us)
						    / (float)(pre_compute_wall_time_us - report_wall_time_us);
			}

			report_wall_time_us = pre_compute_wall_time_us;
			report_simulation_time_us = _current_simulation_time_us;
		}

		// Sleep until an absolute time rather than for the rest of this step. usleep() returns late by some
		// tens of microseconds. A relative sleep loses that time on every step, more than 10% of it at 10x
		// (400 us per step). With a deadline the next step's sleep is shorter by whatever this one overslept.
		// A stall of more than 10 ms is not made up: the deadline restarts from now, so that the stall is not
		// followed by a burst of steps.
		constexpr uint64_t max_catch_up_us = 10'000;
		next_step_wall_time_us += step_wall_interval_us;
		const uint64_t current_wall_time_us = micros();

		if (current_wall_time_us > next_step_wall_time_us + max_catch_up_us) {
			next_step_wall_time_us = current_wall_time_us;

		} else if (next_step_wall_time_us > current_wall_time_us) {
			usleep(next_step_wall_time_us - current_wall_time_us);
		}
	}
}
#endif

static void timer_callback(void *sem)
{
	px4_sem_post((px4_sem_t *)sem);
}

void Sih::realtime_loop()
{
	int rate = _param_imu_gyro_ratemax.get();

	// default to 250 Hz (4000 us interval)
	if (rate <= 0) {
		rate = 250;
	}

	// 200 - 2000 Hz
	int interval_us = math::constrain(int(roundf(1e6f / rate)), 500, 5000);

	px4_sem_init(&_data_semaphore, 0, 0);
	hrt_call_every(&_timer_call, interval_us, interval_us, timer_callback, &_data_semaphore);

	while (!should_exit()) {
		px4_sem_wait(&_data_semaphore);     // periodic real time wakeup
		perf_begin(_loop_perf);
		sensor_step();
		perf_end(_loop_perf);
	}

	hrt_cancel(&_timer_call);
	px4_sem_destroy(&_data_semaphore);
}

void Sih::updateFailureConfig()
{
	_failure_config.update();

	_airspeed_blocked = (_failure_config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_AIRSPEED, 1)
			     == failure_injection::Mode::Off);
	_distance_sensor_blocked = (_failure_config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_DISTANCE_SENSOR, 1)
				    == failure_injection::Mode::Off);
	_optical_flow_blocked = (_failure_config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_OPTICAL_FLOW, 1)
				 == failure_injection::Mode::Off);
	// accel and gyro failures are applied per IMU by PX4Accelerometer and PX4Gyroscope

	_stuck_motor_mask = 0;

	for (int i = 0; i < NUM_ACTUATORS_MAX; i++) {
		if (_failure_config.mode(failure_injection_s::FAILURE_UNIT_SYSTEM_MOTOR, i + 1) == failure_injection::Mode::Stuck) {
			_stuck_motor_mask |= 1u << i;
		}
	}
}

void Sih::sensor_step()
{
	// check for parameter updates
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);

		// update parameters from storage
		updateParams();
		parameters_updated();
	}

	updateFailureConfig();

	perf_begin(_loop_perf);

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (now - _last_run) * 1e-6f;
	_last_run = now;

	read_motors(dt);

#if defined(__PX4_POSIX)
	orient_update(now);

	if (_orient_mode == OrientMode::Off) {
		generate_force_and_torques(dt);
		equations_of_motion(dt);

	} else {
		orient_step(now, dt);
	}

#else
	generate_force_and_torques(dt);
	equations_of_motion(dt);
#endif // __PX4_POSIX

	reconstruct_sensors_signals(now, dt);

	if ((_vehicle == VehicleType::FixedWing
	     || _vehicle == VehicleType::TailsitterVTOL
	     || _vehicle == VehicleType::StandardVTOL)
	    && (now >= _airspeed_time + 50_ms)) {
		_airspeed_time = now;
		send_airspeed(now);
	}

	// distance sensor published at 50 Hz
	if (_param_sih_distsnsr_en.get() && (now >= _dist_snsr_time + 20_ms)) {
		_dist_snsr_time = now;
		send_dist_snsr(now);
	}

	// The optical flow is integrated every iteration and published at SIH_OF_RATE, but only
	// once the control pipeline is alive. Publishing while the system is still starting up
	// races with the sensors module bringing up its optical flow pipeline and deadlocks the
	// simulation, as this thread is the one advancing the lockstep clock.
	if (_param_sih_of_en.get()) {
		if (_last_actuator_output_time > 0) {
			accumulate_optical_flow(dt);

			if (now >= _optical_flow_time + _optical_flow_interval_us) {
				_optical_flow_time = now;
				send_optical_flow(now);
			}

		} else {
			// keep the integration interval aligned with the first publication
			_optical_flow_time = now;
		}
	}

	// ranging beacon published at 2 Hz (each beacon at 0.5 Hz)
	if (now >= _ranging_beacon_time + 500_ms) {
		_ranging_beacon_time = now;
		send_ranging_beacon(now);
	}

	publish_ground_truth(now);

	perf_end(_loop_perf);
}

void Sih::parameters_updated()
{
	_T_MAX = _param_sih_t_max.get();
	_Q_MAX = _param_sih_q_max.get();
	_L_ROLL = _param_sih_l_roll.get();
	_L_PITCH = _param_sih_l_pitch.get();
	_KDV = _param_sih_kdv.get();
	_KDW = _param_sih_kdw.get();
	_F_T_MAX = _param_sih_f_t_max.get();
	_F_Q_MAX = _param_sih_f_q_max.get();

	// update the thruster models
	for (size_t i = 0; i < NUM_DYN_THRUSTER; i++) {
		if (_param_sih_f_ct0.get() > 0.0f && _param_sih_f_cp0.get() > 0.0f) {
			_thruster[i] = Thruster(_param_sih_f_dia_inch.get(), _param_sih_f_rpm_max.get(),
						_param_sih_f_ct0.get(), _param_sih_f_ct1.get(), _param_sih_f_ct2.get(),
						_param_sih_f_cp0.get(), _param_sih_f_cp1.get(), _param_sih_f_cp2.get());

		} else {
			_thruster[i] = Thruster(_F_T_MAX, _F_Q_MAX);
		}
	}

	if (_param_sih_f_ct0.get() > 0.0f && _param_sih_f_cp0.get() > 0.0f) {
		_F_T_MAX = _thruster[0].get_T_max();
		_F_Q_MAX = _thruster[0].get_Q_max();

		if (fabsf(_F_T_MAX - _param_sih_f_t_max.get()) > 1.0e-5f) {
			_param_sih_f_t_max.set(_F_T_MAX);
			_param_sih_f_t_max.commit();
			PX4_INFO("SIH_F_CT0 > 0, using propeller dynamic model, overriding SIH_F_T_MAX");
		}

		if (fabsf(_F_Q_MAX - _param_sih_f_q_max.get()) > 1.0e-5f) {
			_param_sih_f_q_max.set(_F_Q_MAX);
			_param_sih_f_q_max.commit();
			PX4_INFO("SIH_F_CP0 > 0, using propeller dynamic model, overriding SIH_F_Q_MAX");
		}
	}

	if (!_lpos_ref.isInitialized()
	    || (fabsf(static_cast<float>(_lpos_ref.getProjectionReferenceLat()) - _param_sih_loc_lat0.get()) > FLT_EPSILON)
	    || (fabsf(static_cast<float>(_lpos_ref.getProjectionReferenceLon()) - _param_sih_loc_lon0.get()) > FLT_EPSILON)
	    || (fabsf(_terrain->defaultAltitude() - _param_sih_loc_h0.get()) > FLT_EPSILON)) {
		const double lat0 = static_cast<double>(_param_sih_loc_lat0.get());
		const double lon0 = static_cast<double>(_param_sih_loc_lon0.get());
		_lpos_ref.initReference(lat0, lon0);

		// start on the ground: flat at SIH_LOC_H0, or on the terrain model
		_terrain->setDefaultAltitude(_param_sih_loc_h0.get());
		_lpos_ref_alt = _terrain->vehicleGroundAltitude(lat0, lon0);
		_ground_alt = _lpos_ref_alt;

		// Reset earth position, velocity and attitude
		_lla.setLatitudeDeg(lat0);
		_lla.setLongitudeDeg(lon0);
		_lla.setAltitude(_lpos_ref_alt);
		_p_E = _lla.toEcef();

		const Dcmf R_E2N = _lla.computeRotEcefToNed();
		_R_N2E = R_E2N.transpose();
		_v_N = Vector3f(_param_sih_plat_vn.get(), 0.f, 0.f); // start on the platform
		_v_E = _R_N2E * _v_N;
		_q = Quatf(Eulerf(0.f, 0.f, _param_sih_loc_yaw0.get()));
		_q_E = Quatf(_R_N2E) * _q;
		_q_E.normalize();
	}

	_MASS = _param_sih_mass.get();

	_I = diag(Vector3f(_param_sih_ixx.get(), _param_sih_iyy.get(), _param_sih_izz.get()));
	_I(0, 1) = _I(1, 0) = _param_sih_ixy.get();
	_I(0, 2) = _I(2, 0) = _param_sih_ixz.get();
	_I(1, 2) = _I(2, 1) = _param_sih_iyz.get();

	// guards against too small determinants
	_Im1 = 100.0f * inv(static_cast<decltype(_I)>(100.0f * _I));

	_distance_snsr_min = _param_sih_distsnsr_min.get();
	_distance_snsr_max = _param_sih_distsnsr_max.get();
	_distance_snsr_override = _param_sih_distsnsr_ovr.get();
	_distance_snsr_noise = _param_sih_distsnsr_noi.get();
	_px4_rangefinder.set_min_distance(_distance_snsr_min);
	_px4_rangefinder.set_max_distance(_distance_snsr_max);

	_optical_flow_interval_us = static_cast<hrt_abstime>(roundf(1e6f / math::max(_param_sih_of_rate.get(), 1.f)));

	_T_TAU = _param_sih_t_tau.get();

	_v_wind_N = Vector3f(_param_sih_wind_n.get(), _param_sih_wind_e.get(), 0.f);

	for (uint8_t i = 0; i < _imu_count; i++) {
		_imu[i]->update_parameters();
	}
}

void Sih::read_motors(const float dt)
{
	actuator_outputs_s actuators_out;

	if (_actuator_out_sub.update(&actuators_out)) {
		_last_actuator_output_time = actuators_out.timestamp;

		for (int i = 0; i < NUM_ACTUATORS_MAX; i++) { // saturate the motor signals
			if ((_vehicle == VehicleType::FixedWing && i < 3) || (_vehicle == VehicleType::TailsitterVTOL && i > 3)) {
				_u[i] = actuators_out.output[i];

			} else if (is_ducted_fan() && i > 0) {
				_u[i] = _u[i] + dt / DF_SERVO_TAU * (actuators_out.output[i] - _u[i]);

			} else {
				const int motor_index = motor_index_from_actuator(i);

				if (motor_index >= 0 && (_stuck_motor_mask & (1u << motor_index))) {
					_u[i] = 0.f; // rotor stuck: no thrust and no RPM, the ESC keeps reporting

				} else {
					float u_sp = actuators_out.output[i];
					_u[i] = _u[i] + dt / _T_TAU * (u_sp - _u[i]); // first order transfer function with time constant tau
				}
			}
		}

		publish_esc_status();
	}
}

uint8_t Sih::num_motors() const
{
	switch (_vehicle) {
	case VehicleType::Quadcopter:     return 4;

	case VehicleType::Hexacopter:     return 6;

	case VehicleType::TailsitterVTOL: return NUM_DYN_THRUSTER; // motors at index 0..1, surfaces at 4..5

	case VehicleType::StandardVTOL:   return 5;                // hover motors at 0..3, pusher at 7 (Motor5)

	case VehicleType::FixedWing:      return 1;                // motor at index 3, surfaces at 0..2 are skipped

	case VehicleType::RoverAckermann: return 1;

	case VehicleType::RoverDifferential: return 2; // right wheel at 0, left wheel at 1

	case VehicleType::DuctedFan:      return 1;                // fan at index 0, vanes at 1..4

	default:                          return 0;
	}
}

int Sih::motor_index_from_actuator(int actuator_index) const
{
	switch (_vehicle) {
	case VehicleType::FixedWing:      return actuator_index < 3 ? -1 : actuator_index - 3; // surfaces at 0..2

	case VehicleType::TailsitterVTOL: return actuator_index > 3 ? -1 : actuator_index;     // surfaces after the motors

	case VehicleType::StandardVTOL:
		if (actuator_index < 4) { return actuator_index; } // hover motors

		return actuator_index == 7 ? 4 : -1;              // pusher (Motor5) at 7, surfaces at 4..6

	case VehicleType::RoverAckermann: return actuator_index == 0 ? -1 : actuator_index - 1; // steering at 0

	case VehicleType::DuctedFan:      return actuator_index == 0 ? 0 : -1;                 // vanes after the fan

	default:                          return actuator_index;
	}
}

void Sih::publish_esc_status()
{
	_esc_status.timestamp = hrt_absolute_time();
	_esc_status.esc_online_flags = 0;
	_esc_status.esc_armed_flags = 0;
	int motor_idx = 0;
	bool any_motor_running = false;
	float max_rpm = 10000.f;

	if (_vehicle == VehicleType::FixedWing || _vehicle == VehicleType::TailsitterVTOL || _vehicle == VehicleType::StandardVTOL) {
		max_rpm = _param_sih_f_rpm_max.get();
	}

	for (int i = 0; i < NUM_ACTUATORS_MAX && motor_idx < num_motors(); i++) {
		if (motor_index_from_actuator(i) < 0) {
			continue; // control surface / steering channel, not a motor
		}

		_esc_status.esc[motor_idx].timestamp = hrt_absolute_time();
		_esc_status.esc[motor_idx].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + motor_idx;
		_esc_status.esc[motor_idx].esc_temperature = 50.f;
		const float rpm = is_ducted_fan() ? ducted_fan_rotor_speed_ratio(_u[i]) * DF_RPM_MAX
				  : Thruster::throttle_to_rpm(_u[i], max_rpm);
		_esc_status.esc[motor_idx].esc_rpm = (int32_t)roundf(rpm);
		_esc_status.esc_online_flags |= 1u << motor_idx;

		if (_u[i] > FLT_EPSILON) {
			any_motor_running = true;
		}

		motor_idx++;
	}

	_esc_status.esc_count = motor_idx;

	if (any_motor_running) {
		_esc_status.esc_armed_flags = (1u << motor_idx) - 1;
	}

	_esc_status_pub.publish(failure_injection::process_esc(_failure_config, _esc_status));
}

void Sih::generate_force_and_torques(const float dt)
{
	// air-relative velocity in body frame [m/s]
	_v_B = _q_E.rotateVectorInverse(_R_N2E * _v_apparent_N);

	if (_vehicle == VehicleType::Quadcopter) {

		_T_B = Vector3f(0.0f, 0.0f, -_T_MAX * (+_u[0] + _u[1] + _u[2] + _u[3]));
		_Mt_B = Vector3f(_L_ROLL * _T_MAX * (-_u[0] + _u[1] + _u[2] - _u[3]),
				 _L_PITCH * _T_MAX * (+_u[0] - _u[1] + _u[2] - _u[3]),
				 _Q_MAX * (+_u[0] + _u[1] - _u[2] - _u[3]));

		_Fa_E = -_KDV * _R_N2E * _v_apparent_N; // first order drag to slow down the aircraft
		_Ma_B = -_KDW * _w_B; // first order angular damper

	} else if (_vehicle == VehicleType::Hexacopter) {
		/*     m5    m0      ┬
		         \  /      √3/2
		    m4 -- + -- m1    ┴
		         /  \
		       m3    m2
		          ├1/2┤
		          ├  1  ┤    */
		float u_sq[6];

		for (int i = 0; i < 6; ++i) {
			u_sq[i] = _u[i] * fabsf(_u[i]);
		}

		_T_B = Vector3f(0.0f, 0.0f, -_T_MAX * (+u_sq[0] + u_sq[1] + u_sq[2] + u_sq[3] + u_sq[4] + u_sq[5]));
		_Mt_B = Vector3f(_L_ROLL * _T_MAX * (-.5f * u_sq[0] - u_sq[1] - .5f * u_sq[2] + .5f * u_sq[3] + u_sq[4] + .5f * u_sq[5]),
				 _L_PITCH * _T_MAX * (M_SQRT3_F / 2.f) * (+u_sq[0] - u_sq[2] - u_sq[3] + u_sq[5]),
				 _Q_MAX * (+u_sq[0] - u_sq[1] + u_sq[2] - u_sq[3] + u_sq[4] - u_sq[5]));
		_Fa_E = -_KDV * _R_N2E * _v_apparent_N; // first order drag to slow down the aircraft
		_Ma_B = -_KDW * _w_B; // first order angular damper

	} else if (_vehicle == VehicleType::FixedWing) {

		_T[0] = _thruster[0].compute_thrust_from_throttle(_u[3], _v_B(0));
		_Q[0] = _thruster[0].compute_torque_from_throttle(_u[3], _v_B(0));
		_T_B = Vector3f(_T[0], 0.0f, 0.0f); 	// forward thruster
		_Mt_B = Vector3f(_Q[0], 0.0f, 0.0f);	// thruster torque
		generate_fw_aerodynamics(_u[0], _u[1], _u[2], _T[0]);

	} else if (_vehicle == VehicleType::TailsitterVTOL) {

		for (size_t i = 0; i < NUM_DYN_THRUSTER; i++) {
			_T[i] = _thruster[i].compute_thrust_from_throttle(_u[i], -_v_B(2));
			_Q[i] = _thruster[i].compute_torque_from_throttle(_u[i], -_v_B(2));
		}

		_T_B = Vector3f(0.0f, 0.0f, -_T[0] - _T[1]);
		_Mt_B = Vector3f(_L_ROLL * (_T[1] - _T[0]), 0.0f, _Q[1] - _Q[0]);
		generate_ts_aerodynamics();

	} else if (_vehicle == VehicleType::StandardVTOL) {

		_T[0] = _thruster[0].compute_thrust_from_throttle(_u[7], _v_B(0));
		_Q[0] = _thruster[0].compute_torque_from_throttle(_u[7], _v_B(0));
		_T_B = Vector3f(_T[0], 0.0f, -_T_MAX * (+_u[0] + _u[1] + _u[2] + _u[3]));
		_Mt_B = Vector3f(_L_ROLL * _T_MAX * (-_u[0] + _u[1] + _u[2] - _u[3]) + _Q[0],
				 _L_PITCH * _T_MAX * (+_u[0] - _u[1] + _u[2] - _u[3]),
				 _Q_MAX * (+_u[0] + _u[1] - _u[2] - _u[3]));

		// thrust 0 means no propwash on the tail
		generate_fw_aerodynamics(_u[4], _u[5], _u[6], 0);

	} else if (_vehicle == VehicleType::RoverAckermann) {
		generate_rover_ackermann_dynamics(_u[1], _u[0], dt);

	} else if (_vehicle == VehicleType::RoverDifferential) {
		generate_rover_differential_dynamics(_u[0], _u[1]);

	} else if (is_ducted_fan()) {
		generate_ducted_fan_dynamics(dt);
	}
}

void Sih::generate_fw_aerodynamics(const float roll_cmd, const float pitch_cmd, const float yaw_cmd,
				   const float thrust_for_prowash)
{
	const float &alt = _lla.altitude();

	_wing_l.update_aero(_v_B, _w_B, alt, roll_cmd * FLAP_MAX);
	_wing_r.update_aero(_v_B, _w_B, alt, -roll_cmd * FLAP_MAX);

	_tailplane.update_aero(_v_B, _w_B, alt, -pitch_cmd * FLAP_MAX, thrust_for_prowash);
	_fin.update_aero(_v_B, _w_B, alt, yaw_cmd * FLAP_MAX, thrust_for_prowash);
	_fuselage.update_aero(_v_B, _w_B, alt);

	// sum of aerodynamic forces
	const Vector3f Fa_B = _wing_l.get_Fa() + _wing_r.get_Fa() + _tailplane.get_Fa() + _fin.get_Fa() + _fuselage.get_Fa() -
			      _KDV * _v_B;
	_Fa_E = _q_E.rotateVector(Fa_B);

	// aerodynamic moments
	_Ma_B = _wing_l.get_Ma() + _wing_r.get_Ma() + _tailplane.get_Ma() + _fin.get_Ma() + _fuselage.get_Ma() - _KDW * _w_B;
}

void Sih::generate_ts_aerodynamics()
{
	// the aerodynamic is resolved in a frame like a standard aircraft (nose-right-belly)
	Vector3f v_ts = _R_S2B.transpose() * _v_B;
	Vector3f w_ts = _R_S2B.transpose() * _w_B;
	float altitude = _lpos_ref_alt - _lpos(2);

	Vector3f Fa_ts{};
	Vector3f Ma_ts{};

	for (int i = 0; i < NB_TS_SEG; i++) {
		if (i <= NB_TS_SEG / 2) {
			_ts[i].update_aero(v_ts, w_ts, altitude, _u[5]*TS_DEF_MAX, _T[1]);

		} else {
			_ts[i].update_aero(v_ts, w_ts, altitude, -_u[4]*TS_DEF_MAX, _T[0]);
		}

		Fa_ts += _ts[i].get_Fa();
		Ma_ts += _ts[i].get_Ma();
	}

	const Vector3f Fa_B = _R_S2B * Fa_ts - _KDV * _v_B; 	// sum of aerodynamic forces
	_Fa_E = _q_E.rotateVector(Fa_B);
	_Ma_B = _R_S2B * Ma_ts - _KDW * _w_B; 	// aerodynamic moments
}

void Sih::generate_rover_ackermann_dynamics(const float throttle_cmd, const float steering_cmd, const float dt)
{
	// --- Constants ---
	static constexpr float MAX_THROTTLE_FORCE = 400.0f;     // [N]
	static constexpr float MAX_STEER_ANGLE = radians(30.f); // [rad]
	static constexpr float WHEEL_BASE = 0.321f;             // [m] Distance between front and rear axle
	static constexpr float C = 500.f;                       // [N/rad] Cornering stiffness
	static constexpr float MU_S = 0.5f;                     // [-] Static Coefficient of friction
	static constexpr float MU_K = 0.4f;                     // [-] Kinetic Coefficient of friction
	static constexpr float MU_R = 0.3f;                     // [-] Rolling Coefficient of friction
	static constexpr float ROLLING_THRESHOLD = 0.05f;       // [m/s] Threshold for rolling resistance
	static constexpr float STATIC_THRESHOLD = 0.01f;        // [m/s] Threshold for static resistance

	matrix::Vector3f v_B = _q.rotateVectorInverse(_v_N); // Nav -> Body

	// --- Compute inputs ---
	const float delta = MAX_STEER_ANGLE * steering_cmd; // [rad] Steering angle
	const float F_x = MAX_THROTTLE_FORCE * throttle_cmd;         // [N] Throttle force

	// --- Compute forces and moments ---
	float F_y = 0.f; // [N] Lateral force
	float M_z = 0.f; // [Nm] Yaw moment

	if (fabsf(v_B(0)) > ROLLING_THRESHOLD) {
		// Equations based on the lateral dynamics of the bicycle model from [1]
		// [1] Sri Anumakonda, Everything you need to know about Self-Driving Cars in <30 minutes
		// Link: https://srianumakonda.medium.com/everything-you-need-to-know-about-self-driving-in-30-minutes-b38d68bd3427
		const float a_y = C * delta / _MASS - fabsf(v_B(0)) * _w_B(2)
				  - 2 * C * v_B(1) / (_MASS * fabsf(v_B(0))); // [m/s^2] Lateral acceleration
		const float psi_dot_dot = WHEEL_BASE * C * delta / _param_sih_izz.get()
					  - C * WHEEL_BASE * WHEEL_BASE  * _w_B(2) / (_param_sih_izz.get() * fabsf(v_B(0))); // [rad/s^2] Yaw acceleration
		F_y = _MASS * a_y; // Lateral force [N]
		M_z = _param_sih_izz.get() * psi_dot_dot; // [Nm] Yaw moment
	}

	_T_B = Vector3f(F_x, F_y, 0.f);
	_Mt_B = Vector3f(0.f, 0.f, M_z);

	// --- Compute drag/friction forces and moments ---
	Vector3f F_f = Vector3f(0.f, 0.f, 0.f); // [N] Friction force
	Vector3f F_a = Vector3f(0.f, 0.f, 0.f); // [N] Aerodynamic force (neglect until rover is rolling)

	if (_v_E.norm() < STATIC_THRESHOLD) { // Static friction
		Vector3f F_f_B = Vector3f(sign(F_x) * math::min(fabsf(F_x), MU_S * _MASS * 9.81f), sign(F_y) * math::min(fabsf(F_y),
					  MU_S * _MASS * 9.81f), 0.f);
		F_f = _q_E.rotateVector(F_f_B);

	} else if (_v_E.norm() < ROLLING_THRESHOLD) { // Kinetic friction
		if (_T_B.norm() > FLT_EPSILON) {
			F_f = _v_E.unit_or_zero() * MU_K * _MASS * 9.81f;

		} else {
			F_f = _v_E * _MASS / dt; // Stop the vehicle
		}

	} else { // Rolling friction
		F_f = _v_E.unit_or_zero() * MU_R * _MASS * 9.81f;
		Vector3f v_E_squared = Vector3f(sign(_v_E(0)) * _v_E(0) * _v_E(0), sign(_v_E(1)) * _v_E(1) * _v_E(1),
						sign(_v_E(2)) * _v_E(2) * _v_E(2));
		F_a = _KDV * v_E_squared; // [N] Second order drag
	}

	_Fa_E = -F_a - F_f;   // [N] Second order drag and friction
	_Ma_B = -_KDW * _w_B; // [Nm] First order angular damper

}

void Sih::generate_rover_differential_dynamics(const float right_cmd, const float left_cmd)
{
	// Unicycle model: each wheel is driven towards the ground speed its motor command asks for, with the force limited
	// by the traction of the wheel, and the wheels do not let the rover slip sideways.
	static constexpr float WHEEL_TRACK = 0.6f;     // [m] Distance between the left and right wheels, matches RD_WHEEL_TRACK
	static constexpr float MAX_WHEEL_SPEED = 2.f;  // [m/s] Wheel ground speed at full motor command, matches RO_MAX_THR_SPEED
	static constexpr float WHEEL_SPEED_TAU = 0.2f; // [s] Time constant of the wheel speed response
	static constexpr float LATERAL_TAU = 0.05f;    // [s] Time constant of the lateral slip decay
	static constexpr float MU = 0.8f;              // [-] Friction coefficient between the wheels and the ground

	const Vector3f v_B = _q.rotateVectorInverse(_v_N); // Nav -> Body
	const float yaw_rate = _w_B(2); // [rad/s] positive when turning right

	// Ground speed of each wheel [m/s], turning right slows down the right wheel
	const float v_right = v_B(0) - yaw_rate * WHEEL_TRACK / 2.f;
	const float v_left = v_B(0) + yaw_rate * WHEEL_TRACK / 2.f;

	// Longitudinal force [N]: force per wheel
	const float wheel_gain = _MASS / (2.f * WHEEL_SPEED_TAU); // [N/(m/s)] per wheel, the forward speed responds with WHEEL_SPEED_TAU
	const float max_wheel_force = MU * _MASS * CONSTANTS_ONE_G / 2.f; // [N] the weight is shared by both sides
	const float F_right = constrain(wheel_gain * (MAX_WHEEL_SPEED * right_cmd - v_right), -max_wheel_force, max_wheel_force);
	const float F_left = constrain(wheel_gain * (MAX_WHEEL_SPEED * left_cmd - v_left), -max_wheel_force, max_wheel_force);

	// Lateral force [N]: provides the centripetal force of the turn and removes any sideways velocity
	const float max_lateral_force = MU * _MASS * CONSTANTS_ONE_G;
	const float F_y = constrain(_MASS * (yaw_rate * v_B(0) - v_B(1) / LATERAL_TAU), -max_lateral_force, max_lateral_force);

	_T_B = Vector3f(F_right + F_left, F_y, 0.f); // Forces [N]
	_Mt_B = Vector3f(0.f, 0.f, (F_left - F_right) * WHEEL_TRACK / 2.f); // Moments [Nm]

	_Fa_E = Vector3f(); // [N] Second order drag and friction: rolling resistance is part of the wheel speed response, no aerodynamic drag at rover speeds
	_Ma_B = -_KDW * _w_B; // [Nm] First order angular damper
}

float Sih::ducted_fan_rotor_speed_ratio(const float throttle)
{
	// the thrust grows with the square of the rotor speed
	const float u = constrain(throttle, 0.f, 1.f);
	return sqrtf(DF_THRUST_CURVE * u * u + (1.f - DF_THRUST_CURVE) * u);
}

void Sih::generate_ducted_fan_dynamics(const float dt)
{
	// Single ducted fan thrusting along -z, with four vanes in its exhaust below the centre of mass. Momentum theory
	// gives an exhaust dynamic pressure of T / (2 A_exit), so the vane forces scale with the thrust.
	static constexpr float VANE_ARM = 0.12f;    // [m] Height of the vane centre of pressure below the centre of mass
	// [m] Effective yaw arm of the vanes, fitted on the flight logs of the 15001 airframe (a unit yaw torque setpoint
	// accelerates it by about 2 rad/s^2); it only affects the yaw torque
	static constexpr float VANE_RADIUS = 0.0024f;
	// [-] Side force of one vane at full deflection over the thrust: S_vane / (2 A_exit) * CL_alpha * delta_max,
	// with a 30x35 mm vane, a 90 mm exit, CL_alpha = 4 /rad and delta_max = 20 deg
	static constexpr float VANE_SIDE_FORCE = 0.11f;
	// [deg] Vane azimuths reproducing the signs and ratios of the vane torque coefficients of the 15001 airframe
	static constexpr float VANE_AZIMUTH_DEG[4] {135.f, 45.f, -45.f, -135.f};
	// [kg m^2] Fan and motor rotor inertia, sized so that the MC_PRECESS_GAIN of the 15001 airframe cancels the
	// gyroscopic torque: J = gain * tau_unit * 60 / (2 pi), with tau_unit = VANE_ARM * VANE_SIDE_FORCE * hover thrust
	// the roll torque of a unit torque setpoint at 25000 rpm
	static constexpr float ROTOR_INERTIA = 3.4e-5f;
	static constexpr float EXIT_AREA = 6.4e-3f; // [m^2] 90 mm duct exit
	// [m] Height above the centre of mass where the momentum drag acts, lumping the moment of the inlet lip lift
	// (estimate, not identified from flight data)
	static constexpr float MOMENTUM_DRAG_HEIGHT = 0.15f;

	const float rotor_speed_ratio = ducted_fan_rotor_speed_ratio(_u[0]);
	const float thrust = _T_MAX * rotor_speed_ratio * rotor_speed_ratio;

	Vector3f vane_force{};
	Vector3f vane_moment{};

	for (int i = 0; i < 4; i++) {
		const float azimuth = radians(VANE_AZIMUTH_DEG[i]);
		const Vector3f tangent(-sinf(azimuth), cosf(azimuth), 0.f);
		const Vector3f position(VANE_RADIUS * cosf(azimuth), VANE_RADIUS * sinf(azimuth), VANE_ARM);
		// a positive deflection turns the exhaust along the tangent, the vane is pushed the other way
		const Vector3f force = -VANE_SIDE_FORCE * thrust * constrain(_u[1 + i], -1.f, 1.f) * tangent;
		vane_force += force;
		vane_moment += position.cross(force);
	}

	// The fan turns counter-clockwise seen from above (CA_ROTOR0_KM > 0), its angular momentum points up
	const float rotor_speed = rotor_speed_ratio * DF_RPM_MAX * (2.f * M_PI_F / 60.f);
	const Vector3f rotor_momentum(0.f, 0.f, -ROTOR_INERTIA * rotor_speed);
	const float rotor_acceleration = (dt > FLT_EPSILON) ? (rotor_speed - _ducted_fan_rotor_speed) / dt : 0.f;
	const Vector3f rotor_momentum_rate(0.f, 0.f, -ROTOR_INERTIA * rotor_acceleration);
	_ducted_fan_rotor_speed = rotor_speed;

	// The stators take out most of the fan reaction torque, SIH_Q_MAX is what is left at full thrust
	const Vector3f residual_reaction_moment(0.f, 0.f, _Q_MAX * thrust / fmaxf(_T_MAX, FLT_EPSILON));

	// The duct turns the air crossing it along its axis: the momentum drag is the mass flow times the airspeed across
	// the axis, with the mass flow sqrt(rho A_exit T) from momentum theory. Acting above the centre of mass, it pitches
	// the vehicle up away from its airspeed.
	const float mass_flow = sqrtf(RHO * EXIT_AREA * thrust);
	const Vector3f momentum_drag(-mass_flow * _v_B(0), -mass_flow * _v_B(1), 0.f);
	const Vector3f momentum_drag_position(0.f, 0.f, -MOMENTUM_DRAG_HEIGHT);

	_T_B = Vector3f(0.f, 0.f, -thrust) + vane_force + momentum_drag;
	_Mt_B = vane_moment - _w_B.cross(rotor_momentum) - rotor_momentum_rate + residual_reaction_moment
		+ momentum_drag_position.cross(momentum_drag);

	_Fa_E = -_KDV * _R_N2E * _v_apparent_N; // body drag
	_Ma_B = -_KDW * _w_B; // first order angular damper
}

void Sih::equations_of_motion(const float dt)
{
	const Vector3f gravity_acceleration_E = Vector3f(_R_N2E.col(2)) * LatLonAlt::Wgs84::gravity(
			_lla.latitude_rad()); // gravity along the Down axis
	const Vector3f coriolis_acceleration_E = -2.f * Vector3f(0.f, 0.f, CONSTANTS_EARTH_SPIN_RATE).cross(_v_E);

	const Vector3f weight_E = _MASS * gravity_acceleration_E;
	Vector3f sum_of_forces_E = _Fa_E + _q_E.rotateVector(_T_B) + weight_E;

	// fake ground, avoid free fall
	const float force_down = Vector3f(_R_N2E.transpose() * sum_of_forces_E)(2);
	Vector3f ground_force_E;

	const bool ground_contact = (_lla.altitude() < _ground_alt) && (force_down > 0.f);

	if (ground_contact) {
		if (_vehicle == VehicleType::Quadcopter
		    || _vehicle == VehicleType::Hexacopter
		    || _vehicle == VehicleType::TailsitterVTOL
		    || _vehicle == VehicleType::StandardVTOL
		    || is_ducted_fan()) {
			// cancel all forces and match the velocity of the ground, which moves north with SIH_PLAT_VN
			const Vector3f platform_velocity_N(_param_sih_plat_vn.get(), 0.f, 0.f);
			ground_force_E = -sum_of_forces_E + (_R_N2E * platform_velocity_N - _v_E) / dt * _MASS;

		} else if (_vehicle == VehicleType::FixedWing
			   || _vehicle == VehicleType::RoverAckermann
			   || _vehicle == VehicleType::RoverDifferential) {
			Vector3f down_u = _R_N2E.col(2);
			// cancel the vertical forces and stop the vertical motion within one time step
			ground_force_E = -down_u * sum_of_forces_E * down_u + down_u * (-_v_N(2) / dt) * _MASS;
		}
	}

	_grounded = ground_contact;

	sum_of_forces_E += ground_force_E;
	const Vector3f acceleration_E = sum_of_forces_E / _MASS;
	_specific_force_E = acceleration_E - gravity_acceleration_E;

	_v_E_dot = acceleration_E + coriolis_acceleration_E;

	// add fictitious transport rate acceleration as the local navigation frame rotates
	// to stay tangent to the ellipsoid
	const Vector3f transport_rate = -_lla.computeAngularRateNavFrame(_v_N).cross(_v_N);
	_v_N_dot = _R_N2E.transpose() * _v_E_dot + transport_rate;

	// forward Euler velocity intergation
	Vector3f v_E_prev = _v_E;
	_v_E = _v_E + _v_E_dot * dt;
	// trapezoidal position integration
	_p_E = _p_E + Vector3d(_v_E + v_E_prev) * 0.5 * static_cast<double>(dt);

	const Quatf dq(AxisAnglef(_w_B * dt));

	_q_E = _q_E  * dq;
	_q_E.normalize();

	const Vector3f w_B_dot = _Im1 * (_Mt_B + _Ma_B - _w_B.cross(_I * _w_B)); // conservation of angular momentum
	_w_B = constrain(_w_B + w_B_dot * dt, -6.0f * M_PI_F, 6.0f * M_PI_F);

	if (_grounded && is_ducted_fan()) {
		// standing on its legs: at idle the gyroscopic torque of the fan would otherwise tip it over, the vanes being
		// too weak at low rotor speed to hold it
		_w_B.setZero();
	}

	ecefToNed();

	// ground below the new position, for the next contact check and the sensors
	_ground_alt = _terrain->vehicleGroundAltitude(_lla.latitude_deg(), _lla.longitude_deg());

	// the ground force only stops the vertical motion, keep the vehicle from sinking into rising terrain
	static constexpr float MAX_PENETRATION = 0.05f; // [m]

	if (_lla.altitude() < _ground_alt - MAX_PENETRATION) {
		_lla.setAltitude(_ground_alt - MAX_PENETRATION);
		_p_E = _lla.toEcef();

		if (_v_N(2) > 0.f) {
			_v_N(2) = 0.f;
			_v_E = _R_N2E * _v_N;
			_v_apparent_N = _v_N + _v_wind_N;
		}
	}

	_lpos_ref.project(_lla.latitude_deg(), _lla.longitude_deg(), _lpos(0), _lpos(1));
	_lpos(2) = -(_lla.altitude() - _lpos_ref_alt);
}

#if defined(__PX4_POSIX)
void Sih::orient_update(const hrt_abstime &now)
{
	static_assert(sizeof(orient_sides) / sizeof(orient_sides[0]) == ORIENT_SIDE_COUNT, "orient side table");

	int request = _orient_request.load();

	if (request == ORIENT_NONE || !_orient_request.compare_exchange(&request, ORIENT_NONE)) {
		return;
	}

	if (request == ORIENT_OFF) {
		if (_orient_mode != OrientMode::Off) {
			_orient_mode = OrientMode::Leveling;
		}

		return;
	}

	if (_orient_mode == OrientMode::Off) {
		if (!_grounded) {
			PX4_WARN("orient: vehicle not on the ground");
			return;
		}

		_orient_yaw = Eulerf(_q).psi();
	}

	_orient_start = now;

	if (request == ORIENT_ALL) {
		_orient_mode = OrientMode::AllSides;
		_orient_side = -1;

	} else {
		_orient_mode = (request >= ORIENT_ROTATE) ? OrientMode::Rotate : OrientMode::Hold;
		_orient_side = request % ORIENT_ROTATE;
	}
}

void Sih::orient_step(const hrt_abstime &now, const float dt)
{
	bool rotate = (_orient_mode == OrientMode::Rotate);
	hrt_abstime rotate_start = _orient_start;

	if (_orient_mode == OrientMode::AllSides) {
		static constexpr hrt_abstime side_time = ORIENT_ALL_HOLD + ORIENT_ALL_ROTATE;
		const hrt_abstime elapsed = now - _orient_start;
		const int side = elapsed / side_time;

		if (side >= ORIENT_SIDE_COUNT) {
			PX4_INFO("orient: all sides done");
			_orient_mode = OrientMode::Leveling;

		} else {
			if (side != _orient_side) {
				PX4_INFO("orient: %s side", orient_sides[side].name);
				_orient_side = side;
			}

			rotate = (elapsed % side_time) >= ORIENT_ALL_HOLD;
			rotate_start = _orient_start + side * side_time + ORIENT_ALL_HOLD;
		}
	}

	const Quatf q_yaw{AxisAnglef(Vector3f(0.f, 0.f, 1.f), _orient_yaw)};
	Quatf q_target = q_yaw;

	if (_orient_mode != OrientMode::Leveling) {
		const Quatf q_side{Eulerf(orient_sides[_orient_side].roll, orient_sides[_orient_side].pitch, 0.f)};

		if (rotate) {
			const float t = (now - rotate_start) * 1e-6f;
			const float tilt = ORIENT_WOBBLE * sinf(2.f * M_PI_F * ORIENT_WOBBLE_FREQ * t);
			const Quatf q_spin = Quatf(AxisAnglef(Vector3f(0.f, 0.f, 1.f), ORIENT_YAW_RATE * t));
			const Quatf q_wobble = Quatf(AxisAnglef(Vector3f(1.f, 0.f, 0.f), tilt));
			q_target = q_yaw * q_spin * q_wobble * q_side;

		} else {
			q_target = q_yaw * q_side;
		}
	}

	// turn towards the target at a bounded rate, with the gyro reading the turn
	Quatf q_error = _q.inversed() * q_target;
	q_error.canonicalize();
	Vector3f rotation = AxisAnglef(q_error);
	const float max_angle = ORIENT_RATE_MAX * dt;

	if (rotation.norm() > max_angle) {
		rotation = rotation.normalized() * max_angle;
	}

	if (_orient_mode == OrientMode::Leveling && rotation.norm() < 1e-4f) {
		_orient_mode = OrientMode::Off;
		_w_B.zero();
		return;
	}

	_w_B = (dt > FLT_EPSILON) ? rotation / dt : Vector3f{};

	// at rest in place
	_specific_force_E = -Vector3f(_R_N2E.col(2)) * LatLonAlt::Wgs84::gravity(_lla.latitude_rad());
	_v_E.zero();
	_v_E_dot.zero();
	_v_N_dot.zero();

	_q_E = Quatf(_R_N2E) * _q * Quatf(AxisAnglef(rotation));
	_q_E.normalize();

	ecefToNed();
}
#endif // __PX4_POSIX

float Sih::ground_distance(float max_distance) const
{
	return _terrain->rayDistance(_lla.latitude_deg(), _lla.longitude_deg(), _lla.altitude(), _q.dcm_z(), max_distance);
}

void Sih::ecefToNed()
{
	_lla = LatLonAlt::fromEcef(_p_E);

	const Dcmf C_SE = _lla.computeRotEcefToNed();
	_R_N2E = C_SE.transpose();

	// Transform velocity to NED frame
	_v_N = C_SE * _v_E;
	_v_apparent_N = _v_N + _v_wind_N;

	_q = Quatf(C_SE) * _q_E;
	_q.normalize();
}

void Sih::reconstruct_sensors_signals(const hrt_abstime &time_now_us, const float dt)
{
	// IMU: every IMU measures the same motion, each with its own errors
	const Dcmf R_E2B(_q_E.inversed());
	const Vector3f specific_force_B = R_E2B * _specific_force_E;
	const Vector3f angular_rate_B = _w_B + R_E2B * Vector3f(0.f, 0.f, CONSTANTS_EARTH_SPIN_RATE);

	for (uint8_t i = 0; i < _imu_count; i++) {
		_imu[i]->update(time_now_us, dt, specific_force_B, angular_rate_B);
	}
}

void Sih::send_airspeed(const hrt_abstime &time_now_us)
{
	if (_airspeed_blocked) {
		return;
	}

	// TODO: send differential pressure instead?
	device::Device::DeviceId device_id{};
	device_id.devid_s.bus_type = device::Device::DeviceBusType::DeviceBusType_SIMULATION;
	device_id.devid_s.devtype = DRV_DIFF_PRESS_DEVTYPE_SIM;

	airspeed_s airspeed{};
	airspeed.timestamp_sample = time_now_us;
	airspeed.device_id = device_id.devid;

	const Vector3f v_apparent_B = _q.rotateVectorInverse(_v_apparent_N);
	const float v_pitot = (_vehicle == VehicleType::TailsitterVTOL) ? -v_apparent_B(2) : v_apparent_B(0);
	airspeed.true_airspeed_m_s = fmaxf(0.1f, v_pitot + math::generate_wgn() * 0.2f);
	airspeed.indicated_airspeed_m_s = airspeed.true_airspeed_m_s * sqrtf(_wing_l.get_rho() / RHO);
	airspeed.confidence = 0.7f;
	airspeed.timestamp = hrt_absolute_time();
	_airspeed_pub.publish(airspeed);
}

void Sih::send_dist_snsr(const hrt_abstime &time_now_us)
{
	if (_distance_sensor_blocked) {
		return;
	}

	float current_distance;
	int8_t signal_quality;

	if (_distance_snsr_override >= 0.f) {
		// forced reading, let the driver flag it if it falls outside of the configured range
		current_distance = _distance_snsr_override;
		signal_quality = -1;

	} else {
		// the quality is decided on the true distance rather than on the noisy reading, so
		// that a measurement sitting at a range limit does not flicker in and out of validity
		const float true_distance = ground_distance(_distance_snsr_max);

		if (!PX4_ISFINITE(true_distance) || true_distance > _distance_snsr_max) {
			// nothing within reach, the sensor reports its saturated raw reading
			current_distance = DISTSNSR_OUT_OF_RANGE;
			signal_quality = 0;

		} else if (true_distance < _distance_snsr_min) {
			// closer than the minimum range: the reading saturates and cannot be trusted
			current_distance = _distance_snsr_min;
			signal_quality = 0;

		} else {
			current_distance = math::max(true_distance + generate_wgn() * _distance_snsr_noise, 0.f);

			// the returned signal gets weaker as the target moves away
			const float derate_start = DISTSNSR_QUALITY_DERATE * _distance_snsr_max;
			const float derate_span = _distance_snsr_max - derate_start;

			if (true_distance > derate_start && derate_span > FLT_EPSILON) {
				const float derated = (true_distance - derate_start) / derate_span;
				signal_quality = static_cast<int8_t>(constrain(roundf(100.f - 99.f * derated), 1.f, 100.f));

			} else {
				signal_quality = 100;
			}
		}
	}

	_px4_rangefinder.update(time_now_us, current_distance, signal_quality);
}

void Sih::accumulate_optical_flow(const float dt)
{
	// An optical flow sensor integrates the angular displacement of the ground image over its
	// integration interval. The sign convention of sensor_optical_flow is such that a positive
	// value is produced by a right handed rotation of the sensor about the body axis, which
	// gives the translation over the ground the opposite sign (see the flow observation model
	// in the EKF).
	const float distance = ground_distance(_param_sih_of_h_max.get());

	if (!PX4_ISFINITE(distance) || distance > _param_sih_of_h_max.get()) {
		// too high above the ground, or not looking at it: no image to track
		_optical_flow_tracking = false;
		_optical_flow_dt += dt;
		return;
	}

	const Vector3f v_B = _q.rotateVectorInverse(_v_N); // ground relative velocity in body frame

	// the flow produced by the translation over the ground scales with the inverse of the
	// distance, which is kept bounded to stay well behaved when landed
	const Vector2f translation_flow = Vector2f(-v_B(1), v_B(0)) / math::max(distance, FLOW_MIN_DISTANCE);
	const Vector2f flow_rate = Vector2f(_w_B(0), _w_B(1)) + translation_flow;

	if (flow_rate.norm() > FLOW_MAX_RATE) {
		// the image moves too fast for the sensor to correlate two consecutive frames
		_optical_flow_tracking = false;
	}

	_optical_flow_integral += flow_rate * dt;
	_optical_flow_dt += dt;
}

void Sih::send_optical_flow(const hrt_abstime &time_now_us)
{
	Vector2f pixel_flow = _optical_flow_integral;
	const float integration_time = _optical_flow_dt;
	const bool tracking = _optical_flow_tracking;

	// start a new integration interval
	_optical_flow_integral.setZero();
	_optical_flow_dt = 0.f;
	_optical_flow_tracking = true;

	if (_optical_flow_blocked || integration_time < FLT_EPSILON) {
		return;
	}

	sensor_optical_flow_s flow{};
	flow.timestamp_sample = time_now_us;
	flow.device_id = _optical_flow_device_id;

	if (tracking) {
		// white noise on the flow rate estimate, integrated over the interval
		pixel_flow += Vector2f(generate_wgn(), generate_wgn()) * (_param_sih_of_noise.get() * integration_time);
		flow.quality = UINT8_MAX;

	} else {
		pixel_flow.setZero();
		flow.quality = 0;
	}

	pixel_flow.copyTo(flow.pixel_flow);
	flow.integration_timespan_us = static_cast<uint32_t>(roundf(integration_time * 1e6f));

	// the sensor has neither a gyro nor a rangefinder: the flow module completes the sample
	// with the vehicle gyro and the downward facing distance sensor
	flow.delta_angle[0] = flow.delta_angle[1] = flow.delta_angle[2] = NAN;
	flow.delta_angle_available = false;
	flow.distance_m = NAN;
	flow.distance_available = false;

	flow.max_flow_rate = FLOW_MAX_RATE;
	flow.min_ground_distance = 0.f;
	flow.max_ground_distance = _param_sih_of_h_max.get();
	flow.mode = sensor_optical_flow_s::MODE_LOWLIGHT;
	flow.error_count = 0;

	flow.timestamp = hrt_absolute_time();
	_optical_flow_pub.publish(flow);
}

void Sih::send_ranging_beacon(const hrt_abstime &time_now_us)
{
	if (_lpos_ref.isInitialized()) {

		if (!_beacons_configured) {
			_beacons_configured = true;

			for (uint8_t i = 0; i < NUM_RANGING_BEACONS; i++) {
				_lpos_ref.reproject(RANGING_BEACON_OFFSETS[i].north_m, RANGING_BEACON_OFFSETS[i].east_m,
						    _ranging_beacons[i].lat_deg, _ranging_beacons[i].lon_deg);
				_ranging_beacons[i].alt_m = _param_sih_loc_h0.get() + RANGING_BEACON_OFFSETS[i].alt_offset_m;
			}
		}

		const RangingBeaconConfig &beacon = _ranging_beacons[_ranging_beacon_idx];
		const LatLonAlt beacon_lla(beacon.lat_deg, beacon.lon_deg, beacon.alt_m);
		const matrix::Vector3d beacon_ecef = beacon_lla.toEcef();

		// Compute true range in ECEF
		const matrix::Vector3d delta_ecef = beacon_ecef - _p_E;
		const double true_range_m = delta_ecef.norm();

		const float noise_std = _param_sih_rngbc_noise.get();
		const float noise_m = (noise_std > 0.f) ? math::generate_wgn() * noise_std : 0.f;
		const double measured_range_m = math::max(0.0, true_range_m + static_cast<double>(noise_m));

		ranging_beacon_s msg{};
		msg.timestamp = hrt_absolute_time();
		msg.timestamp_sample = time_now_us;
		msg.beacon_id = _ranging_beacon_idx;
		msg.range = static_cast<float>(measured_range_m);
		msg.lat = beacon.lat_deg;
		msg.lon = beacon.lon_deg;
		msg.alt = beacon.alt_m;
		msg.alt_type = 0; // WGS84
		msg.hacc = 1.0f;
		msg.vacc = 1.0f;
		msg.range_accuracy = noise_std;
		msg.sequence_nr = 0;
		msg.status = 0;
		msg.carrier_freq = 0;

		_ranging_beacon_pub.publish(msg);

		// cycle through the beacons
		_ranging_beacon_idx = (_ranging_beacon_idx + 1) % NUM_RANGING_BEACONS;
	}
}

void Sih::publish_ground_truth(const hrt_abstime &time_now_us)
{
	{
		// publish angular velocity groundtruth
		vehicle_angular_velocity_s angular_velocity{};
		angular_velocity.timestamp_sample = time_now_us;
		angular_velocity.xyz[0] = _w_B(0); // rollspeed;
		angular_velocity.xyz[1] = _w_B(1); // pitchspeed;
		angular_velocity.xyz[2] = _w_B(2); // yawspeed;
		angular_velocity.timestamp = hrt_absolute_time();
		_angular_velocity_ground_truth_pub.publish(angular_velocity);
	}

	{
		// publish attitude groundtruth
		vehicle_attitude_s attitude{};
		attitude.timestamp_sample = time_now_us;
		_q.copyTo(attitude.q);
		attitude.timestamp = hrt_absolute_time();
		_attitude_ground_truth_pub.publish(attitude);
	}

	{
		// publish local position groundtruth
		vehicle_local_position_s local_position{};
		local_position.timestamp_sample = time_now_us;

		local_position.xy_valid = true;
		local_position.z_valid = true;
		local_position.v_xy_valid = true;
		local_position.v_z_valid = true;

		local_position.x = _lpos(0);
		local_position.y = _lpos(1);
		local_position.z = _lpos(2);

		local_position.vx = _v_N(0);
		local_position.vy = _v_N(1);
		local_position.vz = _v_N(2);

		local_position.z_deriv = _v_N(2);

		local_position.ax = _v_N_dot(0);
		local_position.ay = _v_N_dot(1);
		local_position.az = _v_N_dot(2);

		local_position.xy_global = true;
		local_position.z_global = true;
		local_position.ref_timestamp = _last_run;
		local_position.ref_lat = _lpos_ref.getProjectionReferenceLat();
		local_position.ref_lon = _lpos_ref.getProjectionReferenceLon();
		local_position.ref_alt = _lpos_ref_alt;

		local_position.heading = Eulerf(_q).psi();
		local_position.heading_good_for_control = true;
		local_position.unaided_heading = NAN;

		local_position.dist_bottom = _lla.altitude() - _ground_alt;

		local_position.timestamp = hrt_absolute_time();
		_local_position_ground_truth_pub.publish(local_position);
	}

	{
		// publish global position groundtruth
		vehicle_global_position_s global_position{};
		global_position.timestamp_sample = time_now_us;
		global_position.lat = _lla.latitude_deg();
		global_position.lon = _lla.longitude_deg();
		global_position.alt = _lla.altitude();
		global_position.alt_ellipsoid = global_position.alt;
		global_position.terrain_alt = _ground_alt;
		global_position.timestamp = hrt_absolute_time();
		_global_position_ground_truth_pub.publish(global_position);
	}
}

int Sih::print_status()
{
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	PX4_INFO("Running in lockstep mode");
	PX4_INFO("Achieved speedup: %.2fX", (double)_achieved_speedup);
#endif

	if (_vehicle == VehicleType::Quadcopter) {
		PX4_INFO("Quadcopter");

	} else if (_vehicle == VehicleType::Hexacopter) {
		PX4_INFO("Hexacopter");

	} else if (_vehicle == VehicleType::FixedWing) {
		PX4_INFO("Fixed-Wing");
		PX4_INFO("propeller model:");
		_thruster[0].print_status();

	} else if (_vehicle == VehicleType::TailsitterVTOL) {
		PX4_INFO("TailSitter");
		PX4_INFO("propeller model:");
		_thruster[0].print_status();
		PX4_INFO("aoa [deg]: %d", (int)(degrees(_ts[4].get_aoa())));
		PX4_INFO("v segment (m/s)");
		_ts[4].get_vS().print();

	} else if (_vehicle == VehicleType::StandardVTOL) {
		PX4_INFO("Standard VTOL");
		PX4_INFO("pusher propeller model:");
		_thruster[0].print_status();

	} else if (_vehicle == VehicleType::RoverAckermann) {
		PX4_INFO("Rover Ackermann");

	} else if (_vehicle == VehicleType::RoverDifferential) {
		PX4_INFO("Rover Differential");

	} else if (is_ducted_fan()) {
		PX4_INFO("Ducted Fan");
		PX4_INFO("rotor speed: %.0f rpm", (double)(_ducted_fan_rotor_speed * 60.f / (2.f * M_PI_F)));
	}

	_terrain->printStatus();

	PX4_INFO("ground altitude: %.2f m", (double)_ground_alt);
	PX4_INFO("vehicle landed: %d", _grounded);

#if defined(__PX4_POSIX)

	if (_orient_mode != OrientMode::Off) {
		PX4_INFO("orient: %s", (_orient_mode == OrientMode::Leveling || _orient_side < 0) ? "moving" :
			 orient_sides[_orient_side].name);
	}

#endif // __PX4_POSIX

	PX4_INFO("local position NED (m)");
	_lpos.print();
	PX4_INFO("local velocity NED (m/s)");
	_v_N.print();
	PX4_INFO("attitude roll-pitch-yaw (deg)");
	(Eulerf(_q) * 180.0f / M_PI_F).print();
	PX4_INFO("angular acceleration roll-pitch-yaw (deg/s)");
	(_w_B * 180.0f / M_PI_F).print();
	PX4_INFO("actuator signals");
	Vector<float, 8> u = Vector<float, 8>(_u);
	u.transpose().print();
	PX4_INFO("Aerodynamic forces NED (N)");
	(_R_N2E.transpose() * _Fa_E).print();
	PX4_INFO("Aerodynamic moments body frame (Nm)");
	_Ma_B.print();
	PX4_INFO("Thruster forces in body frame (N)");
	_T_B.print();
	PX4_INFO("Thruster moments in body frame (Nm)");
	_Mt_B.print();
	return 0;
}

int Sih::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return Sih::instantiate(ac, av);
	}, argc, argv);
}

#if defined(__PX4_POSIX)
bool Sih::load_terrain(int argc, char *argv[])
{
	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;
	const char *terrain_path = nullptr;

	while ((ch = px4_getopt(argc, argv, "t:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 't':
			terrain_path = myoptarg;
			break;

		default:
			print_usage("unrecognized flag");
			return false;
		}
	}

	if (!terrain_path) {
		return true;
	}

	int32_t vehicle_type = 0;
	param_get(param_find("SIH_VEHICLE_TYPE"), &vehicle_type);
	const VehicleType vehicle = static_cast<VehicleType>(vehicle_type);

	if (vehicle != VehicleType::Quadcopter
	    && vehicle != VehicleType::Hexacopter
	    && vehicle != VehicleType::FixedWing
	    && vehicle != VehicleType::TailsitterVTOL
	    && vehicle != VehicleType::StandardVTOL
	    && vehicle != VehicleType::DuctedFan) {
		PX4_ERR("terrain is not supported for SIH_VEHICLE_TYPE %" PRId32, vehicle_type);
		return false;
	}

	return _terrain->load(terrain_path);
}
#endif // __PX4_POSIX

int Sih::task_spawn(int argc, char *argv[])
{
	delete _terrain;
	_terrain = new Terrain{};

	if (_terrain == nullptr) {
		PX4_ERR("terrain alloc failed");
		return -ENOMEM;
	}

#if defined(__PX4_POSIX)

	if (!load_terrain(argc, argv)) {
		delete _terrain;
		_terrain = nullptr;
		return -1;
	}

#endif

	desc.task_id = px4_task_spawn_cmd("sih",
					  SCHED_DEFAULT,
					  SCHED_PRIORITY_MAX,
					  1560,
					  (px4_main_t)&run_trampoline,
					  (char *const *)argv);

	if (desc.task_id < 0) {
		desc.task_id = -1;
		return -errno;
	}

	return 0;
}

Sih *Sih::instantiate(int argc, char *argv[])
{
	Sih *instance = new Sih();

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
	}

	return instance;
}

int Sih::custom_command(int argc, char *argv[])
{
#if defined(__PX4_POSIX)
	Sih *sih = get_instance<Sih>(desc);

	if (!is_running(desc) || !sih) {
		return print_usage("not running");
	}

	if (argc >= 2 && !strcmp(argv[0], "orient")) {
		int request = ORIENT_NONE;

		if (!strcmp(argv[1], "off")) {
			request = ORIENT_OFF;

		} else if (!strcmp(argv[1], "all")) {
			request = ORIENT_ALL;

		} else {
			for (int side = 0; side < ORIENT_SIDE_COUNT; side++) {
				if (!strcmp(argv[1], orient_sides[side].name)) {
					request = side;
				}
			}

			if (request != ORIENT_NONE && argc >= 3) {
				if (strcmp(argv[2], "rotate") != 0) {
					return print_usage("unknown orient option");
				}

				request += ORIENT_ROTATE;
			}
		}

		if (request == ORIENT_NONE) {
			return print_usage("unknown side");
		}

		sih->_orient_request.store(request);
		return 0;
	}

#endif // __PX4_POSIX

	return print_usage("unknown command");
}

int Sih::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
This module provides a simulator for quadrotors and fixed-wings running fully
inside the hardware autopilot.

This simulator subscribes to "actuator_outputs" which are the actuator pwm
signals given by the control allocation module.

This simulator publishes the sensors signals corrupted with realistic noise
in order to incorporate the state estimator in the loop.
Built with `CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL` (default on POSIX), the IMU signals carry
white noise and a drifting bias independent of the loop rate, configured per IMU with the
`SIH_ACC<i>_*` and `SIH_GYR<i>_*` parameters.

### Implementation
The simulator implements the equations of motion using matrix algebra.
Quaternion representation is used for the attitude.
Forward Euler is used for integration.
Most of the variables are declared global in the .hpp file to avoid stack overflow.

### Examples
Pose the vehicle on the ground for accel and mag calibration (SITL only), sides named as the calibration names them.
With `rotate` it turns about the vertical with a tilt swing, as the mag calibration asks for:
$ simulator_sih orient left rotate

Each side in turn: 10 s still, then 10 s rotating, then level. This completes either calibration.
$ simulator_sih orient all

Level the vehicle and resume the flight dynamics:
$ simulator_sih orient off

)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("simulator_sih", "simulation");
    PRINT_MODULE_USAGE_COMMAND("start");
#if defined(__PX4_POSIX)
    PRINT_MODULE_USAGE_PARAM_STRING('t', nullptr, "<file>", "Terrain elevation GeoTIFF (DEM), SITL only", true);
    PRINT_MODULE_USAGE_COMMAND_DESCR("orient", "Pose the vehicle on the ground for calibration");
    PRINT_MODULE_USAGE_ARG("down|up|front|back|left|right|all|off", "Side facing down, every side in turn, or level", false);
    PRINT_MODULE_USAGE_ARG("rotate", "Rotate about the vertical", true);
#endif // __PX4_POSIX
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

    return 0;
}

extern "C" __EXPORT int simulator_sih_main(int argc, char *argv[])
{
	return ModuleBase::main(Sih::desc, argc, argv);
}
