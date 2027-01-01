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
 * @file sih.hpp
 * Simulator in Hardware
 *
 * @author Romain Chiappinelli      <romain.chiap@gmail.com>
 *
 * Coriolis g Corporation - January 2019
 */

/** The sensor signals reconstruction and noise levels are from [1]. The aerodynamic model is from [2].
 * The quaternion integration are from [3]. The tailsitter model is from [4]. The propeller models are from [5]
 * [1] Bulka E, and Nahon M, "Autonomous fixed-wing aerobatics: from theory to flight."
 *     In 2018 IEEE International Conference on Robotics and Automation (ICRA), pp. 6573-6580. IEEE, 2018.
 * [2] Khan W, supervised by Nahon M, "Dynamics modeling of agile fixed-wing unmanned aerial vehicles."
 *     McGill University (Canada), PhD thesis, 2016.
 * [3] Sveier A, Sjøberg AM, Egeland O. "Applied Runge–Kutta–Munthe-Kaas Integration for the Quaternion Kinematics."
 *     Journal of Guidance, Control, and Dynamics. 2019 Dec;42(12):2747-54.
 * [4] Chiappinelli R, supervised by Nahon M, "Modeling and control of a flying wing tailsitter unmanned aerial vehicle."
 *     McGill University (Canada), Masters Thesis, 2018.
 * [5] J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, and M.S. Selig 2026, UIUC Propeller Database,
 *     Vols 1-4, University of Illinois at Urbana-Champaign, Department of Aerospace Engineering, retrieved from https://m-selig.ae.illinois.edu/props/propDB.html.
 */
#pragma once

#include <mathlib/math/WhiteGaussianNoise.hpp>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_config.h>

#include <matrix/matrix/math.hpp>   // matrix, vectors, dcm, quaterions
#include "imu/SihImu.hpp"
#include <conversion/rotation.h>    // math::radians,
#include <lib/atmosphere/atmosphere.h>        // to get the physical constants
#include <drivers/drv_hrt.h>        // to get the real time
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/geo/geo.h>
#include <lib/lat_lon_alt/lat_lon_alt.hpp>
#include <lib/perf/perf_counter.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/airspeed.h>
#include <uORB/topics/actuator_outputs.h>
#include <lib/failure_injection/FailureInjection.hpp>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/failure_injection.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/ranging_beacon.h>

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
#include <sys/time.h>
#endif

#if defined(SIH_TERRAIN_DEM)
#include "terrain/TerrainDem.hpp"
using Terrain = TerrainDem;
#else
#include "terrain/TerrainFlat.hpp"
using Terrain = TerrainFlat;
#endif

using namespace time_literals;

class Sih : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	Sih();
	virtual ~Sih();

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int run_trampoline(int argc, char *argv[]);

	/** @see ModuleBase */
	static Sih *instantiate(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase::print_status() */
	int print_status() override;

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::run() */
	void run() override;

private:
	void parameters_updated();
	void updateFailureConfig();

	// simulated sensors
	SihImu *_imu[SihImu::MAX_INSTANCES] {}; // only SIH_IMU_COUNT constructed, see run()
	uint8_t _imu_count{0};
	PX4Rangefinder   _px4_rangefinder{10092548}; // 10092548: DRV_DIST_DEVTYPE_SIM, BUS: 0, ADDR: 0, TYPE: SIMULATION
	uORB::Publication<airspeed_s>            _airspeed_pub{ORB_ID(airspeed)};
	uORB::Publication<ranging_beacon_s>      _ranging_beacon_pub{ORB_ID(ranging_beacon)};
	uORB::Publication<esc_status_s>          _esc_status_pub{ORB_ID(esc_status)};
	uORB::Publication<sensor_optical_flow_s> _optical_flow_pub{ORB_ID(sensor_optical_flow)};

	// groundtruth
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_ground_truth_pub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	uORB::Publication<vehicle_attitude_s>         _attitude_ground_truth_pub{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_local_position_s>   _local_position_ground_truth_pub{ORB_ID(vehicle_local_position_groundtruth)};
	uORB::Publication<vehicle_global_position_s>  _global_position_ground_truth_pub{ORB_ID(vehicle_global_position_groundtruth)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _actuator_out_sub{ORB_ID(actuator_outputs_sim)};
	failure_injection::Config _failure_config;

	bool _airspeed_blocked{false};
	bool _distance_sensor_blocked{false};
	bool _optical_flow_blocked{false};
	uint16_t _stuck_motor_mask{0};

	// hard constants
	static constexpr uint16_t NUM_ACTUATORS_MAX = 9;
	static constexpr uint16_t NUM_DYN_THRUSTER = 2;		// number of dynamic thruster model with advance ratio

	// Ranging beacon simulation constants
	static constexpr uint8_t NUM_RANGING_BEACONS = 4;
	bool _beacons_configured{false};
	struct RangingBeaconConfig {
		double lat_deg;
		double lon_deg;
		float alt_m;
	};
	struct RangingBeaconOffset {
		float north_m;
		float east_m;
		float alt_offset_m;
	};
	// NED offsets from SIH_LOC_LAT0/LON0/H0, resolved once in init_variables()
	static constexpr RangingBeaconOffset RANGING_BEACON_OFFSETS[NUM_RANGING_BEACONS] = {
		{  5000.f,     0.f,  30.f},  // ~5 km North
		{     0.f, 10000.f,   0.f},  // ~10 km East
		{-20000.f, -15000.f, 110.f}, // ~20 km South-West
		{ 35000.f,  45000.f, 310.f}  // ~50 km North-East
	};
	RangingBeaconConfig _ranging_beacons[NUM_RANGING_BEACONS] {};

	// Distance sensor simulation constants
	// fraction of the measurement range above which the returned signal starts to get weaker
	static constexpr float DISTSNSR_QUALITY_DERATE = 0.8f;
	// out of range reading, this is based on lightware lw20 behaviour
	static constexpr float DISTSNSR_OUT_OF_RANGE = UINT16_MAX / 100.f;

	// Optical flow simulation constants, the values are taken from the PAW3902
	static constexpr float FLOW_MAX_RATE = 7.4f;   // maximum measurable angular flow rate [rad/s]
	static constexpr float FLOW_MIN_DISTANCE = 0.1f; // lower bound on the range scaling the flow [m]

	static constexpr float T1_C = 15.0f;                        // ground temperature in Celsius
	static constexpr float T1_K = T1_C - atmosphere::kAbsoluteNullCelsius;   // ground temperature in Kelvin
	static constexpr float TEMP_GRADIENT = -6.5f / 1000.0f;    // temperature gradient in degrees per metre
	// Aerodynamic coefficients
	static constexpr float RHO = 1.225f; 		// air density at sea level [kg/m^3]
	static constexpr float SPAN = 0.86f; 	// wing span [m]
	static constexpr float MAC = 0.21f; 	// wing mean aerodynamic chord [m]
	static constexpr float RP = 0.1f; 	// radius of the propeller [m]
	static constexpr float FLAP_MAX = M_PI_F / 12.0f; // 15 deg, maximum control surface deflection

	// Ducted fan sized after the flight logs of the 15001 airframe: hover at 25000 rpm and half the maximum thrust
	static constexpr float DF_RPM_MAX = 35400.f;
	static constexpr float DF_THRUST_CURVE = 0.6f; // thrust ratio = 0.6 u^2 + 0.4 u, fitted on the same logs (THR_MDL_FAC)
	static constexpr float DF_SERVO_TAU = 0.02f; // [s] vane servo time constant, faster than the fan spool-up (SIH_T_TAU)

	// read the motor signals outputted from the mixer
	void read_motors(const float dt);
	void publish_esc_status();
	uint8_t num_motors() const;
	// motor number (Motor1 = 0) driven by an actuator channel, or -1 for control surfaces and steering channels
	int motor_index_from_actuator(int actuator_index) const;

	// generate the motors thrust and torque in the body frame
	void generate_force_and_torques(const float dt);

	// apply the equations of motion of a rigid body and integrate one step
	void equations_of_motion(const float dt);

	// reconstruct the noisy sensor signals
	void reconstruct_sensors_signals(const hrt_abstime &time_now_us, const float dt);
	void send_airspeed(const hrt_abstime &time_now_us);
	void send_dist_snsr(const hrt_abstime &time_now_us);
	void accumulate_optical_flow(const float dt);
	void send_optical_flow(const hrt_abstime &time_now_us);
	void send_ranging_beacon(const hrt_abstime &time_now_us);

	void publish_ground_truth(const hrt_abstime &time_now_us);
	void generate_fw_aerodynamics(const float roll_cmd, const float pitch_cmd, const float yaw_cmd, const float thrust_for_prowash);
	void generate_ts_aerodynamics();
	void generate_rover_ackermann_dynamics(const float throttle_cmd, const float steering_cmd, const float dt);
	void generate_rover_differential_dynamics(const float right_cmd, const float left_cmd);
	void generate_ducted_fan_dynamics(const float dt);
	// ducted fan rotor speed relative to DF_RPM_MAX for a motor command in [0, 1]
	static float ducted_fan_rotor_speed_ratio(const float throttle);
	void sensor_step();

	void ecefToNed();

#if defined(__PX4_POSIX)
	// orient command: poses the vehicle on the ground for accel and mag calibration.
	// SITL only: Commander denies sensor calibration when SIH runs on flight controller hardware.
	void orient_update(const hrt_abstime &now);
	void orient_step(const hrt_abstime &now, const float dt);

	static constexpr int ORIENT_SIDE_COUNT = 6;
	static constexpr int ORIENT_NONE = -1;	// no request
	static constexpr int ORIENT_OFF = ORIENT_SIDE_COUNT;
	static constexpr int ORIENT_ALL = ORIENT_SIDE_COUNT + 1;
	static constexpr int ORIENT_ROTATE = 8;	// added to a side

	enum class OrientMode {Off, Hold, Rotate, AllSides, Leveling};

	px4::atomic_int _orient_request{ORIENT_NONE};	// set by the CLI, taken by the simulation loop
	OrientMode _orient_mode{OrientMode::Off};
	int _orient_side{0};
	hrt_abstime _orient_start{0};
	float _orient_yaw{0.f};	// heading kept while posing
#endif // __PX4_POSIX

	// distance from the vehicle to the terrain measured along the body down axis, NAN if the
	// body down axis does not point at the ground or nothing is hit within max_distance
	float ground_distance(float max_distance) const;

#if defined(__PX4_POSIX)
	// terrain from the start arguments: the -t DEM, flat without it
	// false (and print the reason) on error or if the vehicle type does not support terrain
	static bool load_terrain(int argc, char *argv[]);
#endif

	// created and loaded by task_spawn(), the SIH task stack is too small for the terrain libraries
	// heap allocated and deleted by ~Sih(): a static object would be destroyed by exit() while the SIH task still runs
	static inline Terrain *_terrain{nullptr};

#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	void lockstep_loop();
	int _lockstep_component{-1};
	uint64_t _current_simulation_time_us{0};
	float _achieved_speedup{0.f};
#endif

	void realtime_loop();

	px4_sem_t       _data_semaphore;
	hrt_call 	_timer_call{};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": cycle interval")};

	hrt_abstime _last_run{0};
	hrt_abstime _last_actuator_output_time{0};
	hrt_abstime _airspeed_time{0};
	hrt_abstime _dist_snsr_time{0};
	hrt_abstime _ranging_beacon_time{0};
	uint8_t _ranging_beacon_idx{0};

	// optical flow accumulation over one integration interval
	hrt_abstime _optical_flow_time{0};
	matrix::Vector2f _optical_flow_integral{};
	float _optical_flow_dt{0.f};
	bool _optical_flow_tracking{true};
	uint32_t _optical_flow_device_id{0};

	bool _grounded{true}; // whether the vehicle is on the ground

	// Quantities in body frame (FRD)
	matrix::Vector3f _T_B{};  // thrust force [N]
	matrix::Vector3f _Mt_B{}; // thruster moments [Nm]
	matrix::Vector3f _Ma_B{}; // aerodynamic moments [Nm]
	matrix::Vector3f _w_B{};  // body rates in body frame [rad/s]
	matrix::Vector3f _v_B{};  // body frame velocity [m/s]

	// Quantities in local navigation frame (NED, body-fixed)
	matrix::Vector3f _v_N{};          // velocity [m/s]
	matrix::Vector3f _v_N_dot{};      // time derivative of velocity [m/s^2]
	matrix::Vector3f _v_wind_N{};     // wind velocity [m/s]
	matrix::Vector3f _v_apparent_N{}; // vehicle velocity relative to the air [m/s]

	// Quantities in Earth-centered-Earth-fixed coordinates
	matrix::Vector3f _Fa_E{};             // aerodynamic force [N]
	matrix::Vector3d _p_E{};              // position [m]
	matrix::Vector3f _v_E{};              // velocity [m/s]
	matrix::Vector3f _v_E_dot{};          // time derivative of velocity [m/s^2]
	matrix::Vector3f _specific_force_E{}; // acceleration except gravity (for IMU) [m/s^2]

	// Frame conversion
	matrix::Quatf _q_E{}; // Attitude quaternion (rotation from body to ECEF frame)
	matrix::Quatf _q{};   // Attitude quaternion (rotation from body to local navigation frame)
	matrix::Dcmf _R_N2E;  // Rotation matrix from local navigation to ECEF frame

	LatLonAlt _lla{};
	matrix::Vector3f _lpos{};  // position in a local tangent-plane frame [m]

	float _u[NUM_ACTUATORS_MAX] {}; // thruster signals
	hrt_abstime _motor_start_time[NUM_ACTUATORS_MAX] {}; // when a stopped motor was commanded to run, 0 if not starting
	float       _T[NUM_DYN_THRUSTER] {};         // thruster forces (N)
	float       _Q[NUM_DYN_THRUSTER] {};         // thruster torque (Nm)
	Thruster    _thruster[NUM_DYN_THRUSTER] {};	// thruster objects
	float _ducted_fan_rotor_speed{0.f}; // [rad/s]

	// The ducted fan can only fly with the thrust vectoring airframe of the control allocator
#if defined(CONFIG_CONTROL_ALLOCATOR_THRUST_VECTORING)
	static constexpr bool DUCTED_FAN_SUPPORTED = true;
#else
	static constexpr bool DUCTED_FAN_SUPPORTED = false;
#endif // CONFIG_CONTROL_ALLOCATOR_THRUST_VECTORING

	// numbering dependent on parameter SIH_VEHICLE_TYPE
	enum class VehicleType {Quadcopter, FixedWing, TailsitterVTOL, StandardVTOL, Hexacopter, RoverAckermann, RoverDifferential, DuctedFan,
				First = Quadcopter, Last = DUCTED_FAN_SUPPORTED ? DuctedFan : RoverDifferential
			       };
	VehicleType _vehicle = VehicleType::Quadcopter;
	bool is_ducted_fan() const { return DUCTED_FAN_SUPPORTED && _vehicle == VehicleType::DuctedFan; }

	// aerodynamic segments for the fixedwing
	AeroSeg _wing_l = AeroSeg(SPAN / 2.0f, MAC, -4.0f, matrix::Vector3f(0.0f, -SPAN / 4.0f, 0.0f), 3.0f,
				  SPAN / MAC, MAC / 3.0f);
	AeroSeg _wing_r = AeroSeg(SPAN / 2.0f, MAC, -4.0f, matrix::Vector3f(0.0f, SPAN / 4.0f, 0.0f), -3.0f,
				  SPAN / MAC, MAC / 3.0f);
	AeroSeg _tailplane = AeroSeg(0.3f, 0.1f, 0.0f, matrix::Vector3f(-0.4f, 0.0f, 0.0f), 0.0f, -1.0f, 0.05f, RP);
	AeroSeg _fin = AeroSeg(0.25, 0.18, 0.0f, matrix::Vector3f(-0.45f, 0.0f, -0.1f), -90.0f, -1.0f, 0.12f, RP);
	AeroSeg _fuselage = AeroSeg(0.2, 0.8, 0.0f, matrix::Vector3f(0.0f, 0.0f, 0.0f), -90.0f);

	// aerodynamic segments for the tailsitter
	static constexpr const int NB_TS_SEG = 11;
	static constexpr const float TS_AR = 3.13f;
	static constexpr const float TS_CM = 0.115f;	// longitudinal position of the CM from trailing edge
	static constexpr const float TS_RP = 0.0625f;	// propeller radius [m]
	static constexpr const float TS_DEF_MAX = math::radians(39.0f); 	// max deflection
	matrix::Dcmf _R_S2B = matrix::Dcmf(matrix::Eulerf(0.0f, math::radians(90.0f), 0.0f)); // segment to body 90 deg pitch
	AeroSeg _ts[NB_TS_SEG] = {
		AeroSeg(0.0225f, 0.110f, 0.0f, matrix::Vector3f(0.083f - TS_CM, -0.239f, 0.0f), 0.0f, TS_AR),
		AeroSeg(0.0383f, 0.125f, 0.0f, matrix::Vector3f(0.094f - TS_CM, -0.208f, 0.0f), 0.0f, TS_AR, 0.063f),
		// AeroSeg(0.0884f, 0.148f, 0.0f, matrix::Vector3f(0.111f-TS_CM, -0.143f, 0.0f), 0.0f, TS_AR, 0.063f, TS_RP),
		AeroSeg(0.0884f, 0.085f, 0.0f, matrix::Vector3f(0.158f - TS_CM, -0.143f, 0.0f), 0.0f, TS_AR),
		AeroSeg(0.0884f, 0.063f, 0.0f, matrix::Vector3f(0.047f - TS_CM, -0.143f, 0.0f), 0.0f, TS_AR, 0.063f, TS_RP),
		AeroSeg(0.0633f, 0.176f, 0.0f, matrix::Vector3f(0.132f - TS_CM, -0.068f, 0.0f), 0.0f, TS_AR, 0.063f),
		AeroSeg(0.0750f, 0.231f, 0.0f, matrix::Vector3f(0.173f - TS_CM,  0.000f, 0.0f), 0.0f, TS_AR),
		AeroSeg(0.0633f, 0.176f, 0.0f, matrix::Vector3f(0.132f - TS_CM,  0.068f, 0.0f), 0.0f, TS_AR, 0.063f),
		// AeroSeg(0.0884f, 0.148f, 0.0f, matrix::Vector3f(0.111f-TS_CM,  0.143f, 0.0f), 0.0f, TS_AR, 0.063f, TS_RP),
		AeroSeg(0.0884f, 0.085f, 0.0f, matrix::Vector3f(0.158f - TS_CM,  0.143f, 0.0f), 0.0f, TS_AR),
		AeroSeg(0.0884f, 0.063f, 0.0f, matrix::Vector3f(0.047f - TS_CM,  0.143f, 0.0f), 0.0f, TS_AR, 0.063f, TS_RP),
		AeroSeg(0.0383f, 0.125f, 0.0f, matrix::Vector3f(0.094f - TS_CM,  0.208f, 0.0f), 0.0f, TS_AR, 0.063f),
		AeroSeg(0.0225f, 0.110f, 0.0f, matrix::Vector3f(0.083f - TS_CM,  0.239f, 0.0f), 0.0f, TS_AR)
	};

	// parameters
	MapProjection _lpos_ref{};
	float _lpos_ref_alt;
	float _ground_alt{0.f};  // ground altitude below the vehicle [m AMSL]
	float _MASS, _T_MAX, _Q_MAX, _L_ROLL, _L_PITCH, _KDV, _KDW, _T_TAU, _T_START, _F_T_MAX, _F_Q_MAX;
	matrix::Matrix3f _I;    // vehicle inertia matrix
	matrix::Matrix3f _Im1;  // inverse of the inertia matrix

	float _distance_snsr_min, _distance_snsr_max, _distance_snsr_override, _distance_snsr_noise;
	hrt_abstime _optical_flow_interval_us{20_ms};

	esc_status_s _esc_status{};

	// parameters defined in sih_params.c
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::IMU_GYRO_RATEMAX>) _param_imu_gyro_ratemax,
		(ParamInt<px4::params::IMU_INTEG_RATE>) _param_imu_integ_rate,
		(ParamFloat<px4::params::SIH_MASS>) _param_sih_mass,
		(ParamFloat<px4::params::SIH_IXX>) _param_sih_ixx,
		(ParamFloat<px4::params::SIH_IYY>) _param_sih_iyy,
		(ParamFloat<px4::params::SIH_IZZ>) _param_sih_izz,
		(ParamFloat<px4::params::SIH_IXY>) _param_sih_ixy,
		(ParamFloat<px4::params::SIH_IXZ>) _param_sih_ixz,
		(ParamFloat<px4::params::SIH_IYZ>) _param_sih_iyz,
		(ParamFloat<px4::params::SIH_T_MAX>) _param_sih_t_max,
		(ParamFloat<px4::params::SIH_Q_MAX>) _param_sih_q_max,
		(ParamFloat<px4::params::SIH_L_ROLL>) _param_sih_l_roll,
		(ParamFloat<px4::params::SIH_L_PITCH>) _param_sih_l_pitch,
		(ParamFloat<px4::params::SIH_KDV>) _param_sih_kdv,
		(ParamFloat<px4::params::SIH_KDW>) _param_sih_kdw,
		(ParamFloat<px4::params::SIH_LOC_LAT0>) _param_sih_loc_lat0,
		(ParamFloat<px4::params::SIH_LOC_LON0>) _param_sih_loc_lon0,
		(ParamFloat<px4::params::SIH_LOC_H0>) _param_sih_loc_h0,
		(ParamFloat<px4::params::SIH_LOC_YAW0>) _param_sih_loc_yaw0,
		(ParamInt<px4::params::SIH_DISTSNSR_EN>) _param_sih_distsnsr_en,
		(ParamFloat<px4::params::SIH_DISTSNSR_MIN>) _param_sih_distsnsr_min,
		(ParamFloat<px4::params::SIH_DISTSNSR_MAX>) _param_sih_distsnsr_max,
		(ParamFloat<px4::params::SIH_DISTSNSR_OVR>) _param_sih_distsnsr_ovr,
		(ParamFloat<px4::params::SIH_DISTSNSR_NOI>) _param_sih_distsnsr_noi,
		(ParamInt<px4::params::SIH_OF_EN>) _param_sih_of_en,
		(ParamFloat<px4::params::SIH_OF_RATE>) _param_sih_of_rate,
		(ParamFloat<px4::params::SIH_OF_NOISE>) _param_sih_of_noise,
		(ParamFloat<px4::params::SIH_OF_H_MAX>) _param_sih_of_h_max,
		(ParamFloat<px4::params::SIH_T_TAU>) _param_sih_t_tau,
		(ParamFloat<px4::params::SIH_T_START>) _param_sih_t_start,
		// forward propeller
		(ParamFloat<px4::params::SIH_F_T_MAX>) _param_sih_f_t_max,
		(ParamFloat<px4::params::SIH_F_Q_MAX>) _param_sih_f_q_max,
		(ParamFloat<px4::params::SIH_F_CT0>) _param_sih_f_ct0,
		(ParamFloat<px4::params::SIH_F_CT1>) _param_sih_f_ct1,
		(ParamFloat<px4::params::SIH_F_CT2>) _param_sih_f_ct2,
		(ParamFloat<px4::params::SIH_F_CP0>) _param_sih_f_cp0,
		(ParamFloat<px4::params::SIH_F_CP1>) _param_sih_f_cp1,
		(ParamFloat<px4::params::SIH_F_CP2>) _param_sih_f_cp2,
		(ParamFloat<px4::params::SIH_F_DIA_INCH>) _param_sih_f_dia_inch,
		(ParamFloat<px4::params::SIH_F_RPM_MAX>) _param_sih_f_rpm_max,
		(ParamInt<px4::params::BAT1_SOURCE>) _param_bat1_source,
		(ParamInt<px4::params::SIH_VEHICLE_TYPE>) _param_sih_vehicle_type,
		(ParamInt<px4::params::SIH_IMU_COUNT>) _param_sih_imu_count,
		(ParamFloat<px4::params::SIH_WIND_N>) _param_sih_wind_n,
		(ParamFloat<px4::params::SIH_WIND_E>) _param_sih_wind_e,
		(ParamFloat<px4::params::SIH_PLAT_VN>) _param_sih_plat_vn,
		(ParamFloat<px4::params::SIH_RNGBC_NOISE>) _param_sih_rngbc_noise
	)
};
