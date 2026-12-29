/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file messages.hpp
 *
 * PX4's topics as a simulation uses them: the fields that it needs, with their names in PX4's .msg files. `fields` describes the
 * struct in the words of a ULog file. A program can write its own struct for any other topic in the same way, unless its .msg file
 * has other messages in it.
 *
 * Every field here has to exist in PX4, otherwise start() refuses and names it. Fields that PX4 has and that are missing here are 0
 * when a program writes the topic. A message without a timestamp gets the time of the step. A timestamp_sample of 0 stands for it, too.
 *
 * A new field goes to the end of its struct, because programs fill them by position, as the one in px4_sitl.hpp does.
 */
#pragma once

#include "px4_sitl.hpp"

#include <limits>

namespace px4_sitl
{

/** The device IDs that PX4's SITL parameters know as calibrated. A second or third sensor of a kind needs the next one */
constexpr uint32_t IMU_ID[3] {1310988, 1310996, 1311004};
constexpr uint32_t MAGNETOMETER_ID[2] {197388, 197644};
constexpr uint32_t BAROMETER_ID[2] {6620172, 6620428};
constexpr uint32_t GNSS_ID{11468804};
constexpr uint32_t AIRSPEED_ID{1377548};
constexpr uint32_t DISTANCE_SENSOR_ID{10092548};

/** For a number that nobody has measured. PX4 would take 0 for a measurement */
constexpr float UNKNOWN{std::numeric_limits<float>::quiet_NaN()};

// ------------------------------------------------------------------ sensors. Add noise: PX4 takes a sensor that never changes for broken

/** One sample or up to 8 in a step, each with a later timestamp_sample. More of them go into SensorAccelFifo */
struct SensorAccel {
	uint64_t timestamp_sample{}; ///< [us] simulated time
	float x{}, y{}, z{};         ///< [m/s^2] specific force, body: (0, 0, -9.81) on level ground
	float temperature{20.f};     ///< [degC]
	uint32_t device_id{IMU_ID[0]};
	uint32_t error_count{};

	static constexpr char topic[] = "sensor_accel";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;float x;float y;float z;float temperature;uint32_t device_id;uint32_t error_count;";
};

/** One sample in a step. PX4 takes up to 8, as from SensorAccel, only if the step is not longer than 1 / IMU_INTEG_RATE, 4 ms in a
 * simulation. For longer steps use SensorGyroFifo, or set the parameter: 62 Hz for steps of 16 ms */
struct SensorGyro {
	uint64_t timestamp_sample{}; ///< [us] simulated time
	float x{}, y{}, z{};         ///< [rad/s] body
	float temperature{20.f};     ///< [degC]
	uint32_t device_id{IMU_ID[0]};
	uint32_t error_count{};

	static constexpr char topic[] = "sensor_gyro";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;float x;float y;float z;float temperature;uint32_t device_id;uint32_t error_count;";
};

/** Up to 32 raw samples in one step, in place of SensorAccel, for an IMU that is faster than the steps */
struct SensorAccelFifo {
	uint64_t timestamp_sample{}; ///< [us] of the last sample
	uint32_t device_id{IMU_ID[0]};
	float dt{};                  ///< [us] from sample to sample. The program has to set it, and the scale
	float scale{};               ///< [m/s^2] of one count
	int16_t x[32] {}, y[32] {}, z[32] {}; ///< body
	uint8_t samples{};           ///< how many of the 32 are used
	uint8_t _padding0[3] {};

	static constexpr char topic[] = "sensor_accel_fifo";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;uint32_t device_id;float dt;float scale;int16_t[32] x;int16_t[32] y;int16_t[32] z;uint8_t samples;uint8_t[3] _padding0;";
};

struct SensorGyroFifo {
	uint64_t timestamp_sample{}; ///< [us] of the last sample
	uint32_t device_id{IMU_ID[0]};
	float dt{};                  ///< [us] from sample to sample. The program has to set it, and the scale
	float scale{};               ///< [rad/s] of one count
	int16_t x[32] {}, y[32] {}, z[32] {}; ///< body
	uint8_t samples{};           ///< how many of the 32 are used
	uint8_t _padding0[3] {};

	static constexpr char topic[] = "sensor_gyro_fifo";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;uint32_t device_id;float dt;float scale;int16_t[32] x;int16_t[32] y;int16_t[32] z;uint8_t samples;uint8_t[3] _padding0;";
};

struct SensorMag {
	uint64_t timestamp_sample{}; ///< [us] simulated time
	float x{}, y{}, z{};         ///< [gauss] body
	float temperature{20.f};     ///< [degC]
	uint32_t device_id{MAGNETOMETER_ID[0]};
	uint32_t error_count{};

	static constexpr char topic[] = "sensor_mag";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;float x;float y;float z;float temperature;uint32_t device_id;uint32_t error_count;";
};

struct SensorBaro {
	uint64_t timestamp_sample{}; ///< [us] simulated time
	float pressure{};            ///< [Pa] static, 101325 at sea level
	float temperature{20.f};     ///< [degC]
	uint32_t device_id{BAROMETER_ID[0]};
	uint32_t error_count{};

	static constexpr char topic[] = "sensor_baro";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] = "uint64_t timestamp_sample;float pressure;float temperature;uint32_t device_id;uint32_t error_count;";
};

struct SensorGnss {
	uint64_t timestamp_sample{}; ///< [us] simulated time of the measurement. 0: unknown, PX4 then assumes the delay SENS_GNSS0_DELAY
	double latitude{}, longitude{};             ///< [deg]
	double altitude_msl{}, altitude_ellipsoid{}; ///< [m] above mean sea level, above the WGS84 ellipsoid
	float ground_speed{};                       ///< [m/s]
	float vel_north{}, vel_east{}, vel_down{};  ///< [m/s]
	float course{};                             ///< [rad] of the velocity, from north, clockwise
	float speed_accuracy{.25f};                 ///< [m/s]
	float course_accuracy{.5f};                 ///< [rad]
	float eph{.3f}, epv{.4f};                   ///< [m] accuracy, horizontal and vertical
	float hdop{.8f}, vdop{.9f};
	uint32_t device_id{GNSS_ID};
	uint8_t fix_type{3};                        ///< 3: position in three dimensions
	uint8_t satellites_used{12};
	bool vel_ned_valid{true};
	uint8_t _padding0[5] {};

	static constexpr char topic[] = "sensor_gnss";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;double latitude;double longitude;double altitude_msl;double altitude_ellipsoid;float ground_speed;"
		"float vel_north;float vel_east;float vel_down;float course;float speed_accuracy;float course_accuracy;float eph;float epv;float hdop;float vdop;"
		"uint32_t device_id;uint8_t fix_type;uint8_t satellites_used;bool vel_ned_valid;uint8_t[5] _padding0;";
};

/** Airspeed */
struct DifferentialPressure {
	uint64_t timestamp_sample{};      ///< [us] simulated time
	float differential_pressure_pa{}; ///< [Pa] of the pitot tube
	float temperature{20.f};          ///< [degC] of the air
	uint32_t device_id{AIRSPEED_ID};
	uint32_t error_count{};

	static constexpr char topic[] = "differential_pressure";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;float differential_pressure_pa;float temperature;uint32_t device_id;uint32_t error_count;";
};

struct DistanceSensor {
	float current_distance{}, min_distance{.1f}, max_distance{50.f}; ///< [m] along the axis of the sensor
	float variance{};           ///< [m^2]
	float h_fov{}, v_fov{};     ///< [rad]
	uint32_t device_id{DISTANCE_SENSOR_ID};
	int8_t signal_quality{100}; ///< [%] 0: invalid, -1: unknown
	uint8_t type{0};            ///< 0: laser
	uint8_t orientation{25};    ///< 25: down
	uint8_t _padding0{};

	static constexpr char topic[] = "distance_sensor";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"float current_distance;float min_distance;float max_distance;float variance;float h_fov;float v_fov;uint32_t device_id;"
		"int8_t signal_quality;uint8_t type;uint8_t orientation;uint8_t[1] _padding0;";
};

/** Position and attitude from cameras or motion capture. PX4 does not use what stays UNKNOWN */
struct VehicleOdometry {
	uint64_t timestamp_sample{};                              ///< [us] simulated time
	float position[3] {UNKNOWN, UNKNOWN, UNKNOWN};            ///< [m] world
	float q[4] {UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN};          ///< from body to world: w, x, y, z
	float velocity[3] {UNKNOWN, UNKNOWN, UNKNOWN};            ///< [m/s] world
	float angular_velocity[3] {UNKNOWN, UNKNOWN, UNKNOWN};    ///< [rad/s] body
	float position_variance[3] {UNKNOWN, UNKNOWN, UNKNOWN};
	float orientation_variance[3] {UNKNOWN, UNKNOWN, UNKNOWN};
	float velocity_variance[3] {UNKNOWN, UNKNOWN, UNKNOWN};
	uint8_t pose_frame{1};                                    ///< of the world. 1: NED, 2: down is right, and north unknown
	uint8_t velocity_frame{1};                                ///< the same, and 3: body
	uint8_t _padding0[6] {};

	static constexpr char topic[] = "vehicle_visual_odometry";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] = "uint64_t timestamp_sample;float[3] position;float[4] q;float[3] velocity;float[3] angular_velocity;"
					 "float[3] position_variance;float[3] orientation_variance;float[3] velocity_variance;uint8_t pose_frame;uint8_t velocity_frame;uint8_t[6] _padding0;";
};

/** The sticks of a gamepad or a transmitter that the program reads, -1 to 1. PX4 SITL listens only to those of a ground station, until
 * the parameter COM_RC_IN_MODE says something else: with "PX4_PARAM_COM_RC_IN_MODE=2" in Options::environment to both */
struct ManualControl {
	uint64_t timestamp_sample{};  ///< [us] simulated time
	float roll{}, pitch{}, yaw{}; ///< to the right, forward, clockwise
	float throttle{};             ///< up
	float flaps{UNKNOWN};
	float aux1{UNKNOWN}, aux2{UNKNOWN}, aux3{UNKNOWN}, aux4{UNKNOWN}, aux5{UNKNOWN}, aux6{UNKNOWN};
	uint16_t buttons{};
	bool valid{true};
	uint8_t data_source{1};       ///< 1: a transmitter

	static constexpr char topic[] = "manual_control_input";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] =
		"uint64_t timestamp_sample;float roll;float pitch;float yaw;float throttle;float flaps;float aux1;float aux2;float aux3;"
		"float aux4;float aux5;float aux6;uint16_t buttons;bool valid;uint8_t data_source;";
};

// ------------------------------------------------------------------ what PX4 does and believes

/** After each step. output[n] is what the airframe has put on MAIN n + 1, see PWM_MAIN_FUNC1 and so on. All are 0 while disarmed.
 * A motor: 0 to 1 of its full thrust, or -1 to 1 if it can turn backwards. The thrust is proportional to the number.
 * A control surface: -1 to 1 of its deflection. Positive is the trailing edge up, for a rudder to the right.
 * The rotors of none_iris, [m] forward and right of the centre, and how they turn as seen from above. In another order it flips over
 * at takeoff:
 *     output[0] front right  0.1515,  0.245   counterclockwise     output[1] rear left  -0.1515, -0.1875  counterclockwise
 *     output[2] front left   0.1515, -0.245   clockwise            output[3] rear right -0.1515,  0.1875  clockwise
 * For another vehicle: "PX4_PARAM_CA_ROTOR0_PX=0.2" and so on in Options::environment, or an airframe of its own */
struct ActuatorOutputs {
	uint64_t timestamp{}; ///< [us] simulated time
	float output[16] {};

	static constexpr char topic[] = "actuator_outputs_sim";
	static constexpr char fields[] = "uint64_t timestamp;float[16] output;";
};

struct VehicleStatus {
	uint64_t timestamp{};          ///< [us] simulated time
	uint8_t arming_state{};        ///< 1: disarmed, 2: ARMED
	uint8_t nav_state{};           ///< the active mode, such as AUTO_LAND. All of them: vehicle_status_s::NAVIGATION_STATE_*
	uint8_t vehicle_type{};        ///< 1: multicopter, 2: plane
	bool failsafe{};
	bool pre_flight_checks_pass{}; ///< PX4 can arm
	bool in_transition_mode{};     ///< a VTOL between hover and forward flight
	uint8_t _padding0[2] {};

	static constexpr uint8_t ARMED = 2, AUTO_LAND = 18;

	static constexpr char topic[] = "vehicle_status";
	static constexpr char fields[] =
		"uint64_t timestamp;uint8_t arming_state;uint8_t nav_state;uint8_t vehicle_type;bool failsafe;bool pre_flight_checks_pass;"
		"bool in_transition_mode;uint8_t[2] _padding0;";
};

/** Also as ground truth for PX4's log: writer<VehicleAttitude>("vehicle_attitude_groundtruth"). The same for the next three */
struct VehicleAttitude {
	uint64_t timestamp{};           ///< [us] simulated time
	float q[4] {1.f, 0.f, 0.f, 0.f}; ///< from body to world: w, x, y, z

	static constexpr char topic[] = "vehicle_attitude";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] = "uint64_t timestamp;float[4] q;";
};

struct VehicleAngularVelocity {
	uint64_t timestamp{}; ///< [us] simulated time
	float xyz[3] {};      ///< [rad/s] body
	uint8_t _padding0[4] {};

	static constexpr char topic[] = "vehicle_angular_velocity";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] = "uint64_t timestamp;float[3] xyz;uint8_t[4] _padding0;";
};

struct VehicleLocalPosition {
	uint64_t timestamp{};        ///< [us] simulated time
	double ref_lat{}, ref_lon{}; ///< [deg] where x and y are 0
	float ref_alt{};             ///< [m] above mean sea level, where z is 0
	float x{}, y{}, z{};         ///< [m] world
	float vx{}, vy{}, vz{};      ///< [m/s] world
	float ax{}, ay{}, az{};      ///< [m/s^2] world
	float heading{};             ///< [rad] of the nose, from north, clockwise
	bool xy_valid{}, z_valid{}, v_xy_valid{}, v_z_valid{};
	bool xy_global{}, z_global{};
	uint8_t _padding0[2] {};
	uint8_t _padding1[4] {};

	static constexpr char topic[] = "vehicle_local_position";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] =
		"uint64_t timestamp;double ref_lat;double ref_lon;float ref_alt;float x;float y;float z;float vx;float vy;float vz;float ax;float ay;float az;"
		"float heading;bool xy_valid;bool z_valid;bool v_xy_valid;bool v_z_valid;bool xy_global;bool z_global;uint8_t[2] _padding0;uint8_t[4] _padding1;";
};

struct VehicleGlobalPosition {
	uint64_t timestamp{};  ///< [us] simulated time
	double lat{}, lon{};   ///< [deg]
	float alt{};           ///< [m] above mean sea level
	float eph{}, epv{};    ///< [m] standard deviation
	uint8_t _padding0[4] {};

	static constexpr char topic[] = "vehicle_global_position";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] = "uint64_t timestamp;double lat;double lon;float alt;float eph;float epv;uint8_t[4] _padding0;";
};

struct VehicleLandDetected {
	uint64_t timestamp{}; ///< [us] simulated time
	bool landed{};
	bool ground_contact{};
	bool freefall{};
	uint8_t _padding0[5] {};

	static constexpr char topic[] = "vehicle_land_detected";
	static constexpr char fields[] = "uint64_t timestamp;bool landed;bool ground_contact;bool freefall;uint8_t[5] _padding0;";
};

struct VtolVehicleStatus {
	uint64_t timestamp{};         ///< [us] simulated time
	uint8_t vehicle_vtol_state{}; ///< 1: to forward flight, 2: to hover, 3: hover, 4: forward flight
	uint8_t _padding0[7] {};

	static constexpr char topic[] = "vtol_vehicle_status";
	static constexpr char fields[] = "uint64_t timestamp;uint8_t vehicle_vtol_state;uint8_t[7] _padding0;";
};

/** The lines of PX4's log */
struct LogMessage {
	uint64_t timestamp{};  ///< [us] simulated time
	uint8_t severity{};    ///< 3: error, 4: warning, 6: information
	char text[127] {};

	static constexpr char topic[] = "log_message";
	static constexpr char fields[] = "uint64_t timestamp;uint8_t severity;char[127] text;";
};

// ------------------------------------------------------------------ for programs without a ground station, such as tests

/** What a ground station tells PX4. target_system is missing here, so it is 0, which means every vehicle. If a program has it in a
 * struct of its own, it has to be Options::instance + 1: PX4 ignores a command for somebody else without a word */
struct VehicleCommand {
	double param5{static_cast<double>(UNKNOWN)}, param6{static_cast<double>(UNKNOWN)}; ///< for most commands: latitude and longitude [deg]
	float param1{UNKNOWN}, param2{UNKNOWN}, param3{UNKNOWN}, param4{UNKNOWN};          ///< leave those UNKNOWN that a command does not use
	float param7{UNKNOWN};                                                             ///< for most commands: altitude [m]. 0 is sea level
	uint32_t command{};
	bool from_external{true};
	uint8_t _padding0[7] {};

	static constexpr uint32_t LAND = 21, TAKE_OFF = 22, ARM = 400; ///< some of them, vehicle_command_s::VEHICLE_CMD_* are all

	static constexpr char topic[] = "vehicle_command";
	static constexpr Access access = Access::Write;
	static constexpr char fields[] =
		"double param5;double param6;float param1;float param2;float param3;float param4;float param7;uint32_t command;"
		"bool from_external;uint8_t[7] _padding0;";
};

struct VehicleCommandAck {
	uint32_t command{};
	uint8_t result{}; ///< 0: accepted
	uint8_t _padding0[3] {};

	static constexpr char topic[] = "vehicle_command_ack";
	static constexpr char fields[] = "uint32_t command;uint8_t result;uint8_t[3] _padding0;";
};

} // namespace px4_sitl
