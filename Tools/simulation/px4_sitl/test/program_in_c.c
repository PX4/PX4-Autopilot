/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file program_in_c.c
 *
 * The program at the top of px4_sitl.hpp in C, with a command to take off in place of a ground station. Its vehicle only goes up and down.
 */

#include "vehicle.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

struct imu { float x, y, z, temperature; uint32_t device_id; }; /* accelerometer, gyro and magnetometer look the same */
struct baro { float pressure, temperature; uint32_t device_id; };
struct gnss {
	double latitude, longitude, altitude_msl, altitude_ellipsoid;
	float vel_down, eph, epv, hdop, vdop, speed_accuracy;
	uint32_t device_id;
	uint8_t fix_type, satellites_used;
	bool vel_ned_valid;
	uint8_t padding[1];
};
struct command { double param5, param6; float param1, param2, param3, param4, param7; uint32_t command; bool from_external; uint8_t padding[7]; };
struct outputs { float output[16]; };
struct status { uint8_t arming_state; bool pre_flight_checks_pass; };

static const char IMU[] = "float x;float y;float z;float temperature;uint32_t device_id;";
static const char BARO[] = "float pressure;float temperature;uint32_t device_id;";
static const char GNSS[] =
	"double latitude;double longitude;double altitude_msl;double altitude_ellipsoid;float vel_down;float eph;float epv;float hdop;"
	"float vdop;float speed_accuracy;uint32_t device_id;uint8_t fix_type;uint8_t satellites_used;bool vel_ned_valid;uint8_t[1] _padding0;";
static const char COMMAND[] =
	"double param5;double param6;float param1;float param2;float param3;float param4;float param7;uint32_t command;bool from_external;"
	"uint8_t[7] _padding0;";

static float noise(float size) { return size * ((float)rand() / (float)RAND_MAX - .5f); }

static void send(Vehicle *vehicle, int topic, uint32_t number, float param1)
{
	const struct command command = {NAN, NAN, param1, NAN, NAN, NAN, NAN, number, true, {0}};
	vehicle_write(vehicle, topic, &command);
}

int main(int argc, char **argv)
{
	if (argc != 3) {
		printf("program_in_c PX4 FOLDER\n");
		return 1;
	}

	Vehicle *const vehicle = vehicle_create();
	const int accel = vehicle_add_topic(vehicle, "sensor_accel", 'i', IMU, sizeof(struct imu));
	const int gyro = vehicle_add_topic(vehicle, "sensor_gyro", 'i', IMU, sizeof(struct imu));
	const int mag = vehicle_add_topic(vehicle, "sensor_mag", 'i', IMU, sizeof(struct imu));
	const int baro = vehicle_add_topic(vehicle, "sensor_baro", 'i', BARO, sizeof(struct baro));
	const int gnss = vehicle_add_topic(vehicle, "sensor_gnss", 'i', GNSS, sizeof(struct gnss));
	const int command = vehicle_add_topic(vehicle, "vehicle_command", 'w', COMMAND, sizeof(struct command));
	const int outputs = vehicle_add_topic(vehicle, "actuator_outputs_sim", 'r', "float[16] output;", sizeof(struct outputs));
	const int status = vehicle_add_topic(vehicle, "vehicle_status", 'r', "uint8_t arming_state;bool pre_flight_checks_pass;",
					     sizeof(struct status));

	int result = vehicle_start(vehicle, argv[1], argv[2]);
	float height = 0.f, speed = 0.f, highest = 0.f;

	for (uint64_t time = 4000; result == VEHICLE_OK && time < 30000000 && highest < 2.f; time += 4000) {
		const float *const output = ((const struct outputs *)vehicle_latest(vehicle, outputs))->output;
		const struct status *const now = vehicle_latest(vehicle, status);
		const float lift = 4.9f * (output[0] + output[1] + output[2] + output[3]); /* [m/s^2], half throttle carries the vehicle */
		speed = (height > 0.f || lift > 9.8f) ? speed + (lift - 9.8f) * .004f : 0.f;
		height = fmaxf(height + speed * .004f, 0.f);
		highest = fmaxf(highest, height);

		const struct imu force = {noise(.1f), noise(.1f), noise(.1f) - (height > 0.f ? lift : 9.8f), 20.f, 1310988};
		const struct imu rate = {noise(.01f), noise(.01f), noise(.01f), 20.f, 1310988};
		vehicle_write(vehicle, accel, &force);
		vehicle_write(vehicle, gyro, &rate);

		if (time % 20000 == 0) {
			const struct imu field = {.215f + noise(.002f), .008f + noise(.002f), .427f + noise(.002f), 20.f, 197388};
			const struct baro pressure = {95600.f - 11.4f * height + noise(2.f), 20.f, 6620172};
			vehicle_write(vehicle, mag, &field);
			vehicle_write(vehicle, baro, &pressure);
		}

		if (time % 100000 == 0) {
			const struct gnss position = {47.397742, 8.545594, 488. + height, 488. + height, -speed, .3f, .4f, .8f, .9f, .25f, 11468804, 3, 12, true, {0}};
			vehicle_write(vehicle, gnss, &position);
		}

		if (time % 1000000 == 0 && now->pre_flight_checks_pass) { send(vehicle, command, 22, NAN); } /* take off */

		if (time % 1000000 == 500000 && now->pre_flight_checks_pass) { send(vehicle, command, 400, 1.f); } /* arm */

		result = vehicle_step(vehicle, time);
	}

	printf("%.1f m high, %s\n", (double)highest, result == VEHICLE_OK ? "ok" : vehicle_problem(vehicle));
	vehicle_destroy(vehicle);
	return (result == VEHICLE_OK && highest >= 2.f) ? 0 : 1;
}
