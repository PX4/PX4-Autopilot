/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file quadrotor.hpp
 *
 * What a simulator has already: a vehicle that moves, and what its sensors measure. Here in the smallest form that flies, with the
 * geometry of PX4's airframe none_iris. SI units, the world is north, east, down, the body forward, right, down.
 */
#pragma once

#include <px4_sitl/messages.hpp>

#include <cmath>

class Quadrotor
{
public:
	static constexpr uint64_t STEP_US = 4000;

	explicit Quadrotor(px4_sitl::Vehicle &vehicle) :
		_motors(vehicle.reader<px4_sitl::ActuatorOutputs>()), _accel(vehicle.writer<px4_sitl::SensorAccel>()),
		_gyro(vehicle.writer<px4_sitl::SensorGyro>()), _mag(vehicle.writer<px4_sitl::SensorMag>()),
		_baro(vehicle.writer<px4_sitl::SensorBaro>()), _gnss(vehicle.writer<px4_sitl::SensorGnss>()) {}

	float height() const { return -_position[2]; }

	/** Move by one step with the motors of the last one, and give PX4 what the sensors measure */
	void step()
	{
		move(_motors.latest().output);
		_accel.write({0, _force[0] + noise(.1f), _force[1] + noise(.1f), _force[2] + noise(.1f)});
		_gyro.write({0, _rates[0] + noise(.01f), _rates[1] + noise(.01f), _rates[2] + noise(.01f)});

		if (_steps % 5 == 0) { // 50 Hz
			const float altitude = static_cast<float>(ALTITUDE) + height();
			_mag.write({0, _field[0] + noise(.002f), _field[1] + noise(.002f), _field[2] + noise(.002f)});
			_baro.write({0, 101325.f * std::pow(1.f - altitude / 44330.77f, 5.2559f) + noise(2.f)});
		}

		if (_steps % 25 == 0) { // 10 Hz
			px4_sitl::SensorGnss gnss;
			gnss.latitude = 47.397742 + static_cast<double>(_position[0]) / 111320.;
			gnss.longitude = 8.545594 + static_cast<double>(_position[1]) / 75350.;
			gnss.altitude_msl = gnss.altitude_ellipsoid = ALTITUDE + static_cast<double>(height());
			gnss.vel_north = _velocity[0];
			gnss.vel_east = _velocity[1];
			gnss.vel_down = _velocity[2];
			gnss.ground_speed = std::hypot(_velocity[0], _velocity[1]);
			_gnss.write(gnss);
		}

		_steps++;
	}

private:
	static constexpr double ALTITUDE = 488.; // of the ground
	static constexpr float DT = 1e-6f * static_cast<float>(STEP_US), GRAVITY = 9.80665f, WEIGHT = 1.5f * GRAVITY;

	void move(const float (&motors)[16])
	{
		static constexpr float X[4] {.1515f, -.1515f, .1515f, -.1515f}, Y[4] {.245f, -.1875f, -.245f, .1875f}, SPIN[4] {.05f, .05f, -.05f, -.05f};
		static constexpr float INERTIA[3] {.029f, .029f, .055f}, NORTH[3] {.215f, .008f, .427f}; // magnetic field, gauss
		float lift = 0.f, torque[3] {};

		for (int i = 0; i < 4; i++) {
			_thrust[i] += (motors[i] * WEIGHT / 2.f - _thrust[i]) * .1f; // hovers at half throttle
			lift += _thrust[i];
			torque[0] -= Y[i] * _thrust[i];
			torque[1] += X[i] * _thrust[i];
			torque[2] += SPIN[i] * _thrust[i];
		}

		const float w = _q[0], x = _q[1], y = _q[2], z = _q[3];
		const float to_world[3][3] {{1.f - 2.f *(y * y + z * z), 2.f *(x * y - w * z), 2.f *(x * z + w * y)},
			{2.f *(x * y + w * z), 1.f - 2.f *(x * x + z * z), 2.f *(y * z - w * x)}, {2.f *(x * z - w * y), 2.f *(y * z + w * x), 1.f - 2.f *(x * x + y * y)}
		};
		const bool on_ground = _position[2] >= 0.f && lift < WEIGHT;

		for (int i = 0; i < 3; i++) { _force[i] = _field[i] = 0.f; }

		for (int i = 0; i < 3; i++) {
			const float gravity = (i == 2) ? GRAVITY : 0.f;
			const float acceleration = on_ground ? 0.f : gravity - to_world[i][2] * lift * GRAVITY / WEIGHT - .2f * _velocity[i];
			_velocity[i] = on_ground ? 0.f : _velocity[i] + acceleration * DT;
			_position[i] += _velocity[i] * DT;
			_rates[i] = on_ground ? 0.f : _rates[i] + (torque[i] / INERTIA[i] - .5f * _rates[i]) * DT;

			for (int body = 0; body < 3; body++) {
				_force[body] += to_world[i][body] * (acceleration - gravity);
				_field[body] += to_world[i][body] * NORTH[i];
			}
		}

		const float p = _rates[0] * DT / 2.f, q = _rates[1] * DT / 2.f, r = _rates[2] * DT / 2.f;
		const float turned[4] {w - x *p - y *q - z * r, x + w *p + y *r - z * q, y + w *q - x *r + z * p, z + w *r + x *q - y * p};
		const float length = std::sqrt(turned[0] * turned[0] + turned[1] * turned[1] + turned[2] * turned[2] + turned[3] * turned[3]);

		for (int i = 0; i < 4; i++) { _q[i] = turned[i] / length; }
	}

	/** The same numbers in each flight, so that a flight can repeat */
	float noise(float size)
	{
		_seed = _seed * 1103515245u + 12345u;
		return size * (static_cast<float>(_seed >> 16 & 0x7fff) / 32767.f - .5f);
	}

	px4_sitl::Reader<px4_sitl::ActuatorOutputs> _motors;
	px4_sitl::Writer<px4_sitl::SensorAccel> _accel;
	px4_sitl::Writer<px4_sitl::SensorGyro> _gyro;
	px4_sitl::Writer<px4_sitl::SensorMag> _mag;
	px4_sitl::Writer<px4_sitl::SensorBaro> _baro;
	px4_sitl::Writer<px4_sitl::SensorGnss> _gnss;

	float _position[3] {}, _velocity[3] {}, _rates[3] {}, _q[4] {1.f, 0.f, 0.f, 0.f}, _thrust[4] {}, _force[3] {}, _field[3] {};
	uint32_t _seed{1};
	uint64_t _steps{0};
};
