/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "vehicle.h"

#include <px4_sitl/px4_sitl.hpp>

struct Vehicle {
	px4_sitl::Vehicle vehicle{};
};

namespace
{

/** px4_sitl throws nothing itself, but memory can run out, and no exception may leave a function in C */
template<typename Result, typename Function>
Result otherwise(Result result, Function function)
{

	try { return function(); } catch (...) { return result; }
}

} // namespace

Vehicle *vehicle_create() { return otherwise<Vehicle *>(nullptr, [] { return new Vehicle; }); }
void vehicle_destroy(Vehicle *vehicle) { delete vehicle; }

int vehicle_add_topic(Vehicle *vehicle, const char *topic, char access, const char *fields, size_t size)
{
	return otherwise(-1, [&] { return vehicle->vehicle.add_topic(topic, static_cast<px4_sitl::Access>(access), 0, fields, size); });
}

int vehicle_start(Vehicle *vehicle, const char *px4, const char *folder)
{
	return otherwise<int>(VEHICLE_ENDED, [&] {
		px4_sitl::Options options;
		options.px4 = px4;
		options.folder = folder;
		options.ports = px4_sitl::Ports::Closed;
		return static_cast<int>(vehicle->vehicle.start(options));
	});
}

int vehicle_step(Vehicle *vehicle, uint64_t time_us)
{
	return otherwise<int>(VEHICLE_ENDED, [&] { return static_cast<int>(vehicle->vehicle.step(time_us)); });
}

void vehicle_write(Vehicle *vehicle, int topic, const void *message)
{
	otherwise(0, [&] { vehicle->vehicle.write(topic, message); return 0; });
}

const void *vehicle_latest(const Vehicle *vehicle, int topic) { return vehicle->vehicle.latest(topic); }
const char *vehicle_problem(const Vehicle *vehicle) { return vehicle->vehicle.problem(); }
