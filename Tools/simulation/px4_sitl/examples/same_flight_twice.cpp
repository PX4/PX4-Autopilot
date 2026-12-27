/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * The same flight twice, with the same bits in every sample: same_flight_twice PX4 FOLDER. PX4's simulator SIH is the vehicle, so this
 * program sends the time, and the commands of the pilot. It is also a test: it fails if a module of PX4 no longer waits for its turn.
 */

#include "pilot.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

template<typename Message>
static void append(std::string &samples, const px4_sitl::Reader<Message> &reader)
{
	for (const Message &message : reader) { samples.append(reinterpret_cast<const char *>(&message), sizeof(message)); }
}

/** @return all samples of all steps, one behind the other. Empty if the vehicle has not landed */
static std::string fly(const char *px4, const std::string &folder)
{
	std::filesystem::remove_all(folder); // with the parameters that an earlier flight has left there, this would be another flight

	px4_sitl::Vehicle vehicle;
	Pilot pilot{vehicle};
	const auto outputs = vehicle.reader<px4_sitl::ActuatorOutputs>();
	const auto status = vehicle.reader<px4_sitl::VehicleStatus>();
	const auto attitude = vehicle.reader<px4_sitl::VehicleAttitude>();
	const auto rates = vehicle.reader<px4_sitl::VehicleAngularVelocity>();
	const auto position = vehicle.reader<px4_sitl::VehicleLocalPosition>();
	const auto landed = vehicle.reader<px4_sitl::VehicleLandDetected>();
	const auto log = vehicle.reader<px4_sitl::LogMessage>();

	px4_sitl::Options options;
	options.px4 = px4;
	options.folder = folder; // of its own, because PX4 keeps parameters in it
	options.airframe = "sihsim_quadx";
	options.ports = px4_sitl::Ports::Closed; // what comes in there comes at another time in each flight
	options.repeatable = true;
	px4_sitl::Result result = vehicle.start(options);
	std::string samples;
	bool has_landed = false;

	for (uint64_t time = 4000; result == px4_sitl::Result::Ok && !has_landed && time < 100000000; time += 4000) {
		result = vehicle.step(time);
		append(samples, outputs);
		append(samples, status);
		append(samples, attitude);
		append(samples, rates);
		append(samples, position);
		append(samples, landed);

		for (const px4_sitl::LogMessage &message : log) { samples += message.text; } // PX4 does not clear what is behind the text

		has_landed = pilot.fly(10000000);
	}

	if (result != px4_sitl::Result::Ok) { std::printf("%s\n", vehicle.problem()); }

	std::printf("%s after %.1f s, %zu bytes of samples\n", has_landed ? "landed" : "not landed", static_cast<double>(vehicle.time_us()) * 1e-6,
		    samples.size());
	return has_landed ? samples : std::string{};
}

int main(int argc, char **argv)
{
	if (argc != 3) {
		std::printf("same_flight_twice PX4 FOLDER, for example build/px4_sitl_sih/bin/px4 flights\n");
		return 1;
	}

	const std::string folder = argv[2];
	const std::string first = fly(argv[1], folder + "/first");

	// The second time all processors are busy. The flight takes longer, and nothing else changes
	std::atomic<bool> is_flying{true};
	std::vector<std::thread> others;

	for (unsigned i = 0; i < 2 * std::thread::hardware_concurrency(); i++) {
		others.emplace_back([&is_flying]() { while (is_flying) { std::this_thread::yield(); } });
	}

	const std::string second = fly(argv[1], folder + "/second");
	is_flying = false;

	for (std::thread &other : others) { other.join(); }

	const bool is_same = !first.empty() && first == second;
	std::printf("%s\n", is_same ? "Every bit is the same" : "The flights DIFFER");

	if (!is_same && !first.empty() && !second.empty()) {
		// For somebody who has changed a module and has never heard of flights that repeat
		const auto same = std::mismatch(first.begin(), first.end(), second.begin(), second.end()).first - first.begin();
		std::printf("They are the same up to byte %td of %zu. Something in PX4 has come at another time in the second flight, for example a thread\n"
			    "from pthread_create(), a wait in wall time, or a value that is not initialized. The rules for modules are in\n"
			    "docs/en/simulation/custom_simulator.md, \"Modules in a Flight That Repeats\"\n", same, first.size());
	}

	return is_same ? 0 : 1;
}
