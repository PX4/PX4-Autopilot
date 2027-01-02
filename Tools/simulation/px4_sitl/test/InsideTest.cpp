/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file InsideTest.cpp
 *
 * PX4 inside of a program flies as it does beside it: both flights have the same bits.
 */

#include "test_vehicle.hpp"

#include <pilot.hpp>
#include <quadrotor.hpp>

#include <optional>

using namespace px4_sitl;

class InsideTest : public VehicleTest, public testing::WithParamInterface<const char *>
{
protected:
	InsideTest() : VehicleTest(PX4_PROGRAM)
	{
		options.airframe = GetParam();
		options.repeatable = true;
	}

	/** Take off, hold the height, land. @return all samples of all steps, one behind the other. Empty if the vehicle has not landed */
	std::string fly(const char *name)
	{
		options.folder = text_of(folder / name); // PX4 keeps parameters in it, so each flight gets a new one
		Vehicle flown;
		std::optional<Quadrotor> model;

		if (options.airframe == "none_iris") { model.emplace(flown); } // the others bring PX4's own simulator SIH

		Pilot pilot{flown};
		const Reader<ActuatorOutputs> outputs = flown.reader<ActuatorOutputs>();
		const Reader<VehicleStatus> status = flown.reader<VehicleStatus>();
		const Reader<VehicleAttitude> attitude = flown.reader<VehicleAttitude>();
		const Reader<VehicleLocalPosition> position = flown.reader<VehicleLocalPosition>();
		const Reader<LogMessage> log = flown.reader<LogMessage>();
		EXPECT_EQ(flown.start(options), Result::Ok) << flown.problem();

		std::string samples;
		const auto append = [&samples](const auto & reader) {
			for (const auto &message : reader) { samples.append(reinterpret_cast<const char *>(&message), sizeof(message)); }
		};

		for (uint64_t time = Quadrotor::STEP_US; time < 60000000; time += Quadrotor::STEP_US) {
			if (model) { model->step(); }

			if (flown.step(time) != Result::Ok) { ADD_FAILURE() << flown.problem(); break; }

			append(outputs);
			append(status);
			append(attitude);
			append(position);

			for (const LogMessage &message : log) { samples += message.text; } // PX4 does not clear what is behind the text

			if (pilot.fly(10000000)) { return samples; }
		}

		return {};
	}
};

TEST_P(InsideTest, FliesWithTheSameBitsAsBeside)
{
	// GIVEN: a flight with a px4 of its own
	const std::string beside = fly("beside");

	// WHEN: PX4 flies it inside of this program
	options.place = Place::ThisProcess;
	options.px4 = PX4_LIBRARY;
	const std::string inside = fly("inside");

	// THEN: every sample of every step is the same
	EXPECT_FALSE(beside.empty());
	EXPECT_TRUE(beside == inside);
}

INSTANTIATE_TEST_SUITE_P(Airframes, InsideTest, testing::Values("sihsim_quadx", "none_iris"));
