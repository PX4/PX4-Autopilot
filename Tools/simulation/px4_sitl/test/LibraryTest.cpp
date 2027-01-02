/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file LibraryTest.cpp
 *
 * PX4 inside of the program that steps it. It starts there only once, so each test needs a process of its own, which ctest gives it.
 */

#include "test_vehicle.hpp"

#include <thread>

#if !defined(_WIN32)
#include <dlfcn.h>
#endif

using namespace px4_sitl;

class LibraryTest : public VehicleTest
{
protected:
	LibraryTest() : VehicleTest(STAND_IN_LIBRARY)
	{
		options.place = Place::ThisProcess;
		options.etc = text_of(to_path(STAND_IN).parent_path().parent_path() / "etc");
	}

	const std::filesystem::path directory{std::filesystem::current_path()};
};

#if defined(_WIN32)

TEST_F(LibraryTest, IsRefusedOnWindows)
{
	// GIVEN: a system on which every program can start others
	// WHEN: a program wants PX4 inside of itself
	const Result result = vehicle.start(options);

	// THEN: it learns what works
	EXPECT_EQ(result, Result::Refused);
	EXPECT_STREQ(vehicle.problem(),
		     "PX4 does not run inside of a program on Windows, where every program may start others: use Place::OwnProcess");
}

#else

TEST_F(LibraryTest, FliesInTheProgram)
{
	// GIVEN: a program with variables of PX4 from a shell, and one for this flight
	const Variable home{"PX4_HOME_LAT", "10"}, alone{"PX4_HOME_LON", "20"};
	options.environment = {"PX4_HOME_LAT=47.4"};
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	testing::internal::CaptureStdout();

	// WHEN: it flies with PX4 inside
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	std::fflush(stdout);
	const std::string output = testing::internal::GetCapturedStdout();
	writer.write({0, 1.f, {}});
	ASSERT_EQ(vehicle.step(4000), Result::Ok);

	// THEN: it is the same as with a px4 of its own, but that PX4 writes to its output and changes its directory
	EXPECT_EQ(reader.latest().x, 1.f);
	EXPECT_TRUE(vehicle.exit_status().running);
	EXPECT_EQ(vehicle.process_id(), -1);
	EXPECT_EQ(output, std::string{"PX4 in the folder of "} + text_of(to_path(options.etc).parent_path() / "bin" / "px4") + ", home is 47.4\n");
	EXPECT_STREQ(getenv("PX4_HOME_LAT"), "10"); // other threads of the program can read it at any time, so nobody may change it
	EXPECT_EQ(std::filesystem::current_path(), std::filesystem::canonical(folder));

	// WHEN: it stops PX4
	vehicle.stop();

	// THEN: it is in its own directory again, and there is no second start
	EXPECT_EQ(std::filesystem::current_path(), directory);
	EXPECT_EQ(vehicle.start(options), Result::Refused);
	EXPECT_STREQ(vehicle.problem(), "PX4 has been started inside of this program already, and it starts there only once");
}

TEST_F(LibraryTest, FindsThePx4ThatIsLinkedToTheProgram)
{
	// GIVEN: a program with PX4 among its own libraries, as in an app
	ASSERT_NE(dlopen(options.px4.c_str(), RTLD_NOW | RTLD_GLOBAL), nullptr) << dlerror();
	options.px4 = "";

	// WHEN: it starts PX4 without a path
	// THEN: that is the one
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	EXPECT_EQ(vehicle.step(4000), Result::Ok);
}

TEST_F(LibraryTest, StartsForOneOfTwoThreads)
{
	// GIVEN: a program that has forgotten that there is room for one PX4 only
	Options second = options;
	second.folder += "/second";
	Vehicle other;
	Result other_result = Result::Ok;

	// WHEN: two of its threads start one at the same time
	std::thread thread{[&] { other_result = other.start(second); }};
	const Result result = vehicle.start(options);
	thread.join();

	// THEN: one of them has it, and the other one learns that
	EXPECT_NE(result == Result::Ok, other_result == Result::Ok);
	EXPECT_STREQ((result == Result::Ok ? other : vehicle).problem(),
		     "PX4 has been started inside of this program already, and it starts there only once");
}

TEST_F(LibraryTest, TellsThatPx4HasEnded)
{
	// GIVEN: a PX4 that a ground station shuts down in the second step
	options.airframe = "ends";
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	ASSERT_EQ(vehicle.step(4000), Result::Ok);

	// WHEN: that step comes
	const Result result = vehicle.step(8000);

	// THEN: the program goes on without PX4, in its own directory
	EXPECT_EQ(result, Result::Ended);
	EXPECT_STREQ(vehicle.problem(), "PX4 has ended");
	EXPECT_EQ(std::filesystem::current_path(), directory);
}

TEST_F(LibraryTest, StaysInTheFolderOfAPx4ThatGoesOn)
{
	// GIVEN: a PX4 that still writes its files when it is stopped
	options.airframe = "goes_on";
	options.stop_timeout_ms = 100;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// WHEN: the program stops it
	const double seconds = seconds_of([this] { vehicle.stop(); });

	// THEN: it waits no longer than it wants, stays where PX4 works, and learns that
	const std::filesystem::path of_the_vehicle = std::filesystem::canonical(folder);
	EXPECT_GE(seconds, .1);
	EXPECT_LT(seconds, 5.);
	EXPECT_EQ(std::filesystem::current_path(), of_the_vehicle);
	EXPECT_EQ(vehicle.problem(), "PX4 has been stopped. It has not finished its files in time, so this program stays in " + text_of(
			  of_the_vehicle)
		  + ", the folder of the vehicle");
}

TEST_F(LibraryTest, TellsWherePx4SaysWhyItDoesNotStart)
{
	// GIVEN: a PX4 that ends in its boot
	options.airframe = "unknown";

	// WHEN: the program starts it
	const Result result = vehicle.start(options);

	// THEN: it learns where to look, and is in its own directory
	EXPECT_EQ(result, Result::Ended);
	EXPECT_STREQ(vehicle.problem(), "PX4 has ended in its boot with exit code 255. The output of this program has the reason");
	EXPECT_EQ(std::filesystem::current_path(), directory);
}

TEST_F(LibraryTest, TellsThatThereIsNoPx4InALibrary)
{
	// GIVEN: a program in the place of the library, and a program without PX4 that says it is linked with it
	options.px4 = STAND_IN;
	const Result with_a_program = vehicle.start(options);
	const std::string problem_with_a_program = vehicle.problem();
	options.px4 = "";

	// WHEN: PX4 starts
	const Result without = vehicle.start(options);

	// THEN: both learn the reason
	EXPECT_EQ(with_a_program, Result::Ended);
	EXPECT_EQ(problem_with_a_program.find("this is not PX4 as a library (Options::px4): "), 0u) << problem_with_a_program;
	EXPECT_EQ(without, Result::Ended);
	EXPECT_STREQ(vehicle.problem(), "no PX4 is linked to this program, or the linker has left it out because nothing refers to it: "
		     "set Options::px4 to the library, or link with -Wl,--no-as-needed");

	// WHEN: that program does not say where PX4's scripts are
	options.etc = "";

	// THEN: it learns that
	EXPECT_EQ(vehicle.start(options), Result::Refused);
	EXPECT_STREQ(vehicle.problem(), "Options::etc is empty: set it to the folder etc of a build of PX4");
}

#endif
