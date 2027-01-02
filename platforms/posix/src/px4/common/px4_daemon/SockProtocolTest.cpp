/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "server.h"
#include "sock_protocol.h"

#include <gtest/gtest.h>
#include <stdlib.h>

using namespace px4_daemon;

TEST(SockProtocol, UsesTheFolderOfAllVehicles)
{
	// GIVEN: a px4 without a folder of its own
	unsetenv("PX4_RUNTIME_DIR");

	// WHEN: a client looks for the px4 with the number 2
	// THEN: it looks where it always has
	EXPECT_EQ(get_runtime_dir(), "/tmp");
	EXPECT_EQ(get_socket_path(2), "/tmp/px4-sock-2");

	// THEN: also if the variable is empty
	setenv("PX4_RUNTIME_DIR", "", 1);
	EXPECT_EQ(get_runtime_dir(), "/tmp");
}

TEST(SockProtocol, UsesTheFolderOfTheVehicle)
{
	// GIVEN: a vehicle that keeps its files in its working folder
	setenv("PX4_RUNTIME_DIR", ".", 1);

	// WHEN: a client in that folder looks for the px4 with the number 0
	// THEN: it finds the one of this vehicle
	EXPECT_EQ(get_runtime_dir(), ".");
	EXPECT_EQ(get_socket_path(0), "./px4-sock-0");
}

TEST(SockProtocol, RefusesANameThatDoesNotFit)
{
	// GIVEN: a folder with a longer name than the path of a socket may have
	setenv("PX4_RUNTIME_DIR", std::string(200, 'x').c_str(), 1);

	// WHEN: px4 opens its socket there
	// THEN: it refuses. A name that is cut off could be the socket of another vehicle
	EXPECT_LT(Server{0}.start(), 0);
}
