/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file un.h
 *
 * <sys/un.h>: sockets with a name in the file system. PX4's clients find its server through one.
 *
 * bind() creates a file with the name, and only the user who created it can connect. As on every
 * POSIX system the file stays when the server ends, and a server removes it with unlink() before
 * bind(). See posix/unix_socket.cpp for how it works.
 */

#pragma once

#include <sys/socket.h>

struct sockaddr_un {
	unsigned short sun_family;
	char sun_path[108];
};
