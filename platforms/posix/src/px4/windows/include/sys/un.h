/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <sys/socket.h>

// Windows 10 1803+ supports AF_UNIX stream sockets; PX4 uses named pipes instead.
#ifndef AF_UNIX
#define AF_UNIX 1
#endif

struct sockaddr_un {
	sa_family_t sun_family;
	char sun_path[108];
};
