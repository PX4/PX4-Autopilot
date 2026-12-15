/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file net/if.h
 *
 * Interface names for Windows. Winsock has no SIOCGIFCONF: list the
 * interfaces with GetAdaptersAddresses() instead.
 */

#pragma once

#include <sys/socket.h>

#ifndef IF_NAMESIZE
#define IF_NAMESIZE 16
#endif
#ifndef IFNAMSIZ
#define IFNAMSIZ IF_NAMESIZE
#endif

struct ifreq {
	char ifr_name[IFNAMSIZ];
	union {
		struct sockaddr ifr_addr;
		struct sockaddr ifr_netmask;
		struct sockaddr ifr_broadaddr;
		short ifr_flags;
		int ifr_ifindex;
	};
};
