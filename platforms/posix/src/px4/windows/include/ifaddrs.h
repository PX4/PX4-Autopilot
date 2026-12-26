/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file ifaddrs.h
 *
 * <ifaddrs.h> of Linux, macOS and the BSDs: the addresses of all network interfaces.
 */

#pragma once

#include <net/if.h>
#include <sys/socket.h>

struct ifaddrs {
	struct ifaddrs *ifa_next;
	char *ifa_name;
	unsigned int ifa_flags;
	struct sockaddr *ifa_addr;
	struct sockaddr *ifa_netmask;
	struct sockaddr *ifa_broadaddr; ///< null if the interface has none
	void *ifa_data;                 ///< always null
};

#define ifa_dstaddr ifa_broadaddr

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int getifaddrs(struct ifaddrs **list) { return px4_posix_getifaddrs(list); }
PX4_POSIX_INLINE void freeifaddrs(struct ifaddrs *list) { px4_posix_freeifaddrs(list); }

PX4_POSIX_INLINE_END
