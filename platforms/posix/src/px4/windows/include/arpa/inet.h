/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file inet.h
 *
 * <arpa/inet.h>: addresses as text.
 */

#pragma once

#include <netinet/in.h>

#ifndef _WINSOCK2API_

PX4_POSIX_INLINE_BEGIN

/** Also takes the short forms of BSD: "127.1", "0x7f000001". Returns 0 for text that is no address. */
PX4_POSIX_INLINE int inet_aton(const char *text, struct in_addr *address)
{
	return px4_posix_inet_aton(text, &address->s_addr);
}

PX4_POSIX_INLINE in_addr_t inet_addr(const char *text)
{
	in_addr_t address;
	return px4_posix_inet_aton(text, &address) ? address : INADDR_NONE;
}

/** The text is valid until the next call in the same thread. */
PX4_POSIX_INLINE char *inet_ntoa(struct in_addr address) { return px4_posix_inet_ntoa(address.s_addr); }

PX4_POSIX_INLINE const char *inet_ntop(int family, const void *address, char *buffer, socklen_t size)
{
	return px4_posix_inet_ntop(family, address, buffer, size);
}

PX4_POSIX_INLINE int inet_pton(int family, const char *text, void *address)
{
	return px4_posix_inet_pton(family, text, address);
}

PX4_POSIX_INLINE_END

#endif // _WINSOCK2API_
