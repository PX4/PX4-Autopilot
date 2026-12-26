/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file in.h
 *
 * <netinet/in.h>: addresses of IPv4 and IPv6, with the layout and the option values of Winsock.
 */

#pragma once

#include <sys/socket.h>

#ifndef _WINSOCK2API_

typedef uint32_t in_addr_t;
typedef uint16_t in_port_t;

struct in_addr {
	in_addr_t s_addr;
};

struct sockaddr_in {
	sa_family_t sin_family;
	in_port_t sin_port;
	struct in_addr sin_addr;
	unsigned char sin_zero[8];
};

struct in6_addr {
	uint8_t s6_addr[16];
};

struct sockaddr_in6 {
	sa_family_t sin6_family;
	in_port_t sin6_port;
	uint32_t sin6_flowinfo;
	struct in6_addr sin6_addr;
	uint32_t sin6_scope_id;
};

struct ip_mreq {
	struct in_addr imr_multiaddr;
	struct in_addr imr_interface;
};

struct ipv6_mreq {
	struct in6_addr ipv6mr_multiaddr;
	unsigned int ipv6mr_interface;
};

#define INADDR_ANY       ((in_addr_t)0x00000000)
#define INADDR_LOOPBACK  ((in_addr_t)0x7f000001)
#define INADDR_BROADCAST ((in_addr_t)0xffffffff)
#define INADDR_NONE      ((in_addr_t)0xffffffff)

#define IN_MULTICAST(address) (((address) & 0xf0000000) == 0xe0000000)

#define INET_ADDRSTRLEN  16
#define INET6_ADDRSTRLEN 46

#define IPPROTO_IP   0
#define IPPROTO_ICMP 1
#define IPPROTO_TCP  6
#define IPPROTO_UDP  17
#define IPPROTO_IPV6 41
#define IPPROTO_RAW  255

// IPPROTO_IP
#define IP_TOS             3
#define IP_TTL             4
#define IP_MULTICAST_IF    9
#define IP_MULTICAST_TTL   10
#define IP_MULTICAST_LOOP  11 // decides whether this socket receives, on POSIX systems whether it sends, to itself
#define IP_ADD_MEMBERSHIP  12
#define IP_DROP_MEMBERSHIP 13

// IPPROTO_IPV6
#define IPV6_UNICAST_HOPS   4
#define IPV6_MULTICAST_IF   9
#define IPV6_MULTICAST_HOPS 10
#define IPV6_MULTICAST_LOOP 11
#define IPV6_JOIN_GROUP     12
#define IPV6_LEAVE_GROUP    13
#define IPV6_V6ONLY         27

#define IN6ADDR_ANY_INIT      {{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}
#define IN6ADDR_LOOPBACK_INIT {{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1}}

#ifdef __cplusplus
inline constexpr struct in6_addr in6addr_any = IN6ADDR_ANY_INIT;
inline constexpr struct in6_addr in6addr_loopback = IN6ADDR_LOOPBACK_INIT;
#else
static const struct in6_addr in6addr_any = IN6ADDR_ANY_INIT;
static const struct in6_addr in6addr_loopback = IN6ADDR_LOOPBACK_INIT;
#endif

// The kind of an address. The argument points to it
#define IN6_IS_ADDR_UNSPECIFIED(address)  px4_posix_in6_begins((address), &in6addr_any, 16)
#define IN6_IS_ADDR_LOOPBACK(address)     px4_posix_in6_begins((address), &in6addr_loopback, 16)
#define IN6_IS_ADDR_MULTICAST(address)    ((address)->s6_addr[0] == 0xff)
#define IN6_IS_ADDR_LINKLOCAL(address)    ((address)->s6_addr[0] == 0xfe && ((address)->s6_addr[1] & 0xc0) == 0x80)
#define IN6_IS_ADDR_SITELOCAL(address)    ((address)->s6_addr[0] == 0xfe && ((address)->s6_addr[1] & 0xc0) == 0xc0)
#define IN6_IS_ADDR_V4MAPPED(address) \
	(px4_posix_in6_begins((address), &in6addr_any, 10) && (address)->s6_addr[10] == 0xff && (address)->s6_addr[11] == 0xff)
#define IN6_IS_ADDR_V4COMPAT(address) \
	(px4_posix_in6_begins((address), &in6addr_any, 12) && !IN6_IS_ADDR_UNSPECIFIED(address) && !IN6_IS_ADDR_LOOPBACK(address))
#define IN6_IS_ADDR_MC_NODELOCAL(address) px4_posix_in6_has_scope((address), 0x1)
#define IN6_IS_ADDR_MC_LINKLOCAL(address) px4_posix_in6_has_scope((address), 0x2)
#define IN6_IS_ADDR_MC_SITELOCAL(address) px4_posix_in6_has_scope((address), 0x5)
#define IN6_IS_ADDR_MC_ORGLOCAL(address)  px4_posix_in6_has_scope((address), 0x8)
#define IN6_IS_ADDR_MC_GLOBAL(address)    px4_posix_in6_has_scope((address), 0xe)

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int px4_posix_in6_begins(const struct in6_addr *address, const struct in6_addr *other, int bytes)
{
	int i = 0;

	while (i < bytes && address->s6_addr[i] == other->s6_addr[i]) {
		++i;
	}

	return i == bytes;
}

PX4_POSIX_INLINE int px4_posix_in6_has_scope(const struct in6_addr *address, int scope)
{
	return address->s6_addr[0] == 0xff && (address->s6_addr[1] & 0xf) == scope;
}

PX4_POSIX_INLINE uint16_t htons(uint16_t value) { return (uint16_t)(value << 8 | value >> 8); }
PX4_POSIX_INLINE uint16_t ntohs(uint16_t value) { return htons(value); }

PX4_POSIX_INLINE uint32_t htonl(uint32_t value)
{
	return value << 24 | (value & 0xff00) << 8 | (value >> 8 & 0xff00) | value >> 24;
}

PX4_POSIX_INLINE uint32_t ntohl(uint32_t value) { return htonl(value); }

PX4_POSIX_INLINE_END

#endif // _WINSOCK2API_
