/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file network.h
 *
 * What Windows knows about names and interfaces, in types that need no header of Winsock. netdb.cpp,
 * netdb_files.cpp and net_interface.cpp make the structures of POSIX from it.
 */

#pragma once

#include "socket.h"

#include <string>
#include <vector>

namespace px4_posix
{

struct HostAddress {
	int family;
	int type;
	int protocol;
	Address address;
};

/**
 * Looks up a host and a service. Either may be null.
 *
 * @param flags AI_...
 * @return 0 or an error of Winsock
 */
int resolve(const char *host, const char *service, int flags, int family, int type, int protocol,
	    std::vector<HostAddress> &addresses, std::string &canonical_name);

/**
 * The names of an address.
 *
 * @param flags NI_...
 * @return 0 or an error of Winsock
 */
int resolve_address(const struct sockaddr *address, unsigned int length, int flags, std::string &host, std::string &service);

/** IPv6 addresses as text. The first function is false if the text is none. */
bool parse_ipv6(const char *text, unsigned char (&address)[16]);
std::string format_ipv6(const unsigned char (&address)[16]);

struct InterfaceAddress {
	Address address;
	Address netmask;
	Address broadcast; ///< length 0 if there is none
};

struct Interface {
	unsigned int index;
	std::string name;
	unsigned int flags; ///< IFF_...
	std::vector<InterfaceAddress> addresses;
};

std::vector<Interface> list_interfaces();

} // namespace px4_posix
