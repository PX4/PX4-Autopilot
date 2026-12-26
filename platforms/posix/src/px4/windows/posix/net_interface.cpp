/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file net_interface.cpp
 *
 * <net/if.h>, <ifaddrs.h> and the requests SIOCGIF... of ioctl(). All of them take the names from
 * list_interfaces(), so a name that one function returns is known to the others.
 */

#include "network.h"

#include <ifaddrs.h>
#include <net/if.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

#include <algorithm>
#include <memory>

namespace px4_posix
{

namespace
{

/** Copies a name into a field of IF_NAMESIZE bytes. */
void copy_name(const std::string &name, char *target)
{
	const size_t length = std::min<size_t>(name.size(), IF_NAMESIZE - 1);
	std::copy_n(name.data(), length, target);
	target[length] = '\0';
}

bool has_name(const Interface &interface, const char *name)
{
	return strncmp(interface.name.c_str(), name, IF_NAMESIZE - 1) == 0;
}

const InterfaceAddress *ipv4_address(const Interface &interface)
{
	for (const InterfaceAddress &address : interface.addresses) {
		if (reinterpret_cast<const struct sockaddr *>(address.address.bytes)->sa_family == AF_INET) {
			return &address;
		}
	}

	return nullptr;
}

struct sockaddr generic(const Address &address)
{
	struct sockaddr result;
	std::copy_n(address.bytes, sizeof(result), reinterpret_cast<unsigned char *>(&result));
	return result;
}

/** SIOCGIFCONF: the interfaces that have an address of IPv4. Without a buffer, how much room they need. */
int list_configuration(struct ifconf &configuration)
{
	const int room = configuration.ifc_req ? configuration.ifc_len / static_cast<int>(sizeof(struct ifreq)) : 0;
	int count = 0;

	for (const Interface &interface : list_interfaces()) {
		for (const InterfaceAddress &address : interface.addresses) {
			const struct sockaddr generic_address = generic(address.address);

			if (generic_address.sa_family != AF_INET || !(interface.flags & IFF_UP)) {
				continue;
			}

			if (configuration.ifc_req) {
				if (count == room) {
					break;
				}

				copy_name(interface.name, configuration.ifc_req[count].ifr_name);
				configuration.ifc_req[count].ifr_addr = generic_address;
			}

			++count;
		}
	}

	configuration.ifc_len = count * static_cast<int>(sizeof(struct ifreq));
	return 0;
}

} // namespace

int interface_ioctl(unsigned long request, void *argument)
{
	switch (request) {
	case SIOCGIFCONF:
		return list_configuration(*static_cast<struct ifconf *>(argument));

	case SIOCGIFFLAGS:
	case SIOCGIFINDEX:
	case SIOCGIFADDR:
	case SIOCGIFNETMASK:
	case SIOCGIFBRDADDR:
		break;

	default:
		return fail(ENOTTY);
	}

	struct ifreq &question = *static_cast<struct ifreq *>(argument);

	for (const Interface &interface : list_interfaces()) {
		if (!has_name(interface, question.ifr_name)) {
			continue;
		}

		if (request == SIOCGIFFLAGS) {
			question.ifr_flags = static_cast<short>(interface.flags);
			return 0;
		}

		if (request == SIOCGIFINDEX) {
			question.ifr_ifindex = static_cast<int>(interface.index);
			return 0;
		}

		const InterfaceAddress *const address = ipv4_address(interface);
		const Address *const wanted = !address ? nullptr : request == SIOCGIFADDR ? &address->address
					      : request == SIOCGIFNETMASK ? &address->netmask : &address->broadcast;

		if (!wanted || !wanted->length) {
			return fail(EADDRNOTAVAIL);
		}

		question.ifr_addr = generic(*wanted);
		return 0;
	}

	return fail(ENODEV);
}

namespace
{

/** What getifaddrs() returns for one address, in one block of memory. */
struct InterfaceEntry {
	struct ifaddrs entry; ///< first, so that a pointer to it is one to the block
	Address address;
	Address netmask;
	Address broadcast;
	char name[IF_NAMESIZE];
};

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_getifaddrs(struct ifaddrs **list)
{
	struct ifaddrs *first = nullptr;
	struct ifaddrs **last = &first;

	for (const Interface &interface : list_interfaces()) {
		for (const InterfaceAddress &address : interface.addresses) {
			InterfaceEntry *const block = new InterfaceEntry{};
			block->address = address.address;
			block->netmask = address.netmask;
			block->broadcast = address.broadcast;
			copy_name(interface.name, block->name);
			block->entry.ifa_name = block->name;
			block->entry.ifa_flags = interface.flags;
			block->entry.ifa_addr = block->address.get();
			block->entry.ifa_netmask = block->netmask.get();
			block->entry.ifa_broadaddr = block->broadcast.length ? block->broadcast.get() : nullptr;
			*last = &block->entry;
			last = &block->entry.ifa_next;
		}
	}

	*list = first;
	return 0;
}

void px4_posix_freeifaddrs(struct ifaddrs *list)
{
	while (list) {
		InterfaceEntry *const block = reinterpret_cast<InterfaceEntry *>(list);
		list = list->ifa_next;
		delete block;
	}
}

unsigned int px4_posix_if_nametoindex(const char *name)
{
	for (const Interface &interface : list_interfaces()) {
		if (has_name(interface, name)) {
			return interface.index;
		}
	}

	errno = ENODEV;
	return 0;
}

char *px4_posix_if_indextoname(unsigned int index, char *name)
{
	for (const Interface &interface : list_interfaces()) {
		if (interface.index == index) {
			copy_name(interface.name, name);
			return name;
		}
	}

	errno = ENXIO;
	return nullptr;
}

struct if_nameindex *px4_posix_if_nameindex(void)
{
	const std::vector<Interface> interfaces = list_interfaces();
	const size_t entries = (interfaces.size() + 1) * sizeof(struct if_nameindex);

	// The names follow the entries in the same block
	char *const block = new char[entries + interfaces.size() * IF_NAMESIZE] {};
	struct if_nameindex *const list = reinterpret_cast<struct if_nameindex *>(block);
	char *name = block + entries;

	for (size_t i = 0; i < interfaces.size(); ++i) {
		copy_name(interfaces[i].name, name);
		list[i].if_index = interfaces[i].index;
		list[i].if_name = name;
		name += IF_NAMESIZE;
	}

	return list;
}

void px4_posix_if_freenameindex(struct if_nameindex *list)
{
	delete[] reinterpret_cast<char *>(list);
}
