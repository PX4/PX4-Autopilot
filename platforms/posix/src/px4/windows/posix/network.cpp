/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file network.cpp
 *
 * Names and interfaces as Windows knows them.
 */

#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>

#include "network.h"
#include "path.h"

#include <string.h>

#include <algorithm>
#include <memory>

namespace px4_posix
{

namespace
{

/** The text as Windows wants it, or null for null. */
class WideText
{
public:
	explicit WideText(const char *text) : _given(text != nullptr), _valid(!text || to_wide(text, _wide)) {}

	bool is_valid() const { return _valid; }
	const wchar_t *get() const { return _given ? _wide.c_str() : nullptr; }

private:
	std::wstring _wide;
	bool _given;
	bool _valid;
};

void copy(const sockaddr *source, size_t length, Address &target)
{
	const unsigned char *const bytes = reinterpret_cast<const unsigned char *>(source);
	target.length = static_cast<unsigned int>(std::min(length, sizeof(target.bytes)));
	std::copy_n(bytes, target.length, target.bytes);
}

/** The netmask and the broadcast address for a prefix of so many bits. */
void set_prefix(InterfaceAddress &entry, unsigned int bits, bool has_broadcast)
{
	entry.netmask = entry.address;
	entry.broadcast = entry.address;
	const bool is_ipv4 = entry.address.get()->sa_family == AF_INET;
	const size_t offset = is_ipv4 ? offsetof(sockaddr_in, sin_addr) : offsetof(sockaddr_in6, sin6_addr);
	const size_t size = is_ipv4 ? sizeof(in_addr) : sizeof(in6_addr);

	for (size_t i = 0; i < size; ++i) {
		const unsigned int left = bits > i * 8 ? std::min<unsigned int>(bits - static_cast<unsigned int>(i) * 8, 8) : 0;
		const unsigned char mask = static_cast<unsigned char>(0xff00 >> left);
		entry.netmask.bytes[offset + i] = mask;
		entry.broadcast.bytes[offset + i] |= static_cast<unsigned char>(~mask);
	}

	if (!is_ipv4 || !has_broadcast) {
		entry.broadcast.length = 0;
	}
}

unsigned int interface_flags(const IP_ADAPTER_ADDRESSES &adapter)
{
	// The values of <net/if.h>. Winsock has others for some of the names
	constexpr unsigned int UP = 0x0001;
	constexpr unsigned int BROADCAST = 0x0002;
	constexpr unsigned int LOOPBACK = 0x0008;
	constexpr unsigned int POINT_TO_POINT = 0x0010;
	constexpr unsigned int RUNNING = 0x0040;
	constexpr unsigned int MULTICAST = 0x1000;
	unsigned int flags = adapter.OperStatus == IfOperStatusUp ? UP | RUNNING : 0;

	if (!(adapter.Flags & IP_ADAPTER_NO_MULTICAST)) {
		flags |= MULTICAST;
	}

	switch (adapter.IfType) {
	case IF_TYPE_SOFTWARE_LOOPBACK:
		return flags | LOOPBACK;

	case IF_TYPE_PPP:
	case IF_TYPE_TUNNEL:
		return flags | POINT_TO_POINT;

	default:
		return flags | BROADCAST;
	}
}

} // namespace

int resolve(const char *host, const char *service, int flags, int family, int type, int protocol,
	    std::vector<HostAddress> &addresses, std::string &canonical_name)
{
	start_winsock();
	const WideText wide_host(host);
	const WideText wide_service(service);

	if (!wide_host.is_valid() || !wide_service.is_valid()) {
		return WSAHOST_NOT_FOUND;
	}

	ADDRINFOW hints{};
	hints.ai_flags = flags;
	hints.ai_family = family;
	hints.ai_socktype = type;
	hints.ai_protocol = protocol;
	ADDRINFOW *list = nullptr;
	const int error = GetAddrInfoW(wide_host.get(), wide_service.get(), &hints, &list);

	if (error) {
		return error;
	}

	const std::unique_ptr<ADDRINFOW, void (WSAAPI *)(ADDRINFOW *)> owner(list, FreeAddrInfoW);

	if (list->ai_canonname) {
		canonical_name = to_utf8(list->ai_canonname);
	}

	for (const ADDRINFOW *entry = list; entry; entry = entry->ai_next) {
		HostAddress address{entry->ai_family, entry->ai_socktype, entry->ai_protocol, {}};
		copy(entry->ai_addr, entry->ai_addrlen, address.address);
		addresses.push_back(address);
	}

	return 0;
}

int resolve_address(const sockaddr *address, unsigned int length, int flags, std::string &host, std::string &service)
{
	start_winsock();
	wchar_t wide_host[NI_MAXHOST];
	wchar_t wide_service[NI_MAXSERV];
	const int error = GetNameInfoW(address, static_cast<socklen_t>(length), wide_host, NI_MAXHOST, wide_service, NI_MAXSERV, flags);

	if (error == 0) {
		host = to_utf8(wide_host);
		service = to_utf8(wide_service);
	}

	return error;
}

bool parse_ipv6(const char *text, unsigned char (&address)[16])
{
	return InetPtonA(AF_INET6, text, address) == 1;
}

std::string format_ipv6(const unsigned char (&address)[16])
{
	char text[INET6_ADDRSTRLEN];
	return InetNtopA(AF_INET6, address, text, sizeof(text)) ? text : "";
}

std::vector<Interface> list_interfaces()
{
	constexpr ULONG FLAGS = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER | GAA_FLAG_INCLUDE_GATEWAYS;
	std::vector<Interface> result;
	size_t with_gateway = 0;
	std::unique_ptr<unsigned char[]> memory;
	ULONG size = 16384;
	ULONG error;

	// The list can grow between two calls
	do {
		memory.reset(new unsigned char[size]);
		error = GetAdaptersAddresses(AF_UNSPEC, FLAGS, nullptr, reinterpret_cast<IP_ADAPTER_ADDRESSES *>(memory.get()), &size);
	} while (error == ERROR_BUFFER_OVERFLOW);

	if (error != ERROR_SUCCESS) {
		return result; // the computer has no network at all
	}

	for (const IP_ADAPTER_ADDRESSES *adapter = reinterpret_cast<IP_ADAPTER_ADDRESSES *>(memory.get()); adapter; adapter = adapter->Next) {
		// IfIndex is 0 if the interface has IPv6 only
		Interface entry{adapter->IfIndex ? adapter->IfIndex : adapter->Ipv6IfIndex, to_utf8(adapter->FriendlyName),
				interface_flags(*adapter), {}};

		if (adapter->IfType == IF_TYPE_SOFTWARE_LOOPBACK) {
			entry.name = "lo";
		}

		for (const IP_ADAPTER_UNICAST_ADDRESS *unicast = adapter->FirstUnicastAddress; unicast; unicast = unicast->Next) {
			InterfaceAddress address{};
			copy(unicast->Address.lpSockaddr, unicast->Address.iSockaddrLength, address.address);
			set_prefix(address, unicast->OnLinkPrefixLength, adapter->IfType != IF_TYPE_SOFTWARE_LOOPBACK);
			entry.addresses.push_back(address);
		}

		// Those that lead somewhere come first: MAVLink broadcasts on the first one, which must not be
		// the internal network of WSL or of a virtual machine
		const bool has_gateway = adapter->FirstGatewayAddress != nullptr;
		result.insert(has_gateway ? result.begin() + with_gateway : result.end(), std::move(entry));
		with_gateway += has_gateway;
	}

	return result;
}

} // namespace px4_posix
