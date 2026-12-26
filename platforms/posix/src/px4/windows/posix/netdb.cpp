/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file netdb.cpp
 *
 * getaddrinfo(), getnameinfo() and <arpa/inet.h>: names of hosts and services, and addresses as text.
 */

#include "network.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <pthread.h>
#include <stdlib.h>

#include <algorithm>
#include <string>
#include <vector>

#include <winerror.h>

namespace px4_posix
{

namespace
{

int eai_from_windows(int error)
{
	switch (error) {
	case 0:
		return 0;

	case WSAEINVAL:
		return EAI_BADFLAGS;

	case WSAEAFNOSUPPORT:
		return EAI_FAMILY;

	case WSAHOST_NOT_FOUND:
	case WSANO_DATA:
		return EAI_NONAME;

	case WSATYPE_NOT_FOUND:
		return EAI_SERVICE;

	case WSAESOCKTNOSUPPORT:
		return EAI_SOCKTYPE;

	case WSATRY_AGAIN:
		return EAI_AGAIN;

	case ERROR_NOT_ENOUGH_MEMORY:
		return EAI_MEMORY;

	case ERROR_INSUFFICIENT_BUFFER:
		return EAI_OVERFLOW;

	default:
		return EAI_FAIL;
	}
}

/** An element of the list that getaddrinfo() returns, in one block of memory. */
struct AddressEntry {
	struct addrinfo entry; ///< first, so that a pointer to it is one to the block
	Address address;
	std::string canonical_name;
};

/** Windows leaves the type of a socket open if the caller did. POSIX has an entry for each. */
std::vector<HostAddress> with_types(const std::vector<HostAddress> &addresses)
{
	std::vector<HostAddress> result;

	for (HostAddress address : addresses) {
		if (address.type == 0) {
			address.type = SOCK_STREAM;
			address.protocol = IPPROTO_TCP;
			result.push_back(address);
			address.type = SOCK_DGRAM;
			address.protocol = IPPROTO_UDP;

		} else if (address.protocol == 0) {
			address.protocol = address.type == SOCK_STREAM ? IPPROTO_TCP : address.type == SOCK_DGRAM ? IPPROTO_UDP : 0;
		}

		result.push_back(address);
	}

	return result;
}

bool copy_text(const std::string &text, char *target, socklen_t size)
{
	if (target && size) {
		if (text.size() >= size) {
			return false;
		}

		target[text.copy(target, size - 1)] = '\0';
	}

	return true;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_getaddrinfo(const char *host, const char *service, const struct addrinfo *hints, struct addrinfo **list)
{
	pthread_testcancel();
	const struct addrinfo any {};
	const struct addrinfo &wanted = hints ? *hints : any;
	constexpr int FLAGS = AI_PASSIVE | AI_CANONNAME | AI_NUMERICHOST | AI_NUMERICSERV | AI_ALL | AI_ADDRCONFIG | AI_V4MAPPED;

	if (wanted.ai_flags & ~FLAGS) {
		return EAI_BADFLAGS; // Windows ignores what it does not know
	}

	std::vector<HostAddress> addresses;
	std::string canonical_name;
	const int error = eai_from_windows(resolve(host, service, wanted.ai_flags, wanted.ai_family, wanted.ai_socktype,
					   wanted.ai_protocol, addresses, canonical_name));

	if (error) {
		return error;
	}

	struct addrinfo **last = list;

	for (const HostAddress &address : with_types(addresses)) {
		AddressEntry *const block = new AddressEntry{{}, address.address, canonical_name};
		block->entry.ai_flags = wanted.ai_flags;
		block->entry.ai_family = address.family;
		block->entry.ai_socktype = address.type;
		block->entry.ai_protocol = address.protocol;
		block->entry.ai_addrlen = address.address.length;
		block->entry.ai_addr = block->address.get();

		if ((wanted.ai_flags & AI_CANONNAME) && last == list) {
			block->entry.ai_canonname = &block->canonical_name[0];
		}

		*last = &block->entry;
		last = &block->entry.ai_next;
	}

	return 0;
}

void px4_posix_freeaddrinfo(struct addrinfo *list)
{
	while (list) {
		AddressEntry *const block = reinterpret_cast<AddressEntry *>(list);
		list = list->ai_next;
		delete block;
	}
}

const char *px4_posix_gai_strerror(int error)
{
	switch (error) {
	case 0:
		return "Success";

	case EAI_AGAIN:
		return "Temporary failure in name resolution";

	case EAI_BADFLAGS:
		return "Bad value for ai_flags";

	case EAI_FAIL:
		return "Non-recoverable failure in name resolution";

	case EAI_FAMILY:
		return "Address family not supported";

	case EAI_MEMORY:
		return "Memory allocation failure";

	case EAI_NONAME:
		return "Name or service not known";

	case EAI_OVERFLOW:
		return "Result too large for the buffer";

	case EAI_SERVICE:
		return "Service not supported for the type of the socket";

	case EAI_SOCKTYPE:
		return "Type of the socket not supported";

	case EAI_SYSTEM:
		return "System error";

	default:
		return "Unknown error";
	}
}

int px4_posix_getnameinfo(const struct sockaddr *address, socklen_t length, char *host, socklen_t host_size,
			  char *service, socklen_t service_size, int flags)
{
	pthread_testcancel();

	if (!(host && host_size) && !(service && service_size)) {
		return EAI_NONAME;
	}

	std::string host_name;
	std::string service_name;
	const int error = eai_from_windows(resolve_address(address, length, flags & ~NI_NUMERICSCOPE, host_name, service_name));

	if (error) {
		return error;
	}

	return copy_text(host_name, host, host_size) && copy_text(service_name, service, service_size) ? 0 : EAI_OVERFLOW;
}

int px4_posix_inet_aton(const char *text, uint32_t *address)
{
	uint32_t value = 0;

	for (int part = 0;; ++part) {
		if (*text < '0' || *text > '9') {
			return 0;
		}

		// Decimal, octal with a leading 0, hexadecimal with 0x
		char *end;
		const unsigned long long number = strtoull(text, &end, 0);
		text = end;

		if (*text == '.' && part < 3 && number <= 255) {
			value |= static_cast<uint32_t>(number) << (24 - 8 * part);
			++text;
			continue;
		}

		// The last part fills all bytes that are left: "127.1" is 127.0.0.1
		if (number > (UINT64_C(0xffffffff) >> (8 * part)) || (*text && *text != ' ' && *text != '\n' && *text != '\t')) {
			return 0;
		}

		*address = htonl(value | static_cast<uint32_t>(number));
		return 1;
	}
}

char *px4_posix_inet_ntoa(uint32_t address)
{
	static thread_local char text[INET_ADDRSTRLEN];
	px4_posix_inet_ntop(AF_INET, &address, text, sizeof(text));
	return text;
}

const char *px4_posix_inet_ntop(int family, const void *address, char *buffer, socklen_t size)
{
	const unsigned char *const bytes = static_cast<const unsigned char *>(address);
	std::string text;

	if (family == AF_INET) {
		for (int i = 0; i < 4; ++i) {
			text += (i ? "." : "") + std::to_string(bytes[i]);
		}

	} else if (family == AF_INET6) {
		unsigned char value[16];
		std::copy_n(bytes, sizeof(value), value);
		text = format_ipv6(value);

	} else {
		errno = EAFNOSUPPORT;
		return nullptr;
	}

	if (text.size() >= size) {
		errno = ENOSPC;
		return nullptr;
	}

	buffer[text.copy(buffer, text.size())] = '\0';
	return buffer;
}

int px4_posix_inet_pton(int family, const char *text, void *address)
{
	unsigned char *const bytes = static_cast<unsigned char *>(address);

	if (family == AF_INET6) {
		unsigned char value[16];

		if (!parse_ipv6(text, value)) {
			return 0;
		}

		std::copy_n(value, sizeof(value), bytes);
		return 1;
	}

	if (family != AF_INET) {
		return fail(EAFNOSUPPORT);
	}

	// Four decimal numbers, unlike in inet_aton()
	unsigned char value[4];

	for (int i = 0; i < 4; ++i) {
		int number = 0;
		int digits = 0;

		for (; *text >= '0' && *text <= '9' && digits < 3; ++text, ++digits) {
			number = number * 10 + (*text - '0');
		}

		if (!digits || number > 255 || *text != (i < 3 ? '.' : '\0')) {
			return 0;
		}

		value[i] = static_cast<unsigned char>(number);
		text += i < 3;
	}

	std::copy_n(value, sizeof(value), bytes);
	return 1;
}
