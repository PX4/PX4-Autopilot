/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file netdb_files.cpp
 *
 * The older functions of <netdb.h>: gethostbyname(), and the lists of hosts, networks, protocols and
 * services. Windows has these lists too, as files in System32\drivers\etc with the form of those that
 * a POSIX system has in /etc.
 */

#include "network.h"
#include "path.h"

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

using Words = std::vector<std::string>;

/** A line of a list. */
struct Entry {
	std::string name;
	Words aliases;
	unsigned int number;  ///< of a network, a protocol, or a port, in the byte order of the host
	std::string protocol; ///< of a service
	std::string address;  ///< of a host
};

bool parse_host(const Words &words, Entry &entry)
{
	entry.address = words[0];
	entry.name = words[1];
	return true;
}

bool parse_network(const Words &words, Entry &entry)
{
	// The parts on the right may be missing: 127 is 127.0.0.0
	std::string address = words[1];

	for (auto dots = std::count(address.begin(), address.end(), '.'); dots < 3; ++dots) {
		address += ".0";
	}

	uint32_t number;
	entry.name = words[0];
	const bool is_valid = px4_posix_inet_pton(AF_INET, address.c_str(), &number) == 1;
	entry.number = ntohl(number);
	return is_valid;
}

bool parse_protocol(const Words &words, Entry &entry)
{
	entry.name = words[0];
	entry.number = static_cast<unsigned int>(strtoul(words[1].c_str(), nullptr, 10));
	return true;
}

bool parse_service(const Words &words, Entry &entry)
{
	const size_t slash = words[1].find('/');
	entry.name = words[0];
	entry.number = static_cast<unsigned int>(strtoul(words[1].c_str(), nullptr, 10));
	entry.protocol = slash == std::string::npos ? "" : words[1].substr(slash + 1);
	return !entry.protocol.empty();
}

/** In the order of PX4_POSIX_HOSTS and the others. */
constexpr struct {
	const wchar_t *file;
	bool (*parse)(const Words &words, Entry &entry); ///< gets at least two words
} FORMATS[] {{L"hosts", parse_host}, {L"networks", parse_network}, {L"protocol", parse_protocol}, {L"services", parse_service}};

/** Where each thread is in each list. */
thread_local size_t positions[4];

Words split(const std::string &line)
{
	constexpr char SPACE[] = " \t\r";
	Words words;

	for (size_t start = line.find_first_not_of(SPACE); start != std::string::npos;) {
		const size_t end = std::min(line.find_first_of(SPACE, start), line.size());
		words.push_back(line.substr(start, end - start));
		start = line.find_first_not_of(SPACE, end);
	}

	return words;
}

class List
{
public:
	explicit List(int list) : _parse(FORMATS[list].parse)
	{
		wchar_t directory[MAX_PATH];
		const UINT length = GetSystemDirectoryW(directory, MAX_PATH);
		const std::wstring path = std::wstring(directory, length) + L"\\drivers\\etc\\" + FORMATS[list].file;
		const Handle file(CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
					      OPEN_EXISTING, 0, nullptr));
		char block[4096];
		DWORD size;

		// A list that does not exist is empty
		while (file && ReadFile(file.get(), block, sizeof(block), &size, nullptr) && size) {
			_text.append(block, size);
		}
	}

	/** Finds the next entry from `position` on, and moves the position behind it. */
	bool next(size_t &position, Entry &entry) const
	{
		while (position < _text.size()) {
			const size_t end = std::min(_text.find('\n', position), _text.size());
			const std::string line = _text.substr(position, end - position);
			const Words words = split(line.substr(0, line.find('#')));
			position = end + 1;

			if (words.size() >= 2 && _parse(words, entry)) {
				entry.aliases.assign(words.begin() + 2, words.end());
				return true;
			}
		}

		return false;
	}

	template<typename Condition>
	bool find(Condition &&is_wanted, Entry &entry) const
	{
		size_t position = 0;

		while (next(position, entry)) {
			if (is_wanted(entry)) {
				return true;
			}
		}

		return false;
	}

private:
	bool (*const _parse)(const Words &, Entry &);
	std::string _text;
};

bool is_called(const Entry &entry, const char *name)
{
	return entry.name == name || std::find(entry.aliases.begin(), entry.aliases.end(), name) != entry.aliases.end();
}

/** Room for one result, which stays valid until the next call in the same thread. */
class ResultStorage
{
public:
	void clear() { _used = 0; }

	char *add(const std::string &text)
	{
		const size_t length = std::min(text.size(), sizeof(_text) - 1 - _used);
		char *const start = _text + _used;
		start[text.copy(start, length)] = '\0';
		_used = std::min(_used + length + 1, sizeof(_text) - 1);
		return start;
	}

	char **add_aliases(const Words &aliases)
	{
		const size_t count = std::min(aliases.size(), MOST);

		for (size_t i = 0; i < count; ++i) {
			_aliases[i] = add(aliases[i]);
		}

		_aliases[count] = nullptr;
		return _aliases;
	}

	/** Each address takes 16 bytes of `bytes`. */
	char **add_addresses(const std::vector<Address> &addresses, int length)
	{
		const size_t count = std::min(addresses.size(), MOST);

		for (size_t i = 0; i < count; ++i) {
			const sockaddr *const address = addresses[i].get();
			const void *const source = length == 4 ? static_cast<const void *>(&reinterpret_cast<const sockaddr_in *>(address)->sin_addr)
						   : &reinterpret_cast<const sockaddr_in6 *>(address)->sin6_addr;
			std::copy_n(static_cast<const unsigned char *>(source), length, _bytes[i]);
			_addresses[i] = reinterpret_cast<char *>(_bytes[i]);
		}

		_addresses[count] = nullptr;
		return _addresses;
	}

	struct hostent host;
	struct netent network;
	struct protoent protocol;
	struct servent service;

private:
	static constexpr size_t MOST = 16;

	char _text[2048];
	size_t _used;
	char *_aliases[MOST + 1];
	alignas(in6_addr) unsigned char _bytes[MOST][16];
	char *_addresses[MOST + 1];
};

thread_local ResultStorage storage;
thread_local int host_error;

struct hostent *host_result(const std::string &name, const Words &aliases, int family, const std::vector<Address> &addresses)
{
	storage.clear();
	storage.host.h_name = storage.add(name);
	storage.host.h_aliases = storage.add_aliases(aliases);
	storage.host.h_addrtype = family;
	storage.host.h_length = family == AF_INET ? sizeof(in_addr) : sizeof(in6_addr);
	storage.host.h_addr_list = storage.add_addresses(addresses, storage.host.h_length);
	return &storage.host;
}

struct netent *network_result(bool found, const Entry &entry)
{
	storage.clear();
	storage.network.n_name = storage.add(entry.name);
	storage.network.n_aliases = storage.add_aliases(entry.aliases);
	storage.network.n_addrtype = AF_INET;
	storage.network.n_net = entry.number;
	return found ? &storage.network : nullptr;
}

struct protoent *protocol_result(bool found, const Entry &entry)
{
	storage.clear();
	storage.protocol.p_name = storage.add(entry.name);
	storage.protocol.p_aliases = storage.add_aliases(entry.aliases);
	storage.protocol.p_proto = static_cast<int>(entry.number);
	return found ? &storage.protocol : nullptr;
}

struct servent *service_result(bool found, const Entry &entry)
{
	storage.clear();
	storage.service.s_name = storage.add(entry.name);
	storage.service.s_aliases = storage.add_aliases(entry.aliases);
	storage.service.s_port = htons(static_cast<uint16_t>(entry.number));
	storage.service.s_proto = storage.add(entry.protocol);
	return found ? &storage.service : nullptr;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

void px4_posix_rewind_list(int list)
{
	positions[list] = 0;
}

int *px4_posix_h_errno(void)
{
	return &host_error;
}

struct hostent *px4_posix_gethostbyname(const char *name)
{
	pthread_testcancel();
	std::vector<HostAddress> found;
	std::string canonical_name;

	switch (resolve(name, nullptr, AI_CANONNAME, AF_INET, SOCK_STREAM, 0, found, canonical_name)) {
	case 0: {
			std::vector<Address> addresses;

			for (const HostAddress &address : found) {
				addresses.push_back(address.address);
			}

			return host_result(canonical_name.empty() ? name : canonical_name, {}, AF_INET, addresses);
		}

	case WSAHOST_NOT_FOUND:
		host_error = HOST_NOT_FOUND;
		return nullptr;

	case WSATRY_AGAIN:
		host_error = TRY_AGAIN;
		return nullptr;

	case WSANO_DATA:
		host_error = NO_DATA;
		return nullptr;

	default:
		host_error = NO_RECOVERY;
		return nullptr;
	}
}

struct hostent *px4_posix_gethostent(void)
{
	const List list(PX4_POSIX_HOSTS);
	Entry entry;

	while (list.next(positions[PX4_POSIX_HOSTS], entry)) {
		Address address;
		sockaddr_in *const ipv4 = reinterpret_cast<sockaddr_in *>(address.bytes);
		sockaddr_in6 *const ipv6 = reinterpret_cast<sockaddr_in6 *>(address.bytes);

		if (px4_posix_inet_pton(AF_INET, entry.address.c_str(), &ipv4->sin_addr) == 1) {
			return host_result(entry.name, entry.aliases, AF_INET, {address});
		}

		if (px4_posix_inet_pton(AF_INET6, entry.address.c_str(), &ipv6->sin6_addr) == 1) {
			return host_result(entry.name, entry.aliases, AF_INET6, {address});
		}
	}

	return nullptr;
}

struct netent *px4_posix_getnetbyaddr(uint32_t number, int family)
{
	Entry entry;
	const bool found = family == AF_INET && List(PX4_POSIX_NETWORKS).find([ = ](const Entry & e) { return e.number == number; }, entry);
	return network_result(found, entry);
}

struct netent *px4_posix_getnetbyname(const char *name)
{
	Entry entry;
	const bool found = List(PX4_POSIX_NETWORKS).find([ = ](const Entry & e) { return is_called(e, name); }, entry);
	return network_result(found, entry);
}

struct netent *px4_posix_getnetent(void)
{
	Entry entry;
	const bool found = List(PX4_POSIX_NETWORKS).next(positions[PX4_POSIX_NETWORKS], entry);
	return network_result(found, entry);
}

struct protoent *px4_posix_getprotobyname(const char *name)
{
	Entry entry;
	const bool found = List(PX4_POSIX_PROTOCOLS).find([ = ](const Entry & e) { return is_called(e, name); }, entry);
	return protocol_result(found, entry);
}

struct protoent *px4_posix_getprotobynumber(int number)
{
	Entry entry;
	const bool found = List(PX4_POSIX_PROTOCOLS).find([ = ](const Entry & e) { return static_cast<int>(e.number) == number; }, entry);
	return protocol_result(found, entry);
}

struct protoent *px4_posix_getprotoent(void)
{
	Entry entry;
	const bool found = List(PX4_POSIX_PROTOCOLS).next(positions[PX4_POSIX_PROTOCOLS], entry);
	return protocol_result(found, entry);
}

struct servent *px4_posix_getservbyname(const char *name, const char *protocol)
{
	Entry entry;
	const bool found = List(PX4_POSIX_SERVICES).find([ = ](const Entry & e) {
		return is_called(e, name) && (!protocol || e.protocol == protocol);
	}, entry);
	return service_result(found, entry);
}

struct servent *px4_posix_getservbyport(int port, const char *protocol)
{
	Entry entry;
	const bool found = List(PX4_POSIX_SERVICES).find([ = ](const Entry & e) {
		return htons(static_cast<uint16_t>(e.number)) == port && (!protocol || e.protocol == protocol);
	}, entry);
	return service_result(found, entry);
}

struct servent *px4_posix_getservent(void)
{
	Entry entry;
	const bool found = List(PX4_POSIX_SERVICES).next(positions[PX4_POSIX_SERVICES], entry);
	return service_result(found, entry);
}
