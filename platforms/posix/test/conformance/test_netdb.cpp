/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_netdb.cpp
 *
 * Addresses as text and names of hosts, services and protocols.
 */

#include "reference_gaps.h"
#include "sockets.h"

#include <netdb.h>
#include <string.h>

#include <algorithm>
#include <memory>
#include <thread>

using conformance::loopback;

namespace
{

/** Small containers have no list of services and protocols. A system without /etc/passwd keeps them elsewhere. */
bool is_left_out(const char *list)
{
	return access(list, F_OK) == -1 && access("/etc/passwd", F_OK) == 0;
}

struct Lookup {
	Lookup(const char *host, const char *service, int flags = 0, int family = AF_UNSPEC, int type = 0)
	{
		addrinfo hints{};
		hints.ai_flags = flags;
		hints.ai_family = family;
		hints.ai_socktype = type;
		error = getaddrinfo(host, service, &hints, &list);
	}

	~Lookup()
	{
		if (error == 0) {
			freeaddrinfo(list);
		}
	}

	const sockaddr_in &ipv4() const { return *reinterpret_cast<const sockaddr_in *>(list->ai_addr); }

	int error;
	addrinfo *list{nullptr};
};

} // namespace

TEST(Address, NumbersHaveTheOrderOfTheNetwork)
{
	// THEN: the first byte in memory is the highest one
	const uint32_t host = 0x01020304;
	const uint32_t network = htonl(host);
	const uint16_t port = htons(0x0102);
	EXPECT_EQ(memcmp(&network, "\x01\x02\x03\x04", 4), 0);
	EXPECT_EQ(memcmp(&port, "\x01\x02", 2), 0);
	EXPECT_EQ(ntohl(network), host);
	EXPECT_EQ(ntohs(port), 0x0102);
}

TEST(Address, TextBecomesANumber)
{
	const struct {
		const char *text;
		uint32_t value;
	} good[] {
		{"127.0.0.1", 0x7f000001}, {"192.168.1.255", 0xc0a801ff}, {"0.0.0.0", 0}, {"255.255.255.254", 0xfffffffe},
		// The older functions also read one to three parts and other bases
		{"127.1", 0x7f000001}, {"10.1.2", 0x0a010002}, {"0x7f000001", 0x7f000001}, {"0x7f.1", 0x7f000001}, {"010.0.0.1", 0x08000001},
	};

	for (const auto &address : good) {
		in_addr result{};
		EXPECT_NE(inet_aton(address.text, &result), 0) << address.text;
		EXPECT_EQ(ntohl(result.s_addr), address.value) << address.text;
		EXPECT_EQ(ntohl(inet_addr(address.text)), address.value) << address.text;
	}

	for (const char *text : {"", "localhost", "256.0.0.1", "1.2.3.4.5", "1.2.3.", "1.2.3.4x"}) {
		in_addr result{};
		EXPECT_EQ(inet_aton(text, &result), 0) << text;
		EXPECT_EQ(inet_addr(text), INADDR_NONE) << text;
	}
}

TEST(Address, TheStrictFunctionsReadBothFamilies)
{
	unsigned char bytes[16];

	// THEN: only four decimal parts are an address
	EXPECT_EQ(inet_pton(AF_INET, "192.168.0.10", bytes), 1);
	EXPECT_EQ(memcmp(bytes, "\xc0\xa8\x00\x0a", 4), 0);

	for (const char *text : {"", "127.1", "0x7f.0.0.1", "1.2.3.4.5", "1.2.3.256", "::1", "1.2.3.4 "}) {
		EXPECT_EQ(inet_pton(AF_INET, text, bytes), 0) << text;
	}

	EXPECT_EQ(inet_pton(AF_INET6, "2001:db8::ff:1.2.3.4", bytes), 1);
	EXPECT_EQ(memcmp(bytes, "\x20\x01\x0d\xb8\0\0\0\0\0\0\0\xff\x01\x02\x03\x04", 16), 0);

	for (const char *text : {"", "1.2.3.4", ":::1", "1:2:3:4:5:6:7:8:9", "12345::"}) {
		EXPECT_EQ(inet_pton(AF_INET6, text, bytes), 0) << text;
	}

	EXPECT_ERRNO(inet_pton(12345, "127.0.0.1", bytes), EAFNOSUPPORT);
}

TEST(Address, ANumberBecomesText)
{
	const in_addr address = loopback().sin_addr;
	EXPECT_STREQ(inet_ntoa(address), "127.0.0.1");
	char text[INET6_ADDRSTRLEN];
	static_assert(INET_ADDRSTRLEN == 16 && INET6_ADDRSTRLEN == 46, "the lengths of POSIX");
	EXPECT_EQ(inet_ntop(AF_INET, &address, text, INET_ADDRSTRLEN), text);
	EXPECT_STREQ(text, "127.0.0.1");
	EXPECT_EQ(inet_ntop(AF_INET, &address, text, 10), text);
	EXPECT_NULL_ERRNO(inet_ntop(AF_INET, &address, text, 9), ENOSPC);
	EXPECT_NULL_ERRNO(inet_ntop(12345, &address, text, sizeof(text)), EAFNOSUPPORT);

	// THEN: the longest row of zeros is left out once
	for (const char *form : {"::", "::1", "2001:db8::1", "fe80::1:0:0:2", "1:2:3:4:5:6:7:8", "::ffff:1.2.3.4"}) {
		in6_addr number{};
		EXPECT_EQ(inet_pton(AF_INET6, form, &number), 1);
		EXPECT_EQ(inet_ntop(AF_INET6, &number, text, sizeof(text)), text);
		EXPECT_STREQ(text, form);
	}

	EXPECT_NULL_ERRNO(inet_ntop(AF_INET6, &in6addr_loopback, text, 3), ENOSPC);
}

TEST(Address, KindsOfIpv6CanBeToldApart)
{
	const auto address = [](const char *text) {
		in6_addr number{};
		EXPECT_EQ(inet_pton(AF_INET6, text, &number), 1);
		return number;
	};
	const in6_addr any = address("::"), local = address("::1"), multicast = address("ff02::1"), link = address("fe80::1"),
		       site = address("fec0::1"),
		       mapped = address("::ffff:1.2.3.4"), global = address("2001:db8::1");
	EXPECT_TRUE(IN6_IS_ADDR_UNSPECIFIED(&any));
	EXPECT_FALSE(IN6_IS_ADDR_UNSPECIFIED(&local));
	EXPECT_TRUE(IN6_IS_ADDR_LOOPBACK(&local));
	EXPECT_FALSE(IN6_IS_ADDR_LOOPBACK(&any));
	EXPECT_TRUE(IN6_IS_ADDR_MULTICAST(&multicast));
	EXPECT_FALSE(IN6_IS_ADDR_MULTICAST(&global));
	EXPECT_TRUE(IN6_IS_ADDR_LINKLOCAL(&link));
	EXPECT_FALSE(IN6_IS_ADDR_LINKLOCAL(&site));
	EXPECT_TRUE(IN6_IS_ADDR_SITELOCAL(&site));
	EXPECT_TRUE(IN6_IS_ADDR_V4MAPPED(&mapped));
	EXPECT_FALSE(IN6_IS_ADDR_V4MAPPED(&global));
	EXPECT_TRUE(IN6_IS_ADDR_MC_LINKLOCAL(&multicast));
	EXPECT_FALSE(IN6_IS_ADDR_MC_GLOBAL(&multicast));
	EXPECT_EQ(memcmp(&in6addr_any, &any, sizeof(any)), 0);
	EXPECT_EQ(memcmp(&in6addr_loopback, &local, sizeof(local)), 0);
	const in6_addr initialized = IN6ADDR_LOOPBACK_INIT;
	EXPECT_EQ(memcmp(&initialized, &local, sizeof(local)), 0);
}

TEST(Getaddrinfo, FindsTheOwnMachine)
{
	// WHEN: the name in the start-up scripts of the simulator is looked up
	const Lookup lookup("localhost", "14550", 0, AF_INET, SOCK_DGRAM);
	ASSERT_EQ(lookup.error, 0) << gai_strerror(lookup.error);

	// THEN: the result can be used for a socket as it is
	EXPECT_EQ(lookup.list->ai_family, AF_INET);
	EXPECT_EQ(lookup.list->ai_socktype, SOCK_DGRAM);
	EXPECT_EQ(lookup.list->ai_protocol, IPPROTO_UDP);
	EXPECT_EQ(lookup.list->ai_addrlen, sizeof(sockaddr_in));
	EXPECT_EQ(lookup.ipv4().sin_family, AF_INET);
	EXPECT_EQ(lookup.ipv4().sin_port, htons(14550));
	EXPECT_EQ(lookup.ipv4().sin_addr.s_addr, htonl(INADDR_LOOPBACK));
	const conformance::Fd fd{socket(lookup.list->ai_family, lookup.list->ai_socktype, lookup.list->ai_protocol)};
	EXPECT_EQ(connect(fd, lookup.list->ai_addr, lookup.list->ai_addrlen), 0);
}

TEST(Getaddrinfo, TakesNumbersWithoutLookingAnywhere)
{
	const Lookup lookup("192.0.2.1", "80", AI_NUMERICHOST | AI_NUMERICSERV, AF_UNSPEC, SOCK_STREAM);
	ASSERT_EQ(lookup.error, 0) << gai_strerror(lookup.error);
	EXPECT_EQ(ntohl(lookup.ipv4().sin_addr.s_addr), 0xc0000201);
	EXPECT_EQ(ntohs(lookup.ipv4().sin_port), 80);
	EXPECT_EQ(lookup.list->ai_next, nullptr);

	// THEN: without a type there is one result for each
	const Lookup every("192.0.2.1", "80", AI_NUMERICHOST);
	ASSERT_EQ(every.error, 0);
	bool stream = false, datagram = false;

	for (const addrinfo *entry = every.list; entry; entry = entry->ai_next) {
		stream |= entry->ai_socktype == SOCK_STREAM;
		datagram |= entry->ai_socktype == SOCK_DGRAM;
	}

	EXPECT_TRUE(stream && datagram);

	const Lookup ipv6("::1", "80", AI_NUMERICHOST, AF_INET6, SOCK_STREAM);
	ASSERT_EQ(ipv6.error, 0) << gai_strerror(ipv6.error);
	EXPECT_EQ(ipv6.list->ai_family, AF_INET6);
	const sockaddr_in6 &address = *reinterpret_cast<const sockaddr_in6 *>(ipv6.list->ai_addr);
	EXPECT_TRUE(IN6_IS_ADDR_LOOPBACK(&address.sin6_addr));
	EXPECT_EQ(ntohs(address.sin6_port), 80);
}

TEST(Getaddrinfo, GivesAddressesForServers)
{
	// THEN: without a host the address is that of this machine, or any address for a server
	const Lookup own(nullptr, "80", 0, AF_INET, SOCK_STREAM);
	ASSERT_EQ(own.error, 0);
	EXPECT_EQ(own.ipv4().sin_addr.s_addr, htonl(INADDR_LOOPBACK));
	const Lookup any(nullptr, "80", AI_PASSIVE, AF_INET, SOCK_STREAM);
	ASSERT_EQ(any.error, 0);
	EXPECT_EQ(any.ipv4().sin_addr.s_addr, htonl(INADDR_ANY));
	const Lookup canonical("127.0.0.1", nullptr, AI_CANONNAME, AF_INET, SOCK_STREAM);
	ASSERT_EQ(canonical.error, 0);
	EXPECT_EQ(canonical.ipv4().sin_port, 0);
#ifndef LACKS_CANONNAME_OF_NUMBER
	EXPECT_STREQ(canonical.list->ai_canonname, "127.0.0.1");
#endif
}

TEST(Getaddrinfo, SaysWhatIsWrong)
{
	EXPECT_EQ(Lookup("localhost", "80", AI_NUMERICHOST).error, EAI_NONAME);
	EXPECT_EQ(Lookup("127.0.0.1", "http", AI_NUMERICSERV, AF_INET, SOCK_STREAM).error, EAI_NONAME);
	EXPECT_EQ(Lookup(nullptr, nullptr).error, EAI_NONAME);
	EXPECT_EQ(Lookup("127.0.0.1", "80", 0, 12345).error, EAI_FAMILY);
#ifndef LACKS_ADDRINFO_ERRORS
	EXPECT_EQ(Lookup("127.0.0.1", "80", 0, AF_INET, 777).error, EAI_SOCKTYPE);
	EXPECT_EQ(Lookup("127.0.0.1", "conformance-no-service", 0, AF_INET, SOCK_STREAM).error, EAI_SERVICE);
	EXPECT_EQ(Lookup("127.0.0.1", nullptr, 0x40000000).error, EAI_BADFLAGS);
#endif

	// THEN: a name that never exists is not found, or cannot be asked for without a network
	const int unknown = Lookup("conformance.invalid", nullptr, 0, AF_INET).error;
	EXPECT_TRUE(unknown == EAI_NONAME || unknown == EAI_AGAIN || unknown == EAI_FAIL) << gai_strerror(unknown);

	// THEN: each error has a text of its own
	std::vector<std::string> texts;

	for (int error : {EAI_AGAIN, EAI_BADFLAGS, EAI_FAIL, EAI_FAMILY, EAI_MEMORY, EAI_NONAME, EAI_OVERFLOW, EAI_SERVICE, EAI_SOCKTYPE, EAI_SYSTEM}) {
		texts.emplace_back(gai_strerror(error));
		EXPECT_NE(texts.back(), "");
	}

	std::sort(texts.begin(), texts.end());
	EXPECT_EQ(std::unique(texts.begin(), texts.end()), texts.end());
	EXPECT_STRNE(gai_strerror(9999), "");
}

TEST(Getnameinfo, TurnsAnAddressIntoText)
{
	sockaddr_in address = loopback(8080);
	char host[NI_MAXHOST], service[NI_MAXSERV];
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), host, sizeof(host), service, sizeof(service),
			      NI_NUMERICHOST | NI_NUMERICSERV), 0);
	EXPECT_STREQ(host, "127.0.0.1");
	EXPECT_STREQ(service, "8080");

	// THEN: each part can be left out, and a short buffer is an error
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), nullptr, 0, service, sizeof(service), NI_NUMERICSERV), 0);
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), host, 5, nullptr, 0, NI_NUMERICHOST), EAI_OVERFLOW);
	address.sin_family = static_cast<sa_family_t>(123);
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), host, sizeof(host), nullptr, 0, NI_NUMERICHOST), EAI_FAMILY);

	// WHEN: a name is required for an address that has none
	sockaddr_in nobody = loopback();
	nobody.sin_addr.s_addr = htonl(0xc0000201);
	const int error = getnameinfo(conformance::generic(nobody), sizeof(nobody), host, sizeof(host), nullptr, 0, NI_NAMEREQD);
	EXPECT_TRUE(error == EAI_NONAME || error == EAI_AGAIN || error == EAI_FAIL) << gai_strerror(error);
}

TEST(HostDatabase, FindsNamesWithTheOlderFunction)
{
	// WHEN: the simulator interface looks up its host
	const hostent *const host = gethostbyname("localhost");
	ASSERT_NE(host, nullptr);
	EXPECT_EQ(host->h_addrtype, AF_INET);
	EXPECT_EQ(host->h_length, 4);
	ASSERT_NE(host->h_addr_list[0], nullptr);
	const uint32_t expected = htonl(INADDR_LOOPBACK);
	EXPECT_EQ(memcmp(host->h_addr_list[0], &expected, 4), 0);

	// THEN: an unknown name gives no pointer to a wrong host
	EXPECT_EQ(gethostbyname("conformance.invalid"), nullptr);
	EXPECT_NE(h_errno, 0);
	const hostent *const number = gethostbyname("192.0.2.1");
	ASSERT_NE(number, nullptr);
	EXPECT_EQ(memcmp(number->h_addr_list[0], "\xc0\x00\x02\x01", 4), 0);
}

TEST(HostDatabase, CanBeReadFromTheStart)
{
	// THEN: two passes give the same number of entries
	int counts[2] {};

	for (int &count : counts) {
		sethostent(1);

		while (const hostent *host = gethostent()) {
			EXPECT_STRNE(host->h_name, "");
			count++;
		}

		endhostent();
	}

	EXPECT_EQ(counts[0], counts[1]);

	for (int &count : counts) {
		count = 0;
		setnetent(1);

		while (const netent *network = getnetent()) {
			EXPECT_STRNE(network->n_name, "");
			count++;
		}

		endnetent();
	}

	EXPECT_EQ(counts[0], counts[1]);
	EXPECT_EQ(getnetbyname("conformance-no-network"), nullptr);

	// THEN: an entry can be found by its name and its number
	setnetent(1);
	const netent *const first = getnetent();

	if (first) {
		const std::string name = first->n_name;
		const uint32_t number = first->n_net;
		const netent *found = getnetbyname(name.c_str());
		ASSERT_NE(found, nullptr);
		EXPECT_EQ(found->n_net, number);
		found = getnetbyaddr(number, AF_INET);
		ASSERT_NE(found, nullptr);
		EXPECT_EQ(found->n_net, number);
	}

	endnetent();
}

TEST(ProtocolDatabase, KnowsUdpAndTcp)
{
	if (is_left_out("/etc/protocols")) {
		GTEST_SKIP() << "this system has no list of protocols";
	}

	const protoent *entry = getprotobyname("udp");
	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->p_proto, IPPROTO_UDP);
	entry = getprotobynumber(6);
	ASSERT_NE(entry, nullptr);
	EXPECT_STREQ(entry->p_name, "tcp");
	EXPECT_EQ(getprotobyname("conformance"), nullptr);
	EXPECT_EQ(getprotobynumber(54321), nullptr);

	setprotoent(1);
	bool found = false;

	while ((entry = getprotoent())) {
		found |= entry->p_proto == IPPROTO_TCP;
	}

	endprotoent();
	EXPECT_TRUE(found);
}

TEST(ServiceDatabase, KnowsHttp)
{
	if (is_left_out("/etc/services")) {
		GTEST_SKIP() << "this system has no list of services";
	}

	const servent *entry = getservbyname("http", "tcp");
	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->s_port, htons(80));
	EXPECT_STREQ(entry->s_proto, "tcp");
	entry = getservbyport(htons(80), "tcp");
	ASSERT_NE(entry, nullptr);
	EXPECT_STREQ(entry->s_name, "http");
	EXPECT_NE(getservbyname("http", nullptr), nullptr);
	EXPECT_EQ(getservbyname("conformance", "tcp"), nullptr);
	EXPECT_EQ(getservbyport(htons(80), "conformance"), nullptr);

	setservent(1);
	bool found = false;

	while ((entry = getservent())) {
		found |= entry->s_port == htons(80);
	}

	endservent();
	EXPECT_TRUE(found);

	const Lookup lookup("127.0.0.1", "http", 0, AF_INET, SOCK_STREAM);
	ASSERT_EQ(lookup.error, 0);
	EXPECT_EQ(lookup.ipv4().sin_port, htons(80));
}

TEST(HostDatabase, CanBeUsedByManyThreads)
{
	std::vector<std::thread> threads;
	threads.reserve(8);

	for (int t = 0; t < 8; t++) {
		threads.emplace_back([t] {
			for (int i = 0; i < 20; i++)
			{
				const std::string service = std::to_string(1000 + t);
				const Lookup lookup("localhost", service.c_str(), 0, AF_INET, SOCK_STREAM);
				ASSERT_EQ(lookup.error, 0);
				EXPECT_EQ(ntohs(lookup.ipv4().sin_port), 1000 + t);
			}
		});
	}

	for (std::thread &thread : threads) {
		thread.join();
	}
}
