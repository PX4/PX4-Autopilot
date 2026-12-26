/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_interface.cpp
 *
 * Network interfaces and the requests of ioctl() that PX4 uses.
 */

#include "files.h"
#include "reference_gaps.h"
#include "sockets.h"

#include <ifaddrs.h>
#include <net/if.h>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>

#include <algorithm>

using conformance::Fd;

namespace
{

/** The names of all interfaces, or nothing on a machine without any, such as Wine in a container. */
std::vector<std::pair<unsigned, std::string>> interfaces()
{
	std::vector<std::pair<unsigned, std::string>> list;
	struct if_nameindex *const all = if_nameindex();
	EXPECT_NE(all, nullptr);

	for (const struct if_nameindex *entry = all; entry && entry->if_index != 0; entry++) {
		list.emplace_back(entry->if_index, entry->if_name);
	}

	if (all) {
		if_freenameindex(all);
	}

	return list;
}

uint32_t address_in(const sockaddr *address)
{
	return address && address->sa_family == AF_INET ? ntohl(reinterpret_cast<const sockaddr_in *>(address)->sin_addr.s_addr) : 0;
}

} // namespace

TEST(Interface, HasANameAndANumber)
{
	const auto list = interfaces();

	for (const auto &entry : list) {
		// THEN: each leads to the other
		char name[IF_NAMESIZE] {};
		EXPECT_EQ(if_nametoindex(entry.second.c_str()), entry.first);
		EXPECT_EQ(if_indextoname(entry.first, name), name);
		EXPECT_EQ(name, entry.second);
		EXPECT_LT(entry.second.size(), static_cast<size_t>(IF_NAMESIZE));
		EXPECT_EQ(std::count_if(list.begin(), list.end(), [&](const auto & other) { return other.first == entry.first; }), 1);
	}

	errno = 0;
	EXPECT_EQ(if_nametoindex("conformance0"), 0u);
	EXPECT_TRUE(errno == ENODEV || errno == ENXIO) << strerror(errno);
	char name[IF_NAMESIZE];
	EXPECT_NULL_ERRNO(if_indextoname(123456, name), ENXIO);
}

TEST(Interface, TheLoopbackIsAmongTheAddresses)
{
	ifaddrs *all = nullptr;
	ASSERT_EQ(getifaddrs(&all), 0);
	int ipv4 = 0;
	bool found = false;

	for (const ifaddrs *entry = all; entry; entry = entry->ifa_next) {
		EXPECT_STRNE(entry->ifa_name, "");

		if (entry->ifa_addr && entry->ifa_addr->sa_family == AF_INET) {
			ipv4++;
			EXPECT_NE(if_nametoindex(entry->ifa_name), 0u) << entry->ifa_name;

			if (address_in(entry->ifa_addr) == INADDR_LOOPBACK) {
				found = true;
				EXPECT_EQ(address_in(entry->ifa_netmask), 0xff000000);
				EXPECT_TRUE(entry->ifa_flags & IFF_LOOPBACK);
				EXPECT_TRUE(entry->ifa_flags & IFF_UP);
			}
		}
	}

	freeifaddrs(all);
	EXPECT_TRUE(found || ipv4 == 0);
	EXPECT_EQ(interfaces().empty(), ipv4 == 0);
}

#ifndef LACKS_SIOCGIFCONF_SIZE
TEST(Interface, RequestsAnswerWhatMavlinkAsks)
{
	// WHEN: MAVLink asks how much room the list of interfaces needs, and then for the list
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	ifconf list{};
	ASSERT_EQ(ioctl(fd, SIOCGIFCONF, &list), 0);
	ASSERT_EQ(list.ifc_len % sizeof(ifreq), 0u);
	std::vector<ifreq> entries(list.ifc_len / sizeof(ifreq) + 1);
	list.ifc_req = entries.data();
	list.ifc_len = static_cast<int>(entries.size() * sizeof(ifreq));
	ASSERT_EQ(ioctl(fd, SIOCGIFCONF, &list), 0);
	const size_t count = list.ifc_len / sizeof(ifreq);
	EXPECT_LE(count, entries.size() - 1);

	for (size_t i = 0; i < count; i++) {
		// THEN: every entry has a name and an address, and more can be asked with the name
		ifreq request = entries[i];
		EXPECT_EQ(request.ifr_addr.sa_family, AF_INET);
		const uint32_t address = address_in(&request.ifr_addr);
		EXPECT_NE(address, 0u);
		EXPECT_EQ(ioctl(fd, SIOCGIFNETMASK, &request), 0) << request.ifr_name;
		const uint32_t mask = address_in(&request.ifr_netmask);

		if (address == INADDR_LOOPBACK) {
			EXPECT_EQ(mask, 0xff000000);
		}

		request = entries[i];
		EXPECT_EQ(ioctl(fd, SIOCGIFFLAGS, &request), 0) << request.ifr_name;
		EXPECT_TRUE(request.ifr_flags & IFF_UP) << request.ifr_name;
		const bool broadcast = request.ifr_flags & IFF_BROADCAST;
		EXPECT_EQ((request.ifr_flags & IFF_LOOPBACK) != 0, (address >> 24) == 127);
		request = entries[i];
		EXPECT_EQ(ioctl(fd, SIOCGIFADDR, &request), 0) << request.ifr_name;
		EXPECT_NE(address_in(&request.ifr_addr), 0u);

		if (broadcast && mask != 0xffffffff) {
			request = entries[i];
			EXPECT_EQ(ioctl(fd, SIOCGIFBRDADDR, &request), 0) << request.ifr_name;
		}
	}

	// THEN: an interface that does not exist is an error
	ifreq request{};
	strncpy(request.ifr_name, "conformance0", sizeof(request.ifr_name) - 1);
	EXPECT_ERRNO(ioctl(fd, SIOCGIFNETMASK, &request), ENODEV);
	EXPECT_ERRNO(ioctl(fd, SIOCGIFFLAGS, &request), ENODEV);
}
#endif

using Request = conformance::TempDirectory;

TEST_F(Request, TellsHowMuchCanBeRead)
{
	int available = -1;

	// WHEN: a stream has some bytes, a datagram socket one datagram
	const conformance::TcpPair stream;
	EXPECT_EQ(ioctl(stream.first, FIONREAD, &available), 0);
	EXPECT_EQ(available, 0);
	EXPECT_EQ(write(stream.second, "12345", 5), 5);
	const conformance::Stopwatch time;

	while (available < 5 && time.seconds() < 20) {
		EXPECT_EQ(ioctl(stream.first, FIONREAD, &available), 0);
	}

	EXPECT_EQ(available, 5);
	const conformance::UdpPair datagram;
	EXPECT_EQ(write(datagram.second, "1234567", 7), 7);
	pollfd entry{datagram.first, POLLIN, 0};
	EXPECT_EQ(poll(&entry, 1, 5000), 1);
	EXPECT_EQ(ioctl(datagram.first, FIONREAD, &available), 0);
	EXPECT_GE(available, 7);

	// WHEN: a file is read to a certain position
	conformance::write_file(path("data"), "0123456789");
	const Fd file{open(path("data").c_str(), O_RDONLY)};
	EXPECT_EQ(lseek(file, 4, SEEK_SET), 4);
	EXPECT_EQ(ioctl(file, FIONREAD, &available), 0);
	EXPECT_EQ(available, 6);
}

TEST_F(Request, SwitchesBlockingOff)
{
	const conformance::UdpPair pair;
	const conformance::Pipe pipe;

	for (int fd : {static_cast<int>(pair.first), static_cast<int>(pipe.reader)}) {
		// WHEN: the mode is set with the request that the DDS client uses
		int on = 1;
		EXPECT_EQ(ioctl(fd, FIONBIO, &on), 0);

		// THEN: it is the same mode as that of fcntl()
		EXPECT_TRUE(fcntl(fd, F_GETFL) & O_NONBLOCK);
		char data;
		EXPECT_ERRNO(read(fd, &data, 1), {EAGAIN, EWOULDBLOCK});
		on = 0;
		EXPECT_EQ(ioctl(fd, FIONBIO, &on), 0);
		EXPECT_FALSE(fcntl(fd, F_GETFL) & O_NONBLOCK);
	}
}

TEST_F(Request, SaysWhatIsWrong)
{
	int value = 0;
	EXPECT_ERRNO(ioctl(-1, FIONREAD, &value), EBADF);
	conformance::write_file(path("data"), "");
	EXPECT_ERRNO(ioctl(Fd{open(path("data").c_str(), O_RDONLY)}, TIOCGWINSZ, &value), ENOTTY);
	EXPECT_ERRNO(ioctl(conformance::Pipe().reader, 0x7777, &value), {ENOTTY, EINVAL});
}
