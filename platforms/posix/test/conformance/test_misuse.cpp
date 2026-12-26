/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_misuse.cpp
 *
 * What the functions for sockets, names, interfaces and terminals say when a program calls them in a wrong or unusual
 * order, or with a value that they cannot take.
 */

#include "processes.h"
#include "reference_gaps.h"
#include "sockets.h"

#include <fcntl.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <sys/un.h>

#include <algorithm>
#include <thread>

using conformance::address_of;
using conformance::connect_to;
using conformance::Fd;
using conformance::Stopwatch;

namespace
{

void set_nonblocking(int fd)
{
	EXPECT_EQ(fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK), 0);
}

/** What poll() reports within a time, 0 if nothing. */
short state_of(int fd, short events, int timeout_ms)
{
	pollfd entry{fd, events, 0};
	return poll(&entry, 1, timeout_ms) == 1 ? entry.revents : 0;
}

int option(int fd, int level, int name)
{
	int value = -1;
	socklen_t length = sizeof(value);
	EXPECT_EQ(getsockopt(fd, level, name, &value, &length), 0) << name;
	return value;
}

/** Sockets with a name in the file system. */
class UnixMisuse : public conformance::TempDirectory
{
protected:
	static const sockaddr *generic(const sockaddr_un &address) { return reinterpret_cast<const sockaddr *>(&address); }

	/** Addresses are short, so the name is relative to the working directory. */
	sockaddr_un named(const std::string &name) const
	{
		sockaddr_un address{};
		address.sun_family = AF_UNIX;
		const std::string relative = directory().substr(directory().rfind('/') + 1) + "/" + name;
		strncpy(address.sun_path, relative.c_str(), sizeof(address.sun_path) - 1);
		return address;
	}

	int bind_name(int fd, const std::string &name) const { return bind(fd, generic(named(name)), sizeof(sockaddr_un)); }
	int connect_name(int fd, const std::string &name) const { return connect(fd, generic(named(name)), sizeof(sockaddr_un)); }

	/** A socket that waits for clients at the name "server". */
	Fd server() const
	{
		Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
		EXPECT_EQ(bind_name(fd, "server"), 0) << strerror(errno);
		EXPECT_EQ(listen(fd, 5), 0);
		return fd;
	}
};

} // namespace

TEST_F(UnixMisuse, AnAddressHasToBeAPath)
{
	const Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};

	// WHEN: the address is one of another family
	sockaddr_in internet = conformance::loopback(1);
	EXPECT_POSIX_ERRNO(bind(fd, conformance::generic(internet), sizeof(internet)), EAFNOSUPPORT, EINVAL);
	EXPECT_POSIX_ERRNO(connect(fd, conformance::generic(internet), sizeof(internet)), EAFNOSUPPORT, EINVAL);

	// WHEN: it has no path, or one that does not end
	sockaddr_un address{};
	address.sun_family = AF_UNIX;
	EXPECT_ERRNO(connect(fd, generic(address), offsetof(sockaddr_un, sun_path)), {EINVAL, ENOENT});
	memset(address.sun_path, 'x', sizeof(address.sun_path));
	EXPECT_ERRNO(connect(fd, generic(address), sizeof(address)), {ENAMETOOLONG, ENOENT});
}

TEST_F(UnixMisuse, AServerIsMadeInOneOrder)
{
	// WHEN: a socket without a name is to wait for clients
	const Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
	EXPECT_POSIX_ERRNO(listen(fd, 1), EDESTADDRREQ, EINVAL);
	EXPECT_ERRNO(accept(fd, nullptr, nullptr), EINVAL);

	// WHEN: it gets two names
	EXPECT_EQ(bind_name(fd, "server"), 0);
	EXPECT_ERRNO(bind_name(fd, "second"), EINVAL);

	// THEN: it can listen, also twice, but not connect
	EXPECT_EQ(listen(fd, 1), 0);
	EXPECT_EQ(listen(fd, 5), 0);
#ifndef LACKS_SO_ACCEPTCONN
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_ACCEPTCONN), 1);
#endif
	EXPECT_POSIX_ERRNO(connect_name(fd, "server"), EOPNOTSUPP, EINVAL);

	// WHEN: there is no client
	set_nonblocking(fd);
	EXPECT_ERRNO(accept(fd, nullptr, nullptr), {EAGAIN, EWOULDBLOCK});
}

TEST_F(UnixMisuse, WithoutAConnectionThereIsNoPeer)
{
	const Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
	sockaddr_un address{};
	socklen_t length = sizeof(address);
	char data[4];
	EXPECT_ERRNO(getpeername(fd, reinterpret_cast<sockaddr *>(&address), &length), ENOTCONN);
	EXPECT_POSIX_ERRNO(recv(fd, data, sizeof(data), 0), ENOTCONN, EINVAL);
	EXPECT_ERRNO(send(fd, "x", 1, MSG_NOSIGNAL), ENOTCONN);
	const int result = shutdown(fd, SHUT_RDWR);
	EXPECT_TRUE(result == 0 || errno == ENOTCONN) << strerror(errno); // Linux marks the socket and says nothing

#ifndef LACKS_HANGUP_WITHOUT_PEER
	EXPECT_TRUE(state_of(Fd {socket(AF_UNIX, SOCK_STREAM, 0)}, POLLIN | POLLOUT, 1000) & POLLHUP);
#endif
}

TEST_F(UnixMisuse, AConnectionStaysWithItsPeer)
{
	// GIVEN: a client that is connected
	const Fd listener = server();
	const Fd client{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_name(client, "server"), 0) << strerror(errno);
	const Fd peer{accept(listener, nullptr, nullptr)};
	ASSERT_GE(peer, 0);

	// THEN: it cannot connect again, wait for clients or send to another name
	EXPECT_ERRNO(connect_name(client, "server"), EISCONN);
	EXPECT_POSIX_ERRNO(listen(client, 1), EINVAL, EDESTADDRREQ);
#ifndef LACKS_SENDTO_EISCONN
	const sockaddr_un address = named("server");
	EXPECT_POSIX_ERRNO(sendto(client, "x", 1, MSG_NOSIGNAL, generic(address), sizeof(address)), EISCONN, EOPNOTSUPP);
#endif

	// THEN: the client has no name that the server could see
	sockaddr_un name{};
	socklen_t length = sizeof(name);
	char data[4];
	EXPECT_EQ(write(client, "1", 1), 1);
	EXPECT_EQ(recvfrom(peer, data, sizeof(data), 0, reinterpret_cast<sockaddr *>(&name), &length), 1);
	EXPECT_LT(length, sizeof(name));
}

TEST_F(UnixMisuse, EachDirectionEndsOnItsOwn)
{
	const conformance::UnixPair pair;
	char data[4];

	// WHEN: one side ends sending
	EXPECT_EQ(shutdown(pair.first, SHUT_WR), 0);
	EXPECT_ERRNO(send(pair.first, "x", 1, MSG_NOSIGNAL), EPIPE);
	EXPECT_EQ(recv(pair.second, data, sizeof(data), 0), 0);

	// THEN: it can still receive, until it ends that as well
	EXPECT_EQ(send(pair.second, "2", 1, MSG_NOSIGNAL), 1);
	EXPECT_EQ(recv(pair.first, data, sizeof(data), 0), 1);
	EXPECT_EQ(shutdown(pair.first, SHUT_RD), 0);
	EXPECT_EQ(recv(pair.first, data, sizeof(data), 0), 0);
	EXPECT_TRUE(state_of(pair.first, POLLIN, 1000) & POLLHUP);
#ifndef LACKS_EPIPE_WITHOUT_READER
	EXPECT_ERRNO(send(pair.second, "x", 1, MSG_NOSIGNAL), EPIPE);
#endif
}

TEST_F(UnixMisuse, OptionsWorkWithoutANetwork)
{
	const conformance::UnixPair pair;
	EXPECT_EQ(option(pair.first, SOL_SOCKET, SO_TYPE), SOCK_STREAM);
	EXPECT_GT(option(pair.first, SOL_SOCKET, SO_SNDBUF), 0);
	EXPECT_GT(option(pair.first, SOL_SOCKET, SO_RCVBUF), 0);

	// WHEN: a buffer is to be larger. THEN: the system decides how large it is
	const int wanted = 32768;
	EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_SNDBUF, &wanted, sizeof(wanted)), 0);
	EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_RCVBUF, &wanted, sizeof(wanted)), 0);
	EXPECT_GT(option(pair.first, SOL_SOCKET, SO_SNDBUF), 0);

	const linger lasting{1, 1};
	EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_LINGER, &lasting, sizeof(lasting)), 0);
	const int on = 1;
	EXPECT_POSIX_ERRNO(setsockopt(pair.first, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on)), ENOPROTOOPT, EOPNOTSUPP, EINVAL);
#ifndef LACKS_OPTION_LEVELS
	int value;
	socklen_t length = sizeof(value);
	EXPECT_POSIX_ERRNO(getsockopt(pair.first, IPPROTO_TCP, TCP_NODELAY, &value, &length), ENOPROTOOPT, EOPNOTSUPP, EINVAL);
#endif

	// THEN: the bytes that wait can be counted, and looked at without taking them
	EXPECT_EQ(write(pair.second, "1234", 4), 4);
	int available = 0;
	EXPECT_EQ(ioctl(pair.first, FIONREAD, &available), 0);
	EXPECT_EQ(available, 4);
	char data[8];
	EXPECT_EQ(recv(pair.first, data, sizeof(data), MSG_PEEK), 4);
	EXPECT_EQ(recv(pair.first, data, 2, 0), 2);
	EXPECT_EQ(recv(pair.first, data, sizeof(data), 0), 2);
	EXPECT_EQ(std::string(data, 2), "34");
}

TEST_F(UnixMisuse, TheRestOfALongDatagramIsLost)
{
	const conformance::UnixPair pair(SOCK_DGRAM);
	const std::string first(1000, '1');
	char data[8];
	set_nonblocking(pair.second);
	EXPECT_ERRNO(recv(pair.second, data, sizeof(data), 0), {EAGAIN, EWOULDBLOCK});

	// WHEN: a datagram is longer than the buffer
	EXPECT_EQ(send(pair.first, first.data(), first.size(), 0), 1000);
	EXPECT_EQ(send(pair.first, "22", 2, 0), 2);
	iovec part{data, sizeof(data)};
	msghdr message{};
	message.msg_iov = &part;
	message.msg_iovlen = 1;
	EXPECT_EQ(recvmsg(pair.second, &message, 0), static_cast<ssize_t>(sizeof(data)));
	EXPECT_TRUE(message.msg_flags & MSG_TRUNC);

	// THEN: the next call gets the next datagram
	EXPECT_EQ(recv(pair.second, data, sizeof(data), 0), 2);
	EXPECT_EQ(std::string(data, 2), "22");
}

TEST_F(UnixMisuse, AWriteTakesWhatFits)
{
	const conformance::UnixPair pair;
	set_nonblocking(pair.first);
	const std::string block(50000, 'x');
	size_t sent = 0;
	ssize_t length;

	// WHEN: blocks are written that do not fit any more in the end
	while ((length = write(pair.first, block.data(), block.size())) > 0) {
		sent += length;
	}

	EXPECT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK) << strerror(errno);
	EXPECT_GT(sent, 0u);
	set_nonblocking(pair.second);
	std::string received(1 << 20, ' ');
	size_t got = 0;

	while ((length = read(pair.second, received.data(), received.size())) > 0) {
		got += length;
	}

	EXPECT_EQ(got, sent);

	// WHEN: a blocking write is larger than the room, and the other side reads slowly
	EXPECT_EQ(fcntl(pair.first, F_SETFL, 0), 0);
	EXPECT_EQ(fcntl(pair.second, F_SETFL, 0), 0);
	std::thread reader([&] {
		size_t left = 6 * block.size();

		while (left > 0)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			const ssize_t part = read(pair.second, received.data(), 10000);
			left -= part > 0 ? part : left;
		}
	});

	for (int i = 0; i < 6; i++) {
		EXPECT_EQ(write(pair.first, block.data(), block.size()), static_cast<ssize_t>(block.size()));
	}

	reader.join();
}

TEST_F(UnixMisuse, APairNeedsTwoNumbers)
{
	// GIVEN: a process with one free number
	std::vector<Fd> all;

	while (true) {
		Fd fd{open("/dev/null", O_RDONLY)};

		if (fd < 0) {
			break;
		}

		all.push_back(std::move(fd));
	}

	EXPECT_EQ(errno, EMFILE);
	ASSERT_FALSE(all.empty());
	all.pop_back();

	// THEN: a pair does not fit, and the number is still free
	int fds[2] {-1, -1};
	EXPECT_ERRNO(socketpair(AF_UNIX, SOCK_STREAM, 0, fds), EMFILE);
	EXPECT_GE(Fd{open("/dev/null", O_RDONLY)}, 0);
}

TEST_F(UnixMisuse, UrgentDataAndLargeDatagramsAreRefused)
{
	// Newer versions of Linux have urgent data here as well
	const conformance::UnixPair stream;
	char data;
	const ssize_t sent = send(stream.first, "!", 1, MSG_OOB | MSG_NOSIGNAL);
	EXPECT_TRUE(sent == 1 || errno == EOPNOTSUPP) << strerror(errno);

	if (sent != 1) {
		EXPECT_ERRNO(recv(stream.second, &data, 1, MSG_OOB), {EOPNOTSUPP, EINVAL});
		const int mark = sockatmark(stream.second);
		EXPECT_TRUE(mark == 0 || mark == -1);
	}

	const conformance::UnixPair datagram(SOCK_DGRAM);
	const std::string large(4 << 20, 'x');
	EXPECT_ERRNO(send(datagram.first, large.data(), large.size(), MSG_NOSIGNAL), EMSGSIZE);

	// A type that not every system has here
	int fds[2] {-1, -1};

	if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, fds) == 0) {
		close(fds[0]);
		close(fds[1]);

	} else {
		EXPECT_TRUE(errno == EPROTOTYPE || errno == EPROTONOSUPPORT || errno == ESOCKTNOSUPPORT) << strerror(errno);
	}
}

TEST_F(UnixMisuse, AClientWaitsForItsTurn)
{
	// GIVEN: a server that has not accepted its first client
	Fd listener = server();
	const Fd first{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_name(first, "server"), 0) << strerror(errno);

	// WHEN: a second client does not want to wait
	const Fd second{socket(AF_UNIX, SOCK_STREAM, 0)};
	set_nonblocking(second);
	const bool at_once = connect_name(second, "server") == 0;

	if (!at_once) {
		EXPECT_EQ(errno, EINPROGRESS);
		EXPECT_ERRNO(connect_name(second, "server"), EALREADY);
		EXPECT_EQ(state_of(second, POLLOUT, 30), 0);
	}

	// WHEN: a third one waits for a limited time
	Fd third{socket(AF_UNIX, SOCK_STREAM, 0)};
	const timeval limit{0, 50000};
	EXPECT_EQ(setsockopt(third, SOL_SOCKET, SO_SNDTIMEO, &limit, sizeof(limit)), 0);
	timeval seen{};
	socklen_t length = sizeof(seen);
	EXPECT_EQ(getsockopt(third, SOL_SOCKET, SO_SNDTIMEO, &seen, &length), 0);
	EXPECT_NEAR(static_cast<double>(seen.tv_usec), 50000, 10000);
	const Stopwatch time;

	if (connect_name(third, "server") != 0) {
		EXPECT_EQ(errno, EINPROGRESS);
		EXPECT_GE(time.ms(), 50 - conformance::kEarlyMs);
	}

	third.reset();

	// THEN: the server gets the clients in their order
	const Fd to_first{accept(listener, nullptr, nullptr)};
	EXPECT_TRUE(state_of(second, POLLOUT, 5000) & POLLOUT);
	EXPECT_EQ(option(second, SOL_SOCKET, SO_ERROR), 0);
	const Fd to_second{accept(listener, nullptr, nullptr)};
	char data = 0;
	EXPECT_EQ(write(first, "1", 1), 1);
	EXPECT_EQ(read(to_first, &data, 1), 1);
	EXPECT_EQ(data, '1');
	EXPECT_EQ(write(second, "2", 1), 1);
	EXPECT_EQ(read(to_second, &data, 1), 1);
	EXPECT_EQ(data, '2');
}

TEST_F(UnixMisuse, AClientLearnsThatItsServerIsGone)
{
	// GIVEN: a client in the queue of a server
	Fd listener = server();
	const Fd first{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_name(first, "server"), 0) << strerror(errno);
	const Fd second{socket(AF_UNIX, SOCK_STREAM, 0)};
	set_nonblocking(second);
	const bool at_once = connect_name(second, "server") == 0;

	// WHEN: the server ends
	listener.reset();

	// THEN: the wait ends too
	EXPECT_TRUE(state_of(second, POLLOUT, 5000) & (POLLHUP | POLLERR));

	if (!at_once) {
		EXPECT_EQ(option(second, SOL_SOCKET, SO_ERROR), ECONNREFUSED);
	}
}

TEST(TcpMisuse, AConnectionIsMadeInOneOrder)
{
	// WHEN: a socket that waits for clients is to connect
	const Fd listener = conformance::listening_socket();
	EXPECT_POSIX_ERRNO(connect_to(listener, address_of(listener)), EOPNOTSUPP, EISCONN, EINVAL);

	// WHEN: a connection is asked for twice
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(client);

	if (connect_to(client, address_of(listener)) != 0 && errno == EINPROGRESS) {
		const int again = connect_to(client, address_of(listener));
		EXPECT_TRUE(again == 0 || errno == EALREADY || errno == EISCONN) << strerror(errno);
	}

	EXPECT_TRUE(state_of(client, POLLOUT, 5000) & POLLOUT);
	EXPECT_ERRNO(connect_to(client, address_of(listener)), EISCONN);

	// WHEN: the address is one that a connection cannot have
	sockaddr_in everybody = conformance::loopback(9);
	everybody.sin_addr.s_addr = htonl(INADDR_BROADCAST);
	EXPECT_ERRNO(connect_to(Fd{socket(AF_INET, SOCK_STREAM, 0)}, everybody), {ENETUNREACH, EADDRNOTAVAIL, EHOSTUNREACH, EACCES, EAFNOSUPPORT});

	// WHEN: nobody answers. The address is one for documentation, which no computer has
	const Fd patient{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(patient);
	sockaddr_in nobody = conformance::loopback(9);
	inet_pton(AF_INET, "192.0.2.1", &nobody.sin_addr);

	if (connect_to(patient, nobody) == -1 && errno == EINPROGRESS) {
		EXPECT_ERRNO(connect_to(patient, nobody), EALREADY);
		EXPECT_FALSE(state_of(patient, POLLOUT, 50) & POLLIN);
	}
}

TEST(TcpMisuse, Ipv6WorksLikeIpv4)
{
	const Fd listener{socket(AF_INET6, SOCK_STREAM, 0)};
	sockaddr_in6 address{};
	address.sin6_family = AF_INET6;
	address.sin6_addr = in6addr_loopback;
	sockaddr *const generic = reinterpret_cast<sockaddr *>(&address);

	if (listener < 0 || bind(listener, generic, sizeof(address)) != 0) {
		GTEST_SKIP() << "no IPv6 here";
	}

	socklen_t length = sizeof(address);
	EXPECT_EQ(getsockname(listener, generic, &length), 0);
	EXPECT_EQ(listen(listener, 1), 0);
	const Fd client{socket(AF_INET6, SOCK_STREAM, 0)};
	ASSERT_EQ(connect(client, generic, sizeof(address)), 0) << strerror(errno);
	const Fd server{accept(listener, nullptr, nullptr)};
	char data = 0;
	EXPECT_EQ(write(client, "6", 1), 1);
	EXPECT_EQ(read(server, &data, 1), 1);
	EXPECT_EQ(data, '6');
}

#ifndef LACKS_POLLPRI
TEST(TcpMisuse, AWaitGoesOnAfterTheEndOfTheData)
{
	// GIVEN: a peer that has ended its direction, which has been read
	const conformance::TcpPair pair;
	EXPECT_EQ(shutdown(pair.second, SHUT_WR), 0);
	char data;
	EXPECT_EQ(recv(pair.first, &data, 1, 0), 0);

	// THEN: a thread that waits for something else is not woken by it again and again
	const Stopwatch time;
	EXPECT_EQ(state_of(pair.first, POLLPRI, 150), 0);
	EXPECT_GE(time.ms(), 150);

	// THEN: the other direction works
	EXPECT_EQ(write(pair.first, "x", 1), 1);
	EXPECT_EQ(read(pair.second, &data, 1), 1);
}

TEST(TcpMisuse, ThreadsWaitForDifferentThings)
{
	// GIVEN: a thread that waits for data, and then one that waits for urgent data
	const conformance::TcpPair pair;
	short first = 0, second = 0;
	std::thread for_data([&] { first = state_of(pair.first, POLLIN, 5000); });
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	std::thread for_urgent([&] { second = state_of(pair.first, POLLPRI, 5000); });
	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	// THEN: each is woken by what it waits for
	EXPECT_EQ(send(pair.second, "!", 1, MSG_OOB), 1);
	for_urgent.join();
	EXPECT_TRUE(second & POLLPRI);
	EXPECT_EQ(send(pair.second, "x", 1, 0), 1);
	for_data.join();
	EXPECT_TRUE(first & POLLIN);
}

TEST(TcpMisuse, UrgentDataWakesAThreadThatWaitsForIt)
{
	const conformance::TcpPair pair;
	char data = 0;
	int at_mark = -1;
	EXPECT_POSIX_ERRNO(recv(pair.first, &data, 1, MSG_OOB), EINVAL, EAGAIN);
	EXPECT_EQ(ioctl(pair.first, SIOCATMARK, &at_mark), 0);

	// WHEN: it arrives during the wait
	std::thread writer([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(30));
		EXPECT_EQ(send(pair.second, "!", 1, MSG_OOB), 1);
	});

	// THEN: the wait ends, and the byte can be read
	EXPECT_TRUE(state_of(pair.first, POLLPRI, 5000) & POLLPRI);
	writer.join();
	EXPECT_EQ(recv(pair.first, &data, 1, MSG_OOB), 1);
	EXPECT_EQ(data, '!');
}
#endif

TEST(TcpMisuse, ACloseThatLingersLosesNothing)
{
	// GIVEN: a connection whose close() may wait for the data
	Fd receiver;
	{
		conformance::TcpPair pair;
		const linger lasting{1, 1};
		EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_LINGER, &lasting, sizeof(lasting)), 0);
		linger seen{};
		socklen_t length = sizeof(seen);
		EXPECT_EQ(getsockopt(pair.first, SOL_SOCKET, SO_LINGER, &seen, &length), 0);
		EXPECT_EQ(seen.l_linger, 1);
		EXPECT_EQ(write(pair.first, "0123456789", 10), 10);
		receiver = std::move(pair.second);
	}

	// WHEN: the peer reads later than that. THEN: it gets everything, and then the end
	std::this_thread::sleep_for(std::chrono::milliseconds(1200));
	char data[16];
	EXPECT_EQ(recv(receiver, data, 10, MSG_WAITALL), 10) << strerror(errno);
	EXPECT_EQ(recv(receiver, data, sizeof(data), 0), 0);
}

TEST(TcpMisuse, OptionsHaveASize)
{
	const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
	const char small = 1;
	EXPECT_ERRNO(setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &small, sizeof(small)), EINVAL);
	EXPECT_ERRNO(setsockopt(fd, SOL_SOCKET, SO_LINGER, &small, sizeof(small)), EINVAL);
	EXPECT_POSIX_ERRNO(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &small, sizeof(small)), EINVAL, EDOM);
	EXPECT_GE(option(fd, SOL_SOCKET, SO_RCVLOWAT), 1);
	EXPECT_ERRNO(shutdown(-1, SHUT_RDWR), EBADF);
	EXPECT_ERRNO(sockatmark(-1), EBADF);
}

TEST(UdpMisuse, AnAssociationCanBeEnded)
{
	// GIVEN: a socket that sends to one address
	const conformance::UdpPair pair;

	// WHEN: it connects to nobody
	sockaddr nobody{};
	nobody.sa_family = AF_UNSPEC;
	const int result = connect(pair.first, &nobody, sizeof(nobody));
	EXPECT_TRUE(result == 0 || errno == EAFNOSUPPORT) << strerror(errno); // macOS ends the association all the same

	// THEN: it has no peer, and can send with an address
	sockaddr_in address{};
	socklen_t length = sizeof(address);
	EXPECT_ERRNO(getpeername(pair.first, conformance::generic(address), &length), ENOTCONN);
	EXPECT_ERRNO(send(pair.first, "x", 1, 0), {EDESTADDRREQ, ENOTCONN});
	EXPECT_EQ(conformance::send_to(pair.first, "data", address_of(pair.second)), 4);
}

TEST(UdpMisuse, MulticastOptionsOfOneByteWork)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};

	// WHEN: the options are set as in BSD, with one byte
	const unsigned char hops = 3, loop = 0;
	EXPECT_EQ(setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &hops, sizeof(hops)), 0);
	EXPECT_EQ(setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop)), 0);

	// THEN: they can be read back
	unsigned char seen = 99;
	socklen_t length = sizeof(seen);
	EXPECT_EQ(getsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &seen, &length), 0);
	EXPECT_EQ(seen, 3);
	length = sizeof(seen);
	EXPECT_EQ(getsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &seen, &length), 0);
	EXPECT_EQ(seen, 0);
}

#ifndef LACKS_SHARED_PORTS
TEST(UdpMisuse, ReceiversCanShareAPort)
{
	// WHEN: two sockets want the same port, as two ground stations do for multicast
	const Fd first{socket(AF_INET, SOCK_DGRAM, 0)}, second{socket(AF_INET, SOCK_DGRAM, 0)};
	const int on = 1;
	EXPECT_EQ(setsockopt(first, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)), 0);
	EXPECT_EQ(setsockopt(second, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)), 0);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	EXPECT_EQ(conformance::bind_to(first, address), 0);

	// THEN: both get it
	EXPECT_EQ(conformance::bind_to(second, address_of(first)), 0) << strerror(errno);
}
#endif

TEST(UdpMisuse, ASocketOfIpv6AlsoSpeaksIpv4)
{
	const Fd receiver{socket(AF_INET6, SOCK_DGRAM, 0)};
	sockaddr_in6 any{};
	any.sin6_family = AF_INET6;

	if (receiver < 0 || bind(receiver, reinterpret_cast<sockaddr *>(&any), sizeof(any)) != 0) {
		GTEST_SKIP() << "no IPv6 here";
	}

	// WHEN: a datagram comes from a socket of IPv4
	socklen_t length = sizeof(any);
	ASSERT_EQ(getsockname(receiver, reinterpret_cast<sockaddr *>(&any), &length), 0);
	const Fd sender{socket(AF_INET, SOCK_DGRAM, 0)};
	EXPECT_EQ(conformance::send_to(sender, "data", conformance::loopback(ntohs(any.sin6_port))), 4);

	// THEN: it arrives, and its address is one of IPv6
	char data[8];
	sockaddr_in6 from{};
	length = sizeof(from);
	ASSERT_TRUE(state_of(receiver, POLLIN, 5000) & POLLIN);
	EXPECT_EQ(recvfrom(receiver, data, sizeof(data), 0, reinterpret_cast<sockaddr *>(&from), &length), 4);
	EXPECT_TRUE(IN6_IS_ADDR_V4MAPPED(&from.sin6_addr));
}

TEST(UdpMisuse, ASocketWithoutAPortHasNothingToRead)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	set_nonblocking(fd);
	static char data = 0; // from the stack, 4 GiB can end outside of the addresses of a program: EFAULT
	EXPECT_ERRNO(recv(fd, &data, 1, 0), {EAGAIN, EWOULDBLOCK});

	// WHEN: a close is to wait for data. THEN: that is an option of connections, which Linux takes here as well
	const linger lasting{1, 1};
	const int result = setsockopt(fd, SOL_SOCKET, SO_LINGER, &lasting, sizeof(lasting));
	EXPECT_TRUE(result == 0 || errno == ENOPROTOOPT) << strerror(errno);

	// WHEN: a datagram is larger than any can be
	sockaddr_in address = conformance::closed_port(SOCK_DGRAM);
	EXPECT_POSIX_ERRNO(sendto(fd, &data, size_t{1} << 32, 0, conformance::generic(address), sizeof(address)), EMSGSIZE, EINVAL);
}

TEST(NameMisuse, EveryErrorHasAText)
{
	// THEN: the texts are there and differ
	std::vector<std::string> texts;

	for (int error : {EAI_AGAIN, EAI_BADFLAGS, EAI_FAIL, EAI_FAMILY, EAI_MEMORY, EAI_NONAME, EAI_OVERFLOW, EAI_SERVICE, EAI_SOCKTYPE, EAI_SYSTEM}) {
		const char *const text = gai_strerror(error);
		ASSERT_NE(text, nullptr);
		EXPECT_STRNE(text, "");
		EXPECT_EQ(std::count(texts.begin(), texts.end(), text), 0) << text;
		texts.emplace_back(text);
	}

	EXPECT_NE(gai_strerror(12345), nullptr);
}

TEST(NameMisuse, ANumberIsNoName)
{
	// WHEN: only numbers are allowed
	addrinfo hints{};
	hints.ai_flags = AI_NUMERICHOST;
	addrinfo *list = nullptr;
	EXPECT_EQ(getaddrinfo("localhost", nullptr, &hints, &list), EAI_NONAME);
	EXPECT_EQ(getaddrinfo("\xff\xfe", nullptr, &hints, &list), EAI_NONAME);

	// WHEN: the full name of nothing is asked for
	hints.ai_flags = AI_CANONNAME;
	const int unnamed = getaddrinfo(nullptr, "80", &hints, &list);
	EXPECT_TRUE(unnamed == EAI_BADFLAGS || unnamed == 0) << unnamed; // macOS takes it

	if (unnamed == 0) {
		freeaddrinfo(list);
	}

	// WHEN: nothing is asked for. THEN: that is an error, except in glibc
	EXPECT_EQ(getaddrinfo(nullptr, nullptr, nullptr, &list), EAI_NONAME);
	sockaddr_in address = conformance::loopback(80);
	const int nothing = getnameinfo(conformance::generic(address), sizeof(address), nullptr, 0, nullptr, 0, 0);
	EXPECT_TRUE(nothing == EAI_NONAME || nothing == 0) << nothing;

	// WHEN: the text does not fit
	char host[4], service[8];
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), host, sizeof(host), nullptr, 0, NI_NUMERICHOST), EAI_OVERFLOW);

	// WHEN: only one of the two is asked for
	EXPECT_EQ(getnameinfo(conformance::generic(address), sizeof(address), nullptr, 0, service, sizeof(service), NI_NUMERICSERV), 0);
	EXPECT_STREQ(service, "80");
}

TEST(InterfaceMisuse, RequestsNameAnInterface)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	ifreq request{};
	strcpy(request.ifr_name, "nothing0");
	EXPECT_ERRNO(ioctl(fd, SIOCGIFFLAGS, &request), {ENODEV, ENXIO});
	EXPECT_ERRNO(ioctl(fd, 0x7777, &request), {ENOTTY, EINVAL, EOPNOTSUPP, ENXIO});

	// WHEN: the interfaces do not all fit. THEN: the first ones are there
	ifreq entry{};
	ifconf list{};
	list.ifc_req = &entry;
	list.ifc_len = sizeof(entry);
	EXPECT_EQ(ioctl(fd, SIOCGIFCONF, &list), 0);
	EXPECT_LE(list.ifc_len, static_cast<int>(sizeof(entry)));

#ifndef LACKS_SIOCGIFINDEX
	struct if_nameindex *const all = if_nameindex();
	ASSERT_NE(all, nullptr);

	for (const struct if_nameindex *one = all; one->if_index; one++) {
		// THEN: the number is that of the other functions, and an interface without an address says so
		request = {};
		strncpy(request.ifr_name, one->if_name, sizeof(request.ifr_name) - 1);
		EXPECT_EQ(ioctl(fd, SIOCGIFINDEX, &request), 0) << one->if_name;
		EXPECT_EQ(static_cast<unsigned>(request.ifr_ifindex), one->if_index);
		const int result = ioctl(fd, SIOCGIFBRDADDR, &request);
		EXPECT_TRUE(result == 0 || errno == EADDRNOTAVAIL) << one->if_name << strerror(errno);
	}

	if_freenameindex(all);
#endif
}

CHILD(writes_a_word)
{
	return write(STDOUT_FILENO, "word", 4) == 4 ? 0 : 1;
}

TEST(DescriptorMisuse, ASocketCanBeTheOutputOfAChild)
{
	const conformance::TcpPair pair;
	posix_spawn_file_actions_t actions;
	EXPECT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, pair.first, STDOUT_FILENO), 0);
	const pid_t child = conformance::spawn("writes_a_word", {}, &actions);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(conformance::exit_code(conformance::status_of_child(child)), 0);
	char data[8];
	ASSERT_TRUE(state_of(pair.second, POLLIN, 5000) & POLLIN);
	EXPECT_EQ(recv(pair.second, data, 4, MSG_WAITALL), 4);
	EXPECT_EQ(std::string(data, 4), "word");
}

TEST(DescriptorMisuse, TheNumberOfBytesIsOnlyKnownForFilesAndStreams)
{
	int available = 0;
	const conformance::Pipe pipe;
	EXPECT_TRUE(ioctl(pipe.writer, FIONREAD, &available) == 0 || errno == EACCES) << strerror(errno); // Linux tells it here too
	const Fd null{open("/dev/null", O_RDONLY)};
	ASSERT_GE(null, 0);
	EXPECT_ERRNO(ioctl(null, FIONREAD, &available), {ENOTTY, EINVAL, ENODEV});

#ifndef LACKS_POLL_OF_DEVICES
	// WHEN: something is waited for that never comes
	EXPECT_EQ(state_of(null, POLLPRI, 10), 0);
#endif
}

TEST(DescriptorMisuse, NegativeAndLargeCountsAreRefused)
{
	const conformance::Pipe pipe;
	char data = 0;
	iovec part{&data, SIZE_MAX};
	EXPECT_POSIX_ERRNO(readv(pipe.reader, &part, 1), EINVAL, EFAULT);
	part.iov_len = 1;
	const volatile int minus_one = -1; // the compiler refuses the constant
	EXPECT_ERRNO(readv(pipe.reader, &part, minus_one), EINVAL);
	EXPECT_ERRNO(writev(pipe.writer, &part, minus_one), EINVAL);
	EXPECT_ERRNO(fcntl(pipe.reader, F_DUPFD, -1), EINVAL);
	EXPECT_ERRNO(fcntl(pipe.reader, F_DUPFD, 1 << 30), EINVAL);
}
