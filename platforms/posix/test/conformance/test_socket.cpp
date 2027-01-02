/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_socket.cpp
 *
 * Sockets on the loopback interface and in the file system: datagrams, connections, options, flags and errors.
 */

#include "known_limits.h"
#include "reference_gaps.h"
#include "processes.h"
#include "sockets.h"
#include "threads.h"

#include <fcntl.h>
#include <limits.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <sys/un.h>

#include <algorithm>
#include <atomic>
#include <numeric>
#include <thread>

using conformance::address_of;
using conformance::bind_to;
using conformance::bound_socket;
using conformance::closed_port;
using conformance::connect_to;
using conformance::exit_code;
using conformance::Fd;
using conformance::generic;
using conformance::listening_socket;
using conformance::loopback;
using conformance::send_to;
using conformance::spawn;
using conformance::status_of_child;
using conformance::Stopwatch;

namespace
{

/** Waits until a descriptor is ready, for tests whose subject is what follows. */
short wait_for(int fd, short events, int timeout_ms = 5000)
{
	pollfd entry{fd, events, 0};
	return poll(&entry, 1, timeout_ms) == 1 ? entry.revents : 0;
}

void set_nonblocking(int fd)
{
	EXPECT_EQ(fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK), 0);
}

int option(int fd, int level, int name)
{
	int value = -1;
	socklen_t length = sizeof(value);
	EXPECT_EQ(getsockopt(fd, level, name, &value, &length), 0) << name;
	EXPECT_EQ(length, sizeof(value)) << name;
	return value;
}

int set_option(int fd, int level, int name, int value)
{
	return setsockopt(fd, level, name, &value, sizeof(value));
}

int set_timeout(int fd, int name, time_t seconds, long microseconds)
{
	timeval timeout{};
	timeout.tv_sec = seconds;
	timeout.tv_usec = microseconds;
	return setsockopt(fd, SOL_SOCKET, name, &timeout, sizeof(timeout));
}

ssize_t receive_with_recv(int fd, int flags)
{
	char data[4];
	return recv(fd, data, sizeof(data), flags);
}

ssize_t receive_with_recvfrom(int fd, int flags)
{
	char data[4];
	return recvfrom(fd, data, sizeof(data), flags, nullptr, nullptr);
}

ssize_t receive_with_recvmsg(int fd, int flags)
{
	char data[4];
	iovec part{data, sizeof(data)};
	msghdr message{};
	message.msg_iov = &part;
	message.msg_iovlen = 1;
	return recvmsg(fd, &message, flags);
}

ssize_t receive_with_read(int fd, int)
{
	char data[4];
	return read(fd, data, sizeof(data));
}

/** The functions that receive, with the same arguments. read() takes no flags. */
const struct Receive {
	const char *function;
	ssize_t (*call)(int fd, int flags);
	bool takes_flags;
} kReceives[] {
	{"recv", receive_with_recv, true},
	{"recvfrom", receive_with_recvfrom, true},
	{"recvmsg", receive_with_recvmsg, true},
	{"read", receive_with_read, false},
};

ssize_t send_with_send(int fd, const std::string &data, int flags, sockaddr_in *)
{
	return send(fd, data.data(), data.size(), flags);
}

ssize_t send_with_sendto(int fd, const std::string &data, int flags, sockaddr_in *address)
{
	return sendto(fd, data.data(), data.size(), flags, address ? generic(*address) : nullptr, address ? sizeof(*address) : 0);
}

ssize_t send_with_sendmsg(int fd, const std::string &data, int flags, sockaddr_in *address)
{
	iovec part{const_cast<char *>(data.data()), data.size()};
	msghdr message{};
	message.msg_iov = &part;
	message.msg_iovlen = 1;
	message.msg_name = address;
	message.msg_namelen = address ? sizeof(*address) : 0;
	return sendmsg(fd, &message, flags);
}

ssize_t send_with_write(int fd, const std::string &data, int, sockaddr_in *)
{
	return write(fd, data.data(), data.size());
}

/** The functions that send, with the same arguments. Two of them take an address, and write() takes no flags. */
const struct Send {
	const char *function;
	ssize_t (*call)(int fd, const std::string &data, int flags, sockaddr_in *address);
	bool takes_flags;
	bool takes_address;
} kSends[] {
	{"send", send_with_send, true, false},
	{"sendto", send_with_sendto, true, true},
	{"sendmsg", send_with_sendmsg, true, true},
	{"write", send_with_write, false, false},
};

/** Closes one end in a way that resets the other one, and waits until that has arrived. */
void reset_by_peer(conformance::TcpPair &pair)
{
	const linger none{1, 0};
	EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_LINGER, &none, sizeof(none)), 0);
	pair.first.reset();
	wait_for(pair.second, POLLIN);
}

std::string receive(int fd, size_t size, int flags = 0)
{
	std::string data(size, '\0');
	const ssize_t length = recv(fd, data.data(), size, flags);
	EXPECT_GE(length, 0) << strerror(errno);
	data.resize(std::max<ssize_t>(length, 0));
	return data;
}

} // namespace

TEST(Socket, ANewSocketIsBlockingAndHasNoAddress)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	ASSERT_GE(fd, 0);
	EXPECT_EQ(fcntl(fd, F_GETFL) & (O_ACCMODE | O_NONBLOCK), O_RDWR);
	EXPECT_EQ(fcntl(fd, F_GETFD), 0);

	// WHEN: its address is asked for before bind()
	// THEN: the family is right and the port is 0
	const sockaddr_in address = address_of(fd);
	EXPECT_EQ(address.sin_family, AF_INET);
	EXPECT_EQ(address.sin_port, 0);

	sockaddr_in peer{};
	socklen_t length = sizeof(peer);
	EXPECT_ERRNO(getpeername(fd, generic(peer), &length), ENOTCONN);
}

TEST(Socket, UnknownFamiliesTypesAndProtocolsAreRefused)
{
#ifndef LACKS_UNFILTERED_CALLS
	EXPECT_ERRNO(socket(12345, SOCK_STREAM, 0), EAFNOSUPPORT);
#else
	EXPECT_ERRNO(socket(12345, SOCK_STREAM, 0), {EAFNOSUPPORT, EPERM});
#endif
	EXPECT_ERRNO(socket(AF_INET, SOCK_STREAM, IPPROTO_UDP), {EPROTONOSUPPORT, EPROTOTYPE});
	EXPECT_ERRNO(socket(AF_INET, SOCK_DGRAM, IPPROTO_TCP), {EPROTONOSUPPORT, EPROTOTYPE});
	EXPECT_GE(Fd{socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)}, 0);
	EXPECT_GE(Fd{socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)}, 0);
}

#ifndef LACKS_SOCK_FLAGS
TEST(Socket, FlagsCanBeSetAtCreation)
{
	for (int type : {SOCK_DGRAM, SOCK_STREAM}) {
		const Fd nonblocking{socket(AF_INET, type | SOCK_NONBLOCK, 0)};
		EXPECT_TRUE(fcntl(nonblocking, F_GETFL) & O_NONBLOCK);
		EXPECT_EQ(fcntl(nonblocking, F_GETFD), 0);
		EXPECT_EQ(option(nonblocking, SOL_SOCKET, SO_TYPE), type);

		const Fd not_inherited{socket(AF_INET, type | SOCK_CLOEXEC, 0)};
		EXPECT_FALSE(fcntl(not_inherited, F_GETFL) & O_NONBLOCK);
		EXPECT_EQ(fcntl(not_inherited, F_GETFD), FD_CLOEXEC);

		int pair[2] {-1, -1};
		EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, pair), 0);

		for (int fd : pair) {
			const Fd end{fd};
			EXPECT_TRUE(fcntl(end, F_GETFL) & O_NONBLOCK);
			EXPECT_EQ(fcntl(end, F_GETFD), FD_CLOEXEC);
		}
	}
}
#endif

TEST(Socket, BindGivesAPortAndGuardsIt)
{
	for (int type : {SOCK_DGRAM, SOCK_STREAM}) {
		// GIVEN: a socket whose port the system chose
		Fd first = bound_socket(type);
		const sockaddr_in address = address_of(first);
		EXPECT_NE(address.sin_port, 0);
		EXPECT_EQ(address.sin_addr.s_addr, htonl(INADDR_LOOPBACK));

		// WHEN: another socket asks for the same port, as a second px4 with the same instance number does
		// THEN: it is refused
		const Fd second{socket(AF_INET, type, 0)};
		EXPECT_ERRNO(bind_to(second, address), EADDRINUSE);

		// THEN: a socket has one address only
		EXPECT_ERRNO(bind_to(first, loopback()), EINVAL);

		// WHEN: the first socket is closed
		// THEN: its port is free at once
		first.reset();
		EXPECT_EQ(bind_to(second, address), 0);
		EXPECT_EQ(address_of(second).sin_port, address.sin_port);
	}
}

TEST(Socket, BindRefusesAddressesThatDoNotFit)
{
	// An address that is kept free for documentation belongs to no interface
	sockaddr_in foreign = loopback();
	foreign.sin_addr.s_addr = htonl(0xc0000201);
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)}, other{socket(AF_INET, SOCK_DGRAM, 0)};

	if (applies(conformance::limits::foreign_address)) {
		EXPECT_EQ(bind_to(other, foreign), 0);

	} else {
		EXPECT_ERRNO(bind_to(other, foreign), EADDRNOTAVAIL);
	}


	sockaddr_in wrong_family = loopback();
	wrong_family.sin_family = AF_UNIX;
	EXPECT_ERRNO(bind_to(fd, wrong_family), EAFNOSUPPORT);

	sockaddr_in address = loopback();
	EXPECT_ERRNO(bind(fd, generic(address), 4), EINVAL);
	EXPECT_EQ(bind_to(fd, address), 0);
}

TEST(Socket, EveryFunctionRefusesWhatIsNoSocket)
{
	// GIVEN: a descriptor that is no socket, and a number that is no descriptor
	const conformance::Pipe pipe;
	const int closed = Fd{dup(STDOUT_FILENO)};

	for (int fd : {static_cast<int>(pipe.reader), closed, -1}) {
		const int expected = fd == pipe.reader ? ENOTSOCK : EBADF;
		sockaddr_in address = loopback();
		socklen_t length = sizeof(address);
		int value = 0;
		socklen_t value_length = sizeof(value);
		char data[4] {};
		iovec part{data, sizeof(data)};
		msghdr message{};
		message.msg_iov = &part;
		message.msg_iovlen = 1;

		EXPECT_ERRNO(accept(fd, nullptr, nullptr), expected);
		EXPECT_ERRNO(bind(fd, generic(address), length), expected);
		EXPECT_ERRNO(connect(fd, generic(address), length), expected);
		EXPECT_ERRNO(getpeername(fd, generic(address), &length), expected);
		EXPECT_ERRNO(getsockname(fd, generic(address), &length), expected);
		EXPECT_ERRNO(getsockopt(fd, SOL_SOCKET, SO_TYPE, &value, &value_length), expected);
		EXPECT_ERRNO(listen(fd, 1), expected);
		EXPECT_ERRNO(recv(fd, data, 1, 0), expected);
		EXPECT_ERRNO(recvfrom(fd, data, 1, 0, nullptr, nullptr), expected);
		EXPECT_ERRNO(recvmsg(fd, &message, 0), expected);
		EXPECT_ERRNO(send(fd, data, 1, 0), expected);
		EXPECT_ERRNO(sendto(fd, data, 1, 0, generic(address), length), expected);
		EXPECT_ERRNO(sendmsg(fd, &message, 0), expected);
		EXPECT_ERRNO(setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &value, value_length), expected);
		EXPECT_ERRNO(shutdown(fd, SHUT_RDWR), expected);
		EXPECT_ERRNO(sockatmark(fd), {expected, ENOTTY});
#ifndef LACKS_ACCEPT4
		EXPECT_ERRNO(accept4(fd, nullptr, nullptr, 0), expected);
#endif
	}
}

TEST(Datagram, ArrivesWholeWithTheAddressOfItsSender)
{
	const Fd receiver = bound_socket(SOCK_DGRAM);
	const Fd sender = bound_socket(SOCK_DGRAM);

	// WHEN: two datagrams are sent, one of them empty
	EXPECT_EQ(send_to(sender, "first", address_of(receiver)), 5);
	EXPECT_EQ(send_to(sender, "", address_of(receiver)), 0);
	EXPECT_EQ(send_to(sender, "third", address_of(receiver)), 5);

	// THEN: each receive call returns one of them, in order on the loopback interface
	char data[16] {};
	sockaddr_in from{};
	socklen_t length = sizeof(from);
	EXPECT_EQ(recvfrom(receiver, data, sizeof(data), 0, generic(from), &length), 5);
	EXPECT_STREQ(data, "first");
	EXPECT_EQ(length, sizeof(from));
	EXPECT_EQ(from.sin_family, AF_INET);
	EXPECT_EQ(from.sin_port, address_of(sender).sin_port);
	EXPECT_EQ(from.sin_addr.s_addr, htonl(INADDR_LOOPBACK));
	EXPECT_EQ(recv(receiver, data, sizeof(data), 0), 0);
	EXPECT_EQ(receive(receiver, 16), "third");
}

TEST(Datagram, TheExcessOfALongDatagramIsDiscarded)
{
	const conformance::UdpPair pair;
	EXPECT_EQ(send(pair.first, "0123456789", 10, 0), 10);
	EXPECT_EQ(send(pair.first, "next", 4, 0), 4);

	// WHEN: the buffer is shorter than the datagram
	// THEN: the call succeeds with what fits, and the rest is gone
	EXPECT_EQ(receive(pair.second, 4), "0123");
	EXPECT_EQ(receive(pair.second, 16), "next");
}

TEST(Datagram, PeekLeavesTheData)
{
	const conformance::UdpPair pair;
	EXPECT_EQ(send(pair.first, "0123456789", 10, 0), 10);

	EXPECT_EQ(receive(pair.second, 4, MSG_PEEK), "0123");
	EXPECT_EQ(receive(pair.second, 16, MSG_PEEK), "0123456789");
	EXPECT_EQ(receive(pair.second, 16), "0123456789");
	char data;
	EXPECT_ERRNO(recv(pair.second, &data, 1, MSG_DONTWAIT), {EAGAIN, EWOULDBLOCK});
}

TEST(Datagram, AReadOfNoBytesTakesNothing)
{
	const conformance::UdpPair pair;
	char data[4];

	// WHEN: nothing is there. THEN: read() returns at once
	EXPECT_EQ(read(pair.second, data, 0), 0);
#ifndef LACKS_EMPTY_READS

	// WHEN: a datagram is there. THEN: it stays
	EXPECT_EQ(send(pair.first, "abc", 3, 0), 3);
	EXPECT_EQ(wait_for(pair.second, POLLIN), POLLIN);
	EXPECT_EQ(read(pair.second, data, 0), 0);
	EXPECT_EQ(receive(pair.second, 4), "abc");
#endif
}

TEST(Datagram, NothingToReceiveIsAnErrorForNonBlockingCalls)
{
	const conformance::UdpPair pair;
	char data[4];

	// WHEN: one call must not block
	EXPECT_ERRNO(recv(pair.first, data, sizeof(data), MSG_DONTWAIT), {EAGAIN, EWOULDBLOCK});
	EXPECT_FALSE(fcntl(pair.first, F_GETFL) & O_NONBLOCK);

	// WHEN: no call may block
	set_nonblocking(pair.first);
	EXPECT_ERRNO(recv(pair.first, data, sizeof(data), 0), {EAGAIN, EWOULDBLOCK});
	EXPECT_ERRNO(recvfrom(pair.first, data, sizeof(data), 0, nullptr, nullptr), {EAGAIN, EWOULDBLOCK});
	EXPECT_ERRNO(read(pair.first, data, sizeof(data)), {EAGAIN, EWOULDBLOCK});

	// THEN: data is still received
	EXPECT_EQ(send(pair.second, "x", 1, 0), 1);
	EXPECT_EQ(wait_for(pair.first, POLLIN), POLLIN);
	EXPECT_EQ(receive(pair.first, 4), "x");
}

CHILD(ends_while_its_threads_send)
{
	const int fd = socket(AF_INET, SOCK_DGRAM, 0);
	EXPECT_EQ(bind_to(fd, loopback(static_cast<uint16_t>(atoi(args[0].c_str())))), 0);
	const sockaddr_in receiver = closed_port(SOCK_DGRAM);

	for (int i = 0; i < 4; i++) {
		std::thread([&] { while (true) { send_to(fd, "data", receiver); } }).detach();
	}

	usleep(20000);
	exit(testing::Test::HasFailure());
}

TEST(Datagram, ThePortIsFreeForTheNextProgram)
{
	const std::string port = std::to_string(ntohs(closed_port(SOCK_DGRAM).sin_port));

	for (int round = 0; round < 20; round++) {
		// WHEN: a program ends in the middle of the sends of four threads
		const int status = status_of_child(spawn("ends_while_its_threads_send", {port}));

		// THEN: the next one gets its port
		EXPECT_EQ(exit_code(status), 0) << "round " << round;
	}
}

TEST(Datagram, NeedsAnAddressUnlessConnected)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	EXPECT_ERRNO(send(fd, "x", 1, 0), {EDESTADDRREQ, ENOTCONN});
	EXPECT_ERRNO(sendto(fd, "x", 1, 0, nullptr, 0), {EDESTADDRREQ, ENOTCONN});
	EXPECT_ERRNO(write(fd, "x", 1), {EDESTADDRREQ, ENOTCONN});

	// THEN: sending gives the socket a port
	const Fd receiver = bound_socket(SOCK_DGRAM);
	EXPECT_EQ(send_to(fd, "x", address_of(receiver)), 1);
	EXPECT_NE(address_of(fd).sin_port, 0);
}

TEST(Datagram, EveryFunctionThatSendsSaysWhatIsWrong)
{
	const Fd receiver = bound_socket(SOCK_DGRAM);
	sockaddr_in address = address_of(receiver);
	const Fd connected{socket(AF_INET, SOCK_DGRAM, 0)}, sender{socket(AF_INET, SOCK_DGRAM, 0)};
	EXPECT_EQ(connect_to(connected, address), 0);

	for (const Send &send_with : kSends) {
		SCOPED_TRACE(send_with.function);

		// WHEN: the data is longer than the protocol allows
		EXPECT_ERRNO(send_with.call(connected, std::string(70000, 'x'), 0, nullptr), EMSGSIZE);

		// THEN: the socket still works
		EXPECT_EQ(send_with.call(connected, "x", 0, nullptr), 1);
		EXPECT_EQ(receive(receiver, 4), "x");

		if (send_with.takes_address) {
			EXPECT_ERRNO(send_with.call(sender, std::string(70000, 'x'), 0, &address), EMSGSIZE);

			// WHEN: the address belongs to another family
			sockaddr_in foreign = address;
			foreign.sin_family = AF_INET6;
			EXPECT_ERRNO(send_with.call(sender, "x", 0, &foreign), {EAFNOSUPPORT, EINVAL});
		}

		if (send_with.takes_flags) {
			// WHEN: it asks for something that only streams have
			EXPECT_ERRNO(send_with.call(connected, "x", MSG_OOB, nullptr), EOPNOTSUPP);
		}
	}

	sockaddr_in foreign = address;
	foreign.sin_family = AF_INET6;
	EXPECT_ERRNO(connect_to(sender, foreign), {EAFNOSUPPORT, EINVAL});
}

TEST(Datagram, SendingToAClosedPortStaysWithoutConsequences)
{
	// GIVEN: a socket like that of MAVLink, which sends before the ground station has opened its port
	const Fd fd = bound_socket(SOCK_DGRAM);
	const sockaddr_in closed = closed_port(SOCK_DGRAM);

	// WHEN: it sends there several times
	for (int i = 0; i < 5; i++) {
		EXPECT_EQ(send_to(fd, "heartbeat", closed), 9);
	}

	// THEN: poll() reports nothing, and what arrives later is received
	pollfd entry{fd, POLLIN, 0};
	EXPECT_EQ(poll(&entry, 1, 100), 0);
	EXPECT_EQ(entry.revents, 0);
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_ERROR), 0);
	const Fd station = bound_socket(SOCK_DGRAM);
	EXPECT_EQ(send_to(station, "hello", address_of(fd)), 5);
	EXPECT_EQ(receive(fd, 16), "hello");
}

TEST(Datagram, AConnectedSocketHearsOnlyItsPeer)
{
	// GIVEN: a socket with a peer, and a stranger
	const conformance::UdpPair pair;
	const Fd stranger = bound_socket(SOCK_DGRAM);
	sockaddr_in peer{};
	socklen_t length = sizeof(peer);
	EXPECT_EQ(getpeername(pair.first, generic(peer), &length), 0);
	EXPECT_EQ(peer.sin_port, address_of(pair.second).sin_port);

	// WHEN: the stranger sends first
	EXPECT_EQ(send_to(stranger, "noise", address_of(pair.first)), 5);
	EXPECT_EQ(send(pair.second, "signal", 6, 0), 6);

	// THEN: only the data of the peer is there
	EXPECT_EQ(receive(pair.first, 16), "signal");

	// WHEN: the socket is connected to the stranger instead
	EXPECT_EQ(connect_to(pair.first, address_of(stranger)), 0);
	EXPECT_EQ(send_to(stranger, "noise", address_of(pair.first)), 5);
	EXPECT_EQ(receive(pair.first, 16), "noise");
}

TEST(Datagram, BroadcastNeedsPermission)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_BROADCAST), 0);
	sockaddr_in everybody = loopback(closed_port(SOCK_DGRAM).sin_port);
	everybody.sin_addr.s_addr = htonl(INADDR_BROADCAST);

	// A machine without a network finds no way before it looks at the permission
	EXPECT_ERRNO(send_to(fd, "x", everybody), {EACCES, ENETUNREACH, EHOSTUNREACH});

	EXPECT_EQ(set_option(fd, SOL_SOCKET, SO_BROADCAST, 1), 0);
	EXPECT_NE(option(fd, SOL_SOCKET, SO_BROADCAST), 0);
	errno = 0;

	if (send_to(fd, "x", everybody) == -1) {
		EXPECT_NE(errno, EACCES);
	}
}

TEST(Datagram, EachOneGoesToOneOfSeveralReaders)
{
	// GIVEN: four threads that receive from the same socket
	constexpr int kCount = 200;
	const conformance::UdpPair pair;
	EXPECT_EQ(set_timeout(pair.second, SO_RCVTIMEO, 0, 500000), 0);
	std::atomic<int> received[kCount] {};
	std::vector<std::thread> readers;
	readers.reserve(4);

	for (int t = 0; t < 4; t++) {
		readers.emplace_back([&] {
			int number;

			while (recv(pair.second, &number, sizeof(number), 0) == sizeof(number))
			{
				received[number]++;
			}
		});
	}

	// WHEN: numbered datagrams arrive, together fewer than any buffer holds
	for (int i = 0; i < kCount; i++) {
		EXPECT_EQ(send(pair.first, &i, sizeof(i), 0), static_cast<ssize_t>(sizeof(i)));
	}

	for (std::thread &reader : readers) {
		reader.join();
	}

	// THEN: each is received exactly once
	for (int i = 0; i < kCount; i++) {
		EXPECT_EQ(received[i], 1) << i;
	}
}

TEST(SocketTimeout, ReceivingGivesUpAfterTheTimeButNeverBefore)
{
	const conformance::UdpPair datagram;
	const conformance::TcpPair stream;
	const int sockets[] {datagram.first, stream.first};

	for (int fd : sockets) {
		// GIVEN: a limit of 50 ms, which can be read back within the resolution of the system
		EXPECT_EQ(set_timeout(fd, SO_RCVTIMEO, 0, 50000), 0);
		timeval timeout{};
		socklen_t length = sizeof(timeout);
		EXPECT_EQ(getsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, &length), 0);
		EXPECT_EQ(length, sizeof(timeout));
		EXPECT_EQ(timeout.tv_sec, 0);
		EXPECT_GE(timeout.tv_usec, 50000);
		EXPECT_LE(timeout.tv_usec, 70000);

		// WHEN: nothing arrives
		char data[4];
		const Stopwatch recv_time;
		EXPECT_ERRNO(recv(fd, data, sizeof(data), 0), {EAGAIN, EWOULDBLOCK});
		EXPECT_GE(recv_time.ms(), 50 - conformance::kEarlyMs);
		EXPECT_LT(recv_time.ms(), 2000);
		const Stopwatch read_time;
		EXPECT_ERRNO(read(fd, data, sizeof(data)), {EAGAIN, EWOULDBLOCK});
		EXPECT_GE(read_time.ms(), 50 - conformance::kEarlyMs);
		EXPECT_LT(read_time.ms(), 2000);
	}

	// WHEN: data arrives after a timeout
	// THEN: the socket still works
	EXPECT_EQ(send(datagram.second, "x", 1, 0), 1);
	EXPECT_EQ(receive(datagram.first, 4), "x");
	EXPECT_EQ(send(stream.second, "x", 1, 0), 1);
	EXPECT_EQ(receive(stream.first, 4), "x");
}

TEST(SocketTimeout, ZeroMeansNoLimit)
{
	const conformance::UdpPair pair;
	EXPECT_EQ(set_timeout(pair.first, SO_RCVTIMEO, 0, 20000), 0);
	EXPECT_EQ(set_timeout(pair.first, SO_RCVTIMEO, 0, 0), 0);

	const Stopwatch time;
	std::thread sender([&pair] {
		std::this_thread::sleep_for(std::chrono::milliseconds(150));
		EXPECT_EQ(send(pair.second, "late", 4, 0), 4);
	});

	EXPECT_EQ(receive(pair.first, 16), "late");
	EXPECT_GE(time.ms(), 150);
	sender.join();
}

TEST(SocketTimeout, SendingGivesUpWhenTheBufferStaysFull)
{
	// GIVEN: a connection whose other side does not read
	const conformance::TcpPair pair;
	EXPECT_EQ(set_timeout(pair.first, SO_SNDTIMEO, 0, 50000), 0);
	const std::string block(65536, 'x');

	// WHEN: more is sent than fits
	Stopwatch time;
	ssize_t sent;
	size_t total = 0;

	do {
		time = Stopwatch();
		errno = 0;
		sent = send(pair.first, block.data(), block.size(), MSG_NOSIGNAL);
		total += sent > 0 ? sent : 0;
	} while (sent > 0 && total < 512u * 1024 * 1024);

	// THEN: the call returns with the error after the time
	EXPECT_EQ(sent, -1);
	EXPECT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK) << strerror(errno);
	EXPECT_GE(time.ms(), 50 - conformance::kEarlyMs);
	EXPECT_LT(time.ms(), 2000);
}

#ifndef LACKS_ONE_TIME_LIMIT
TEST(SocketTimeout, IsForTheWholeCall)
{
	// GIVEN: a limit of 200 ms, and a peer that sends a byte every 50 ms
	const conformance::TcpPair pair;
	EXPECT_EQ(set_timeout(pair.first, SO_RCVTIMEO, 0, 200000), 0);
	std::atomic<bool> stop{false};
	std::thread sender([&] {
		while (!stop)
		{
			EXPECT_EQ(send(pair.second, "x", 1, 0), 1);
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}
	});

	// WHEN: a call wants more than comes in that time
	const Stopwatch time;
	const std::string data = receive(pair.first, 40, MSG_WAITALL);

	// THEN: it returns after the time with what is there
	EXPECT_LT(time.ms(), 1500);
	EXPECT_LT(data.size(), 40u);
	EXPECT_GT(data.size(), 0u);
	stop = true;
	sender.join();
}
#endif

TEST(SocketTimeout, TimesOutOfRangeAreRefused)
{
	const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
	EXPECT_ERRNO(set_timeout(fd, SO_RCVTIMEO, 0, 1000000), EDOM);
	EXPECT_ERRNO(set_timeout(fd, SO_RCVTIMEO, 0, -1), EDOM);
	EXPECT_ERRNO(set_timeout(fd, SO_SNDTIMEO, 0, 1000000), EDOM);
}

TEST(Stream, ConnectsTwoSocketsThatKnowEachOther)
{
	// GIVEN: a listening socket
	const Fd listener = listening_socket();
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};

	// WHEN: a client connects
	ASSERT_EQ(connect_to(client, address_of(listener)), 0) << strerror(errno);
	EXPECT_EQ(wait_for(listener, POLLIN), POLLIN);
	sockaddr_in peer{};
	socklen_t length = sizeof(peer);
	const Fd server{accept(listener, generic(peer), &length)};
	ASSERT_GE(server, 0);

	// THEN: every address is that of the other side
	EXPECT_EQ(length, sizeof(peer));
	EXPECT_EQ(peer.sin_port, address_of(client).sin_port);
	EXPECT_EQ(address_of(server).sin_port, address_of(listener).sin_port);
	EXPECT_EQ(getpeername(client, generic(peer), &length), 0);
	EXPECT_EQ(peer.sin_port, address_of(listener).sin_port);
	EXPECT_EQ(getpeername(server, generic(peer), &length), 0);
	EXPECT_EQ(peer.sin_port, address_of(client).sin_port);

	// THEN: the new socket is an ordinary one, and the listening one goes on
	EXPECT_EQ(fcntl(server, F_GETFD), 0);
	EXPECT_ERRNO(connect_to(client, address_of(listener)), EISCONN);
	const Fd second{socket(AF_INET, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_to(second, address_of(listener)), 0) << strerror(errno);
	EXPECT_GE(Fd{accept(listener, nullptr, nullptr)}, 0);
}

TEST(Stream, CarriesBytesInBothDirections)
{
	const conformance::TcpPair pair;

	// WHEN: two writes are followed by one read
	EXPECT_EQ(write(pair.first, "abc", 3), 3);
	EXPECT_EQ(send(pair.first, "def", 3, 0), 3);

	// THEN: the stream has no boundaries
	EXPECT_EQ(receive(pair.second, 6, MSG_WAITALL), "abcdef");

	EXPECT_EQ(write(pair.second, "answer", 6), 6);
	EXPECT_EQ(receive(pair.first, 2, MSG_PEEK), "an");
	EXPECT_EQ(receive(pair.first, 6, MSG_WAITALL), "answer");
}

TEST(Stream, WaitallCollectsWhatArrivesInPieces)
{
	const conformance::TcpPair pair;
	std::thread sender([&pair] {
		for (const char *piece : {"one", "two", "three"})
		{
			EXPECT_EQ(send(pair.first, piece, strlen(piece), 0), static_cast<ssize_t>(strlen(piece)));
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}

		EXPECT_EQ(shutdown(pair.first, SHUT_WR), 0);
	});

	// THEN: the call returns when all bytes are there, or fewer at the end of the stream
	EXPECT_EQ(receive(pair.second, 6, MSG_WAITALL), "onetwo");
	EXPECT_EQ(receive(pair.second, 100, MSG_WAITALL), "three");
	sender.join();
}

TEST(Stream, TransfersMegabytesUnchanged)
{
	constexpr size_t kSize = 8 * 1024 * 1024;
	std::vector<uint32_t> sent(kSize / sizeof(uint32_t));
	std::iota(sent.begin(), sent.end(), 0x01020304u);
	const conformance::TcpPair pair;

	// WHEN: both sides send and receive at the same time
	auto send_all = [&](int fd) {
		const char *data = reinterpret_cast<const char *>(sent.data());
		size_t done = 0;

		while (done < kSize) {
			const ssize_t length = write(fd, data + done, kSize - done);
			ASSERT_GT(length, 0) << strerror(errno);
			done += length;
		}
	};
	auto receive_all = [&](int fd) {
		std::vector<uint32_t> data(sent.size());
		size_t done = 0;

		while (done < kSize) {
			const ssize_t length = read(fd, reinterpret_cast<char *>(data.data()) + done, kSize - done);
			ASSERT_GT(length, 0) << strerror(errno);
			done += length;
		}

		// THEN: every byte arrives in order
		EXPECT_TRUE(data == sent);
	};
	std::thread threads[] {std::thread(send_all, int(pair.first)), std::thread(send_all, int(pair.second)),
			       std::thread(receive_all, int(pair.first)), std::thread(receive_all, int(pair.second))
			      };

	for (std::thread &thread : threads) {
		thread.join();
	}
}

/** Blocks of numbers, so that a missing or misplaced byte shows. */
std::vector<uint32_t> numbers(size_t bytes)
{
	std::vector<uint32_t> block(bytes / sizeof(uint32_t));
	std::iota(block.begin(), block.end(), 0x01020304u);
	return block;
}

/** Reads to the end. Returns how many bytes of the same block, over and over, have come in order. */
size_t count_until_the_end(int fd, const std::vector<uint32_t> &block)
{
	const char *const expected = reinterpret_cast<const char *>(block.data());
	const size_t size = block.size() * sizeof(uint32_t);
	std::vector<char> data(size);
	size_t count = 0;
	ssize_t length;

	while ((length = read(fd, data.data(), size - count % size)) > 0) {
		if (memcmp(data.data(), expected + count % size, length) != 0) {
			ADD_FAILURE() << "wrong data after " << count << " bytes";
			break;
		}

		count += length;
	}

	EXPECT_GE(length, 0) << strerror(errno);
	return count;
}

TEST(Stream, WhatAThreadHasSentArrivesAfterItsEnd)
{
	constexpr int kThreads = 100;
	const std::vector<uint32_t> block = numbers(1024 * 1024);
	const size_t size = block.size() * sizeof(uint32_t);
	conformance::TcpPair tcp;
	conformance::UnixPair local;
	conformance::Pipe pipe;

	// GIVEN: a stream that has less room than one block, and a thread that reads it. What gets lost shows after 5 s
	EXPECT_EQ(set_option(tcp.first, SOL_SOCKET, SO_SNDBUF, 256 * 1024), 0);

	for (int fd : {static_cast<int>(tcp.first), static_cast<int>(tcp.second), static_cast<int>(local.first), static_cast<int>(local.second)}) {
		EXPECT_EQ(set_timeout(fd, SO_SNDTIMEO, 5, 0), 0);
		EXPECT_EQ(set_timeout(fd, SO_RCVTIMEO, 5, 0), 0);
	}

	struct {
		const char *name;
		Fd writer;
		Fd reader;
	} streams[] {{"TCP", std::move(tcp.first), std::move(tcp.second)}, {"AF_UNIX", std::move(local.first), std::move(local.second)},
		{"pipe", std::move(pipe.writer), std::move(pipe.reader)}
	};

	for (auto &stream : streams) {
		size_t received = 0;
		std::thread reader([&] { received = count_until_the_end(stream.reader, block); });

		// WHEN: each block is written by a thread of its own, which ends as soon as write() has returned
		for (int i = 0; i < kThreads && !HasFailure(); i++) {
			std::thread([&] { EXPECT_EQ(write(stream.writer, block.data(), size), static_cast<ssize_t>(size)) << strerror(errno); }).join();
		}

		stream.writer.reset();
		reader.join();

		// THEN: everything arrives in order
		ASSERT_EQ(received, size * kThreads) << stream.name;
	}
}

/** Connects to a port or a name, writes until nothing more fits, says how much that was and ends at once. */
CHILD(sends_and_ends)
{
	const bool has_name = args.at(0).find('/') != std::string::npos;
	const int fd = socket(has_name ? AF_UNIX : AF_INET, SOCK_STREAM, 0);
	sockaddr_un name{};
	name.sun_family = AF_UNIX;
	strncpy(name.sun_path, args.at(0).c_str(), sizeof(name.sun_path) - 1);

	if ((has_name ? connect(fd, reinterpret_cast<const sockaddr *>(&name), sizeof(name))
	     : connect_to(fd, loopback(static_cast<uint16_t>(atoi(args.at(0).c_str()))))) != 0) {
		return 1;
	}

	set_nonblocking(fd);
	const std::vector<uint32_t> block = numbers(1024 * 1024);
	const char *const data = reinterpret_cast<const char *>(block.data());
	const size_t size = block.size() * sizeof(uint32_t);
	size_t total = 0;
	ssize_t length;

	while ((length = write(fd, data + total % size, size - total % size)) > 0) {
		total += length;
	}

	printf("%zu\n", total);
	return errno == EAGAIN ? 0 : 2;
}

/** Runs the child above to its end, and only then reads what it has sent. */
void expect_everything_of_a_child(int listener, const std::string &where)
{
	conformance::PipedChild child("sends_and_ends", {where});
	std::string said;

	while (const char c = child.hear()) {
		said += c;
	}

	ASSERT_EQ(exit_code(child.finish()), 0);
	ASSERT_TRUE(wait_for(listener, POLLIN) & POLLIN);
	const Fd server{accept(listener, nullptr, nullptr)};
	ASSERT_GE(server, 0) << strerror(errno);
	const size_t total = strtoull(said.c_str(), nullptr, 10);
	EXPECT_GT(total, 0u);
	EXPECT_EQ(count_until_the_end(server, numbers(1024 * 1024)), total);
}

TEST(Stream, WhatAProcessHasSentArrivesAfterItsEnd)
{
	const Fd listener = listening_socket();
	expect_everything_of_a_child(listener, std::to_string(ntohs(address_of(listener).sin_port)));
}

TEST(Stream, EndsWhenThePeerClosesOrShutsDown)
{
	conformance::TcpPair pair;
	char data[8];

	// WHEN: one side has sent its last byte
	EXPECT_EQ(send(pair.first, "bye", 3, 0), 3);
	EXPECT_EQ(shutdown(pair.first, SHUT_WR), 0);

	// THEN: the other side reads it and then the end of the stream, as often as it asks
	EXPECT_EQ(receive(pair.second, 3, MSG_WAITALL), "bye");
	EXPECT_EQ(recv(pair.second, data, sizeof(data), 0), 0);
	EXPECT_EQ(read(pair.second, data, sizeof(data)), 0);

	// THEN: sending on that side is an error, the other direction still works
	EXPECT_ERRNO(send(pair.first, "x", 1, MSG_NOSIGNAL), EPIPE);
	EXPECT_EQ(send(pair.second, "still here", 10, 0), 10);
	EXPECT_EQ(receive(pair.first, 10, MSG_WAITALL), "still here");

	// WHEN: the other side closes
	pair.second.reset();
	EXPECT_EQ(recv(pair.first, data, sizeof(data), 0), 0);
}

TEST(Stream, ShutdownOfReceivingEndsTheStreamHere)
{
	const conformance::TcpPair pair;
	EXPECT_EQ(shutdown(pair.first, SHUT_RD), 0);
	char data[4];
	EXPECT_EQ(recv(pair.first, data, sizeof(data), 0), 0);

	// THEN: sending still works
	EXPECT_EQ(send(pair.first, "x", 1, 0), 1);
	EXPECT_EQ(receive(pair.second, 1), "x");
}

TEST(Stream, ShutdownWakesAThreadThatWaitsForData)
{
	// GIVEN: a thread that waits for the next command, as each client thread of the px4 server does
	const conformance::TcpPair pair;
	std::thread reader([&pair] {
		char data[4];
		EXPECT_EQ(read(pair.first, data, sizeof(data)), 0);
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	// WHEN: another thread shuts the connection down
	const Stopwatch time;
	EXPECT_EQ(shutdown(pair.first, SHUT_RDWR), 0);

	// THEN: the thread sees the end of the stream at once
	reader.join();
	EXPECT_LT(time.ms(), 2000);
}

TEST(Stream, SendingToAClosedPeerFailsWithoutEndingTheProcess)
{
	conformance::TcpPair pair;
	pair.second.reset();

	// WHEN: data is sent until the system has heard that nobody is there
	int error = 0;

	for (int i = 0; i < 200 && error == 0; i++) {
		errno = 0;

		if (send(pair.first, "x", 1, MSG_NOSIGNAL) == -1) {
			error = errno;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	// THEN: the connection counts as reset or broken
	EXPECT_TRUE(error == EPIPE || error == ECONNRESET) << strerror(error);
	EXPECT_ERRNO(send(pair.first, "x", 1, MSG_NOSIGNAL), {EPIPE, ECONNRESET});
}

TEST(Stream, ACloseWithoutLingeringResetsThePeer)
{
	conformance::TcpPair pair;
	const linger none{1, 0};
	EXPECT_EQ(setsockopt(pair.first, SOL_SOCKET, SO_LINGER, &none, sizeof(none)), 0);
	linger read_back{};
	socklen_t length = sizeof(read_back);
	EXPECT_EQ(getsockopt(pair.first, SOL_SOCKET, SO_LINGER, &read_back, &length), 0);
	EXPECT_NE(read_back.l_onoff, 0);
	EXPECT_EQ(read_back.l_linger, 0);

	pair.first.reset();
	char data[4];
	EXPECT_ERRNO(recv(pair.second, data, sizeof(data), 0), ECONNRESET);
}

TEST(Stream, WhatHasArrivedOutlivesAReset)
{
	// GIVEN: a peer that sends something and resets the connection, as a simulator does that somebody ends
	conformance::TcpPair pair;
	EXPECT_EQ(send(pair.first, "last words", 10, 0), 10);
	EXPECT_TRUE(wait_for(pair.second, POLLIN) & POLLIN);
	reset_by_peer(pair);
	const Stopwatch time;

	// poll() tells of the data at once. Asked for POLLHUP alone, macOS says nothing
	while (!(wait_for(pair.second, POLLIN | POLLHUP) & POLLHUP) && time.ms() < 1000) {
		std::this_thread::yield();
	}

	char data[20];

	// THEN: the data stays until it is read, and the error comes after it
	if (!applies(conformance::limits::data_before_a_reset)) {
		EXPECT_EQ(recv(pair.second, data, sizeof(data), 0), 10);
	}

	EXPECT_ERRNO(recv(pair.second, data, sizeof(data), 0), ECONNRESET);
}

TEST(Stream, EveryFunctionThatReceivesSaysWhatIsWrong)
{
	for (const Receive &receive_with : kReceives) {
		SCOPED_TRACE(receive_with.function);

		// WHEN: there is no connection, or the peer has reset it
		EXPECT_ERRNO(receive_with.call(Fd{socket(AF_INET, SOCK_STREAM, 0)}, 0), ENOTCONN);
		conformance::TcpPair pair;
		reset_by_peer(pair);
		EXPECT_ERRNO(receive_with.call(pair.second, 0), ECONNRESET);

		if (receive_with.takes_flags) {
			// WHEN: nothing urgent has come
			EXPECT_ERRNO(receive_with.call(conformance::TcpPair().second, MSG_OOB), EINVAL);
		}
	}
}

TEST(Stream, EveryFunctionThatSendsSaysWhatIsWrong)
{
	const auto handler = signal(SIGPIPE, SIG_IGN);

	for (const Send &send_with : kSends) {
		SCOPED_TRACE(send_with.function);

		// WHEN: there is no connection
		EXPECT_ERRNO(send_with.call(Fd{socket(AF_INET, SOCK_STREAM, 0)}, "x", 0, nullptr), {ENOTCONN, EPIPE});

		// WHEN: this side has said that it will send no more
		const conformance::TcpPair finished;
		EXPECT_EQ(shutdown(finished.first, SHUT_WR), 0);
		EXPECT_ERRNO(send_with.call(finished.first, "x", 0, nullptr), EPIPE);

		// WHEN: the peer has reset the connection
		// THEN: that may be told once, and then the connection is broken
		conformance::TcpPair pair;
		reset_by_peer(pair);
		EXPECT_ERRNO(send_with.call(pair.second, "x", 0, nullptr), {ECONNRESET, EPIPE});
		EXPECT_ERRNO(send_with.call(pair.second, "x", 0, nullptr), EPIPE);

		// WHEN: there is no room, and the call must not wait
		const conformance::UnixPair full;
		conformance::fill(full.first);
		EXPECT_ERRNO(send_with.call(full.first, "x", 0, nullptr), {EAGAIN, EWOULDBLOCK});

#ifndef LACKS_SEND_DONTWAIT

		if (send_with.takes_flags) {
			EXPECT_EQ(fcntl(full.first, F_SETFL, 0), 0);
			EXPECT_ERRNO(send_with.call(full.first, "x", MSG_DONTWAIT, nullptr), {EAGAIN, EWOULDBLOCK});
		}

#endif
	}

	signal(SIGPIPE, handler);
}

TEST(Stream, ConnectingToAClosedPortIsRefused)
{
	const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_ERRNO(connect_to(fd, closed_port(SOCK_STREAM)), ECONNREFUSED);

	// WHEN: the socket must not block
	// THEN: the error is reported by poll() and SO_ERROR, once
	const Fd nonblocking{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(nonblocking);
	errno = 0;

	if (connect_to(nonblocking, closed_port(SOCK_STREAM)) == -1 && errno == EINPROGRESS) {
		const short events = wait_for(nonblocking, POLLOUT);
		EXPECT_TRUE(events & (POLLERR | POLLHUP | POLLOUT)) << events;
		EXPECT_EQ(option(nonblocking, SOL_SOCKET, SO_ERROR), ECONNREFUSED);
		EXPECT_EQ(option(nonblocking, SOL_SOCKET, SO_ERROR), 0);

	} else {
		EXPECT_EQ(errno, ECONNREFUSED);
	}
}

#ifndef LACKS_RECONNECTING
TEST(Stream, AFailedConnectIsReportedOnce)
{
	// GIVEN: a socket whose connect() has failed, and nobody has asked for the error
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(client);
	errno = 0;

	if (connect_to(client, closed_port(SOCK_STREAM)) == -1 && errno == EINPROGRESS) {
		wait_for(client, POLLOUT);

		// THEN: the next call says so
		EXPECT_ERRNO(connect_to(client, closed_port(SOCK_STREAM)), ECONNREFUSED);
	}

	// WHEN: it connects to a port where somebody listens. THEN: the old error is gone
	const Fd listener = listening_socket();
	errno = 0;

	if (connect_to(client, address_of(listener)) == -1) {
		EXPECT_EQ(errno, EINPROGRESS) << strerror(errno);
	}

	EXPECT_EQ(wait_for(client, POLLOUT), POLLOUT);
	EXPECT_EQ(option(client, SOL_SOCKET, SO_ERROR), 0);
}
#endif

TEST(Stream, ANonBlockingConnectFinishesInTheBackground)
{
	const Fd listener = listening_socket();
	const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(fd);

	// WHEN: the connection is started
	errno = 0;

	if (connect_to(fd, address_of(listener)) == -1) {
		EXPECT_EQ(errno, EINPROGRESS) << strerror(errno);
	}

	// THEN: the socket becomes writable, has no error and is connected
	EXPECT_EQ(wait_for(fd, POLLOUT), POLLOUT);
	ASSERT_EQ(option(fd, SOL_SOCKET, SO_ERROR), 0);

	// THEN: a second attempt says that it is connected. Linux reports the success of the first one instead, once
	if (connect_to(fd, address_of(listener)) == -1) {
		EXPECT_EQ(errno, EISCONN) << strerror(errno);
	}

	EXPECT_ERRNO(connect_to(fd, address_of(listener)), EISCONN);
	const Fd server{accept(listener, nullptr, nullptr)};
	EXPECT_EQ(send(fd, "x", 1, 0), 1);
	EXPECT_EQ(receive(server, 1), "x");
}

TEST(Stream, ANonBlockingSocketSendsWhatFits)
{
	const conformance::TcpPair pair;
	set_nonblocking(pair.first);
	set_nonblocking(pair.second);
	std::string sent;
	bool is_full = false;

	// WHEN: more is sent than the buffers hold
	for (int i = 0; i < 5000 && !is_full; i++) {
		const std::string block(100000, static_cast<char>(i));
		errno = 0;
		const ssize_t length = send(pair.first, block.data(), block.size(), MSG_NOSIGNAL);

		if (length >= 0) {
			sent.append(block, 0, length);
			continue;
		}

		// THEN: the call fails instead of blocking. There can be room again after a moment, when the other side has
		// taken data over
		ASSERT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK) << strerror(errno);
		is_full = wait_for(pair.first, POLLOUT, 10) == 0;
	}

	// THEN: poll() knows as well that nothing fits, and what was accepted arrives in order
	EXPECT_TRUE(is_full);
	std::string received;

	while (received.size() < sent.size()) {
		ASSERT_TRUE(wait_for(pair.second, POLLIN) & POLLIN);
		received += receive(pair.second, 1 << 20);
	}

	EXPECT_TRUE(received == sent);
	EXPECT_TRUE(wait_for(pair.first, POLLOUT) & POLLOUT);
	char data[4];
	EXPECT_ERRNO(recv(pair.second, data, sizeof(data), 0), {EAGAIN, EWOULDBLOCK});
}

TEST(Stream, AcceptNeedsAListeningSocket)
{
	// WHEN: the socket does not listen
	EXPECT_ERRNO(accept(bound_socket(SOCK_STREAM), nullptr, nullptr), EINVAL);
	EXPECT_ERRNO(accept(bound_socket(SOCK_DGRAM), nullptr, nullptr), {EOPNOTSUPP, EINVAL});
	EXPECT_ERRNO(listen(bound_socket(SOCK_DGRAM), 1), EOPNOTSUPP);
	EXPECT_ERRNO(listen(conformance::TcpPair().first, 1), EINVAL);

	// WHEN: nobody has connected
	const Fd listener = listening_socket();
	set_nonblocking(listener);
	EXPECT_ERRNO(accept(listener, nullptr, nullptr), {EAGAIN, EWOULDBLOCK});
#ifndef LACKS_ACCEPT4
	EXPECT_ERRNO(accept4(bound_socket(SOCK_DGRAM), nullptr, nullptr, 0), {EOPNOTSUPP, EINVAL});
	EXPECT_ERRNO(accept4(listener, nullptr, nullptr, 0), {EAGAIN, EWOULDBLOCK});
#endif
}

TEST(Stream, EveryWaitingConnectionIsAccepted)
{
	// GIVEN: several clients that connect before the first accept()
	constexpr int kCount = 5;
	const Fd listener = listening_socket(kCount);
	std::vector<Fd> clients;

	for (int i = 0; i < kCount; i++) {
		clients.emplace_back(socket(AF_INET, SOCK_STREAM, 0));
		ASSERT_EQ(connect_to(clients.back(), address_of(listener)), 0) << strerror(errno);
		EXPECT_EQ(write(clients.back(), &i, sizeof(i)), static_cast<ssize_t>(sizeof(i)));
	}

	// WHEN: they are accepted
	int sum = 0;

	for (int i = 0; i < kCount; i++) {
		const Fd server{accept(listener, nullptr, nullptr)};
		int number = -1;
		EXPECT_EQ(recv(server, &number, sizeof(number), MSG_WAITALL), static_cast<ssize_t>(sizeof(number)));
		sum += number;
	}

	// THEN: each of them is there once
	EXPECT_EQ(sum, 0 + 1 + 2 + 3 + 4);
}

#ifndef LACKS_ACCEPT4
TEST(Stream, Accept4SetsTheFlagsOfTheNewDescriptor)
{
	const Fd listener = listening_socket();
	const int flags[] {0, SOCK_NONBLOCK, SOCK_CLOEXEC, SOCK_NONBLOCK | SOCK_CLOEXEC};

	for (int flag : flags) {
		const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
		EXPECT_EQ(connect_to(client, address_of(listener)), 0);
		const Fd server{accept4(listener, nullptr, nullptr, flag)};
		EXPECT_EQ((fcntl(server, F_GETFL) & O_NONBLOCK) != 0, (flag & SOCK_NONBLOCK) != 0);
		EXPECT_EQ(fcntl(server, F_GETFD), flag & SOCK_CLOEXEC ? FD_CLOEXEC : 0);
	}

	EXPECT_ERRNO(accept4(listener, nullptr, nullptr, 0x7), EINVAL);
}
#endif

TEST(Stream, ShutdownNeedsAConnection)
{
	const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_ERRNO(shutdown(fd, SHUT_WR), ENOTCONN);
	EXPECT_ERRNO(shutdown(conformance::TcpPair().first, 99), EINVAL);
	char data[4];
	EXPECT_ERRNO(recv(fd, data, sizeof(data), 0), ENOTCONN);
	EXPECT_ERRNO(send(fd, data, sizeof(data), MSG_NOSIGNAL), {ENOTCONN, EPIPE});
}

TEST(Stream, UrgentDataLeavesAMark)
{
	const conformance::TcpPair pair;
	EXPECT_EQ(sockatmark(pair.second), 0);

	// WHEN: one byte is sent out of band
	EXPECT_EQ(send(pair.first, "ab", 2, 0), 2);
	EXPECT_EQ(send(pair.first, "!", 1, MSG_OOB), 1);
	EXPECT_EQ(send(pair.first, "cd", 2, 0), 2);

	// THEN: reading stops at the mark, and the byte is read separately
#ifndef LACKS_POLLPRI
	EXPECT_TRUE(wait_for(pair.second, POLLPRI) & POLLPRI);
#endif
	EXPECT_EQ(receive(pair.second, 2, MSG_WAITALL), "ab");
	const Stopwatch time;

	while (sockatmark(pair.second) == 0 && time.seconds() < 5) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(sockatmark(pair.second), 1);
	EXPECT_EQ(receive(pair.second, 1, MSG_OOB), "!");
	EXPECT_EQ(receive(pair.second, 2, MSG_WAITALL), "cd");
	EXPECT_EQ(sockatmark(pair.second), 0);
}

TEST(SocketOption, CanBeSetAndReadBack)
{
	const conformance::TcpPair pair;
	const Fd &fd = pair.first;

	for (int name : {SO_REUSEADDR, SO_KEEPALIVE, SO_OOBINLINE}) {
		for (int value : {1, 0}) {
			EXPECT_EQ(set_option(fd, SOL_SOCKET, name, value), 0) << name;
			EXPECT_EQ(option(fd, SOL_SOCKET, name) != 0, value != 0) << name;
		}
	}

	EXPECT_EQ(option(fd, SOL_SOCKET, SO_TYPE), SOCK_STREAM);
	EXPECT_EQ(option(bound_socket(SOCK_DGRAM), SOL_SOCKET, SO_TYPE), SOCK_DGRAM);
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_ERROR), 0);
#ifndef LACKS_SO_ACCEPTCONN
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_ACCEPTCONN), 0);
	EXPECT_NE(option(listening_socket(), SOL_SOCKET, SO_ACCEPTCONN), 0);
#endif
#ifndef LACKS_SO_DOMAIN
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_DOMAIN), AF_INET);
	EXPECT_EQ(option(fd, SOL_SOCKET, SO_PROTOCOL), IPPROTO_TCP);
#endif

	// THEN: buffers are at least as large as asked for
	for (int name : {SO_RCVBUF, SO_SNDBUF}) {
		EXPECT_EQ(set_option(fd, SOL_SOCKET, name, 30000), 0);
		EXPECT_GE(option(fd, SOL_SOCKET, name), 30000);
	}

	// THEN: the options of TCP work too
	for (int value : {1, 0}) {
		EXPECT_EQ(set_option(fd, IPPROTO_TCP, TCP_NODELAY, value), 0);
		EXPECT_EQ(option(fd, IPPROTO_TCP, TCP_NODELAY) != 0, value != 0);
	}

#ifndef LACKS_TCP_KEEPIDLE

	for (int name : {TCP_KEEPIDLE, TCP_KEEPINTVL, TCP_KEEPCNT}) {
		if (applies(conformance::limits::keepalive_times)) {
			EXPECT_ERRNO(set_option(fd, IPPROTO_TCP, name, 7), ENOPROTOOPT);

		} else {
			EXPECT_EQ(set_option(fd, IPPROTO_TCP, name, 7), 0);
			EXPECT_EQ(option(fd, IPPROTO_TCP, name), 7);
		}
	}

#endif
}

TEST(SocketOption, UnknownOptionsAndShortValuesAreRefused)
{
	const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
	int value = 1;
	socklen_t length = sizeof(value);
	EXPECT_ERRNO(set_option(fd, SOL_SOCKET, 0x7777, 1), ENOPROTOOPT);
	EXPECT_ERRNO(getsockopt(fd, SOL_SOCKET, 0x7777, &value, &length), ENOPROTOOPT);
	EXPECT_ERRNO(set_option(fd, IPPROTO_TCP, 0x7777, 1), ENOPROTOOPT);
	EXPECT_ERRNO(setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &value, 1), EINVAL);
}

TEST(SocketOption, AReusedAddressDoesNotTakeAPortInUse)
{
	// GIVEN: a listening socket whose address may be reused
	const Fd first{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_EQ(set_option(first, SOL_SOCKET, SO_REUSEADDR, 1), 0);
	EXPECT_EQ(bind_to(first, loopback()), 0);
	EXPECT_EQ(listen(first, 1), 0);

	// WHEN: a second one asks for the same port with the same option
	const Fd second{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_EQ(set_option(second, SOL_SOCKET, SO_REUSEADDR, 1), 0);
	sockaddr_in address = address_of(first);

	// THEN: it does not get it: the option allows the reuse of old connections, not of a live listener
	EXPECT_ERRNO(bind_to(second, address), EADDRINUSE);
}

TEST(SocketOption, AServerCanRestartAtOnce)
{
	// GIVEN: a server that closed its connections first, so that the system still remembers them
	sockaddr_in address;
	{
		Fd listener{socket(AF_INET, SOCK_STREAM, 0)};
		EXPECT_EQ(set_option(listener, SOL_SOCKET, SO_REUSEADDR, 1), 0);
		EXPECT_EQ(bind_to(listener, loopback()), 0);
		EXPECT_EQ(listen(listener, 1), 0);
		address = address_of(listener);
		const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
		ASSERT_EQ(connect_to(client, address), 0) << strerror(errno);
		Fd server{accept(listener, nullptr, nullptr)};
		server.reset();
		listener.reset();
		char data[4];
		EXPECT_EQ(recv(client, data, sizeof(data), 0), 0);
	}

	// WHEN: it starts again with the option
	const Fd listener{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_EQ(set_option(listener, SOL_SOCKET, SO_REUSEADDR, 1), 0);

	// THEN: it gets its port back
	EXPECT_EQ(bind_to(listener, address), 0);
	EXPECT_EQ(listen(listener, 1), 0);
}

TEST(Message, GathersAndScattersOneDatagram)
{
	const Fd receiver = bound_socket(SOCK_DGRAM);
	const Fd sender = bound_socket(SOCK_DGRAM);
	sockaddr_in to = address_of(receiver);
	char head[] = "head-", tail[] = "tail";
	iovec parts[] {{head, 5}, {tail, 4}};
	msghdr message{};
	message.msg_name = &to;
	message.msg_namelen = sizeof(to);
	message.msg_iov = parts;
	message.msg_iovlen = 2;

	// WHEN: two buffers are sent twice
	EXPECT_EQ(sendmsg(sender, &message, 0), 9);
	EXPECT_EQ(sendmsg(sender, &message, 0), 9);

	// THEN: they arrive as one datagram, spread over the buffers of the receiver
	char first[4], second[16];
	iovec buffers[] {{first, sizeof(first)}, {second, sizeof(second)}};
	sockaddr_in from{};
	msghdr answer{};
	answer.msg_name = &from;
	answer.msg_namelen = sizeof(from);
	answer.msg_iov = buffers;
	answer.msg_iovlen = 2;
	EXPECT_EQ(recvmsg(receiver, &answer, MSG_PEEK), 9);
	EXPECT_EQ(recvmsg(receiver, &answer, 0), 9);
	EXPECT_EQ(std::string(first, 4) + std::string(second, 5), "head-tail");
	EXPECT_EQ(from.sin_port, address_of(sender).sin_port);
	EXPECT_EQ(answer.msg_namelen, sizeof(from));
	EXPECT_EQ(answer.msg_flags & (MSG_TRUNC | MSG_CTRUNC), 0);

	// WHEN: the buffers are too short
	// THEN: a flag says so
	answer.msg_iovlen = 1;
	EXPECT_EQ(recvmsg(receiver, &answer, 0), 4);
	EXPECT_TRUE(answer.msg_flags & MSG_TRUNC);
	EXPECT_ERRNO(recvmsg(receiver, &answer, MSG_DONTWAIT), {EAGAIN, EWOULDBLOCK});
}

TEST(Message, LimitsTheNumberOfBuffers)
{
	const conformance::UdpPair pair;
	char byte = 'x';
	std::vector<iovec> parts(IOV_MAX + 1, iovec{&byte, 1});
	msghdr message{};
	message.msg_iov = parts.data();
	message.msg_iovlen = IOV_MAX;
	EXPECT_EQ(sendmsg(pair.first, &message, 0), IOV_MAX);
	EXPECT_EQ(receive(pair.second, 4096), std::string(IOV_MAX, 'x'));
	message.msg_iovlen = IOV_MAX + 1;
	EXPECT_ERRNO(sendmsg(pair.first, &message, 0), EMSGSIZE);
	EXPECT_ERRNO(recvmsg(pair.second, &message, 0), EMSGSIZE);
}

TEST(Message, WritevMakesOneDatagram)
{
	const conformance::UdpPair pair;
	char head[] = "ab", tail[] = "cde";
	const iovec parts[] {{head, 2}, {tail, 3}};
	EXPECT_EQ(writev(pair.first, parts, 2), 5);

	char first[1], second[16];
	const iovec buffers[] {{first, 1}, {second, sizeof(second)}};
	EXPECT_EQ(readv(pair.second, buffers, 2), 5);
	EXPECT_EQ(first[0], 'a');
	EXPECT_EQ(std::string(second, 4), "bcde");
}

/**
 * POSIX does not say where 0.0.0.0 and :: lead to. Linux takes them for this computer, macOS too for connections, and PX4
 * connects to a simulator with 0.0.0.0 unless it is told an address (SimulatorMavlink.cpp).
 */
class ZeroAddress : public testing::Test
{
protected:
	static sockaddr_in with_zeros(sockaddr_in address)
	{
		address.sin_addr.s_addr = htonl(INADDR_ANY);
		return address;
	}

	/** The address of the peer as text, without the port. */
	static std::string peer_of(int fd)
	{
		sockaddr_storage address{};
		socklen_t length = sizeof(address);
		EXPECT_EQ(getpeername(fd, reinterpret_cast<sockaddr *>(&address), &length), 0) << strerror(errno);
		char text[INET6_ADDRSTRLEN] {};
		const void *const number = address.ss_family == AF_INET6 ? static_cast<void *>(&reinterpret_cast<sockaddr_in6 &>(address).sin6_addr)
					   : &reinterpret_cast<sockaddr_in &>(address).sin_addr;
		EXPECT_NE(inet_ntop(address.ss_family, number, text, sizeof(text)), nullptr);
		return text;
	}
};

TEST_F(ZeroAddress, LeadsToAServerOnThisComputer)
{
	const Fd listener = listening_socket();
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_to(client, with_zeros(address_of(listener))), 0) << strerror(errno);
	EXPECT_EQ(peer_of(client), "127.0.0.1");
	const Fd server{accept(listener, nullptr, nullptr)};
	EXPECT_EQ(write(server, "x", 1), 1);
	EXPECT_EQ(receive(client, 1), "x");

	// WHEN: no simulator is there yet
	const Fd early{socket(AF_INET, SOCK_STREAM, 0)};
	EXPECT_ERRNO(connect_to(early, with_zeros(closed_port(SOCK_STREAM))), ECONNREFUSED);

	// THEN: a socket that does not block can connect to it as well
	const Fd nonblocking{socket(AF_INET, SOCK_STREAM, 0)};
	set_nonblocking(nonblocking);
	EXPECT_TRUE(connect_to(nonblocking, with_zeros(address_of(listener))) == 0 || errno == EINPROGRESS) << strerror(errno);
	EXPECT_TRUE(wait_for(nonblocking, POLLOUT) & POLLOUT);
	EXPECT_EQ(option(nonblocking, SOL_SOCKET, SO_ERROR), 0);
}

#ifndef __APPLE__ // refuses datagrams to it, and has one address on the loopback interface
TEST_F(ZeroAddress, LeadsDatagramsToThisComputer)
{
	const Fd receiver = bound_socket(SOCK_DGRAM);
	sockaddr_in zeros = with_zeros(address_of(receiver));

	// WHEN: each datagram has the address
	const Fd sender{socket(AF_INET, SOCK_DGRAM, 0)};
	ASSERT_EQ(send_to(sender, "sendto", zeros), 6) << strerror(errno);
	EXPECT_EQ(receive(receiver, 16), "sendto");
	char text[] = "sendmsg";
	iovec part{text, 7};
	msghdr message{};
	message.msg_name = &zeros;
	message.msg_namelen = sizeof(zeros);
	message.msg_iov = &part;
	message.msg_iovlen = 1;
	ASSERT_EQ(sendmsg(sender, &message, 0), 7) << strerror(errno);
	EXPECT_EQ(receive(receiver, 16), "sendmsg");

	// WHEN: the socket is connected to it
	ASSERT_EQ(connect_to(sender, zeros), 0) << strerror(errno);
	EXPECT_EQ(peer_of(sender), "127.0.0.1");
	EXPECT_EQ(write(sender, "write", 5), 5);
	EXPECT_EQ(receive(receiver, 16), "write");
}

TEST_F(ZeroAddress, IsThatOfTheSocketItselfIfItHasOne)
{
	// GIVEN: a client that is bound to another address of this computer than the usual one
	const Fd listener{socket(AF_INET, SOCK_STREAM, 0)};
	sockaddr_in everywhere{};
	everywhere.sin_family = AF_INET;
	ASSERT_EQ(bind_to(listener, everywhere), 0);
	ASSERT_EQ(listen(listener, 1), 0);
	sockaddr_in second = loopback();
	second.sin_addr.s_addr = htonl(INADDR_LOOPBACK + 1);
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
	ASSERT_EQ(bind_to(client, second), 0) << strerror(errno);

	// WHEN: it connects to 0.0.0.0
	ASSERT_EQ(connect_to(client, with_zeros(address_of(listener))), 0) << strerror(errno);

	// THEN: that is its own address
	EXPECT_EQ(peer_of(client), "127.0.0.2");
}

TEST_F(ZeroAddress, OfIpv6IsThisComputerToo)
{
	const Fd receiver{socket(AF_INET6, SOCK_DGRAM, 0)};
	sockaddr_in6 address{};
	address.sin6_family = AF_INET6;
	address.sin6_addr = in6addr_loopback;
	sockaddr *const generic_address = reinterpret_cast<sockaddr *>(&address);

	if (receiver < 0 || bind(receiver, generic_address, sizeof(address)) != 0) {
		GTEST_SKIP() << "no IPv6 here";
	}

	socklen_t length = sizeof(address);
	ASSERT_EQ(getsockname(receiver, generic_address, &length), 0);
	address.sin6_addr = in6addr_any;
	const Fd sender{socket(AF_INET6, SOCK_DGRAM, 0)};
	ASSERT_EQ(sendto(sender, "sendto", 6, 0, generic_address, sizeof(address)), 6) << strerror(errno);
	EXPECT_EQ(receive(receiver, 16), "sendto");
	ASSERT_EQ(connect(sender, generic_address, sizeof(address)), 0) << strerror(errno);
	EXPECT_EQ(peer_of(sender), "::1");

	// WHEN: a socket for both families has zeros of IPv4
	const Fd both{socket(AF_INET6, SOCK_DGRAM, 0)};
	const int off = 0;
	EXPECT_EQ(setsockopt(both, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof(off)), 0);
	ASSERT_EQ(inet_pton(AF_INET6, "::ffff:0.0.0.0", &address.sin6_addr), 1);
	ASSERT_EQ(connect(both, generic_address, sizeof(address)), 0) << strerror(errno);
	EXPECT_EQ(peer_of(both), "::ffff:127.0.0.1");

	// WHEN: such a socket has an address of IPv4 itself, and connects to zeros of IPv6
	const Fd bound{socket(AF_INET6, SOCK_DGRAM, 0)};
	sockaddr_in6 own{};
	own.sin6_family = AF_INET6;
	ASSERT_EQ(inet_pton(AF_INET6, "::ffff:127.0.0.1", &own.sin6_addr), 1);
	EXPECT_EQ(setsockopt(bound, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof(off)), 0);
	ASSERT_EQ(bind(bound, reinterpret_cast<const sockaddr *>(&own), sizeof(own)), 0) << strerror(errno);
	address.sin6_addr = in6addr_any;
	ASSERT_EQ(connect(bound, generic_address, sizeof(address)), 0) << strerror(errno);
	EXPECT_EQ(peer_of(bound), "::ffff:127.0.0.1");
}
#endif

TEST(SocketPair, ConnectsBothDirections)
{
	for (int type : {SOCK_STREAM, SOCK_DGRAM}) {
		conformance::UnixPair pair(type);
		EXPECT_EQ(option(pair.first, SOL_SOCKET, SO_TYPE), type);
		EXPECT_EQ(write(pair.first, "ping", 4), 4);
		EXPECT_EQ(receive(pair.second, 16), "ping");
		EXPECT_EQ(write(pair.second, "pong", 4), 4);
		EXPECT_EQ(receive(pair.first, 16), "pong");
	}
}

TEST(SocketPair, KeepsTheBoundariesOfDatagramsOnly)
{
	const conformance::UnixPair datagrams(SOCK_DGRAM);
	EXPECT_EQ(send(datagrams.first, "ab", 2, 0), 2);
	EXPECT_EQ(send(datagrams.first, "cd", 2, 0), 2);
	EXPECT_EQ(receive(datagrams.second, 16), "ab");
	EXPECT_EQ(receive(datagrams.second, 16), "cd");

	conformance::UnixPair stream(SOCK_STREAM);
	EXPECT_EQ(send(stream.first, "ab", 2, 0), 2);
	EXPECT_EQ(send(stream.first, "cd", 2, 0), 2);
	stream.first.reset();
	EXPECT_EQ(receive(stream.second, 16, MSG_WAITALL), "abcd");
	EXPECT_EQ(receive(stream.second, 16), "");
}

TEST(SocketPair, IsPrivateAndHasTheFamilyItWasAskedFor)
{
	int fds[2] {-1, -1};
	EXPECT_ERRNO(socketpair(AF_INET, SOCK_STREAM, 0, fds), {EOPNOTSUPP, EAFNOSUPPORT, EPROTONOSUPPORT});
	EXPECT_ERRNO(socketpair(12345, SOCK_STREAM, 0, fds), EAFNOSUPPORT);

	const conformance::UnixPair pair;
	sockaddr_storage address{};
	socklen_t length = sizeof(address);
	EXPECT_EQ(getsockname(pair.first, reinterpret_cast<sockaddr *>(&address), &length), 0);
	EXPECT_EQ(address.ss_family, AF_UNIX);
}

/** Sockets with a name in the file system, which connect px4 and its px4-MODULE clients. */
class UnixSocket : public conformance::TempDirectory
{
protected:
	/** Addresses are short, so the name is relative to the working directory. */
	sockaddr_un named(const std::string &name) const
	{
		sockaddr_un address{};
		address.sun_family = AF_UNIX;
		const std::string relative = directory().substr(directory().rfind('/') + 1) + "/" + name;
		EXPECT_LT(relative.size(), sizeof(address.sun_path));
		strncpy(address.sun_path, relative.c_str(), sizeof(address.sun_path) - 1);
		return address;
	}

	static const sockaddr *generic(const sockaddr_un &address) { return reinterpret_cast<const sockaddr *>(&address); }

	int bind_name(int fd, const std::string &name) const { return bind(fd, generic(named(name)), sizeof(sockaddr_un)); }
	int connect_name(int fd, const std::string &name) const { return connect(fd, generic(named(name)), sizeof(sockaddr_un)); }
};

TEST_F(UnixSocket, IsFoundByItsName)
{
	// GIVEN: a server with a name
	const Fd listener{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_GE(listener, 0);
	ASSERT_EQ(bind_name(listener, "server"), 0) << strerror(errno);
	ASSERT_EQ(listen(listener, 10), 0);

	// THEN: the name exists and is a socket
	struct stat status {};
	EXPECT_EQ(lstat(path("server").c_str(), &status), 0);
	EXPECT_TRUE(S_ISSOCK(status.st_mode)) << std::oct << status.st_mode;

	// WHEN: a client connects
	const Fd client{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(connect_name(client, "server"), 0) << strerror(errno);
	EXPECT_TRUE(wait_for(listener, POLLIN) & POLLIN);
	const Fd server{accept(listener, nullptr, nullptr)};
	ASSERT_GE(server, 0);

	// THEN: both directions work, and the client can see where it is connected
	EXPECT_EQ(write(client, "command", 7), 7);
	EXPECT_EQ(receive(server, 7, MSG_WAITALL), "command");
	EXPECT_EQ(write(server, "answer", 6), 6);
	EXPECT_EQ(receive(client, 6, MSG_WAITALL), "answer");

	for (bool peer : {false, true}) {
		sockaddr_un address{};
		socklen_t length = sizeof(address);
		sockaddr *const target = reinterpret_cast<sockaddr *>(&address);
		EXPECT_EQ(peer ? getpeername(client, target, &length) : getsockname(listener, target, &length), 0);
		EXPECT_EQ(address.sun_family, AF_UNIX);
		EXPECT_STREQ(address.sun_path, named("server").sun_path);
	}

	EXPECT_EQ(shutdown(server, SHUT_RDWR), 0);
	EXPECT_EQ(receive(client, 1), "");
}

TEST_F(UnixSocket, EveryClientEndsTheWaitOfTheServer)
{
	// GIVEN: a server that waits for clients and for the end of eight connections, as the one of px4 does
	constexpr int kClients = 1000;
	const Fd listener{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(bind_name(listener, "server"), 0) << strerror(errno);
	ASSERT_EQ(listen(listener, 1), 0);
	const std::vector<conformance::UnixPair> connections(8);
	std::vector<pollfd> entries{{listener, POLLIN, 0}};

	for (const conformance::UnixPair &connection : connections) {
		entries.push_back({connection.first, POLLHUP, 0});
	}

	// WHEN: a client connects at any moment of that wait
	std::atomic<int> round{0};
	const conformance::Thread clients([&] {
		const sockaddr_un address = named("server");

		for (int i = 1; i <= kClients; i++)
		{
			const Fd client{socket(AF_UNIX, SOCK_STREAM, 0)};

			while (round < i) {
				std::this_thread::yield();
			}

			if (round > kClients) {
				return;
			}

			conformance::spin(i % 100 * 0.007);
			EXPECT_EQ(connect(client, generic(address), sizeof(address)), 0) << strerror(errno);
			EXPECT_EQ(receive(client, 1), "");
		}
	});

	// THEN: the server hears of it at once
	double longest = 0;

	for (int i = 1; i <= kClients && longest < 2000; i++) {
		const Stopwatch time;
		round = i;
		EXPECT_EQ(poll(entries.data(), static_cast<nfds_t>(entries.size()), 4000), 1);
		longest = std::max(longest, time.ms());
		const Fd server{accept(listener, nullptr, nullptr)};
		EXPECT_GE(server, 0);
	}

	EXPECT_LT(longest, 2000);
	round = kClients + 1;
}

TEST_F(UnixSocket, WhatAProcessHasSentArrivesAfterItsEnd)
{
	const Fd listener{socket(AF_UNIX, SOCK_STREAM, 0)};
	ASSERT_EQ(bind_name(listener, "server"), 0) << strerror(errno);
	ASSERT_EQ(listen(listener, 1), 0);
	expect_everything_of_a_child(listener, named("server").sun_path);
}

TEST_F(UnixSocket, TheNameStaysUntilItIsRemoved)
{
	// GIVEN: a name whose server is gone, as after a crash of px4
	{
		const Fd listener{socket(AF_UNIX, SOCK_STREAM, 0)};
		ASSERT_EQ(bind_name(listener, "server"), 0);
		ASSERT_EQ(listen(listener, 1), 0);
		const Fd second{socket(AF_UNIX, SOCK_STREAM, 0)};
		EXPECT_ERRNO(bind_name(second, "server"), EADDRINUSE);
	}

	// THEN: nobody answers, and the name is taken
	const Fd client{socket(AF_UNIX, SOCK_STREAM, 0)};
	EXPECT_ERRNO(connect_name(client, "server"), ECONNREFUSED);
	const Fd listener{socket(AF_UNIX, SOCK_STREAM, 0)};
	EXPECT_ERRNO(bind_name(listener, "server"), EADDRINUSE);

	// WHEN: the name is removed
	EXPECT_EQ(unlink(path("server").c_str()), 0);

	// THEN: it is free again
	EXPECT_ERRNO(connect_name(client, "server"), ENOENT);
	EXPECT_EQ(bind_name(listener, "server"), 0);
	EXPECT_EQ(listen(listener, 1), 0);
	EXPECT_EQ(connect_name(client, "server"), 0);

	// WHEN: the name of a running server is removed
	// THEN: existing connections go on
	EXPECT_EQ(unlink(path("server").c_str()), 0);
	const Fd server{accept(listener, nullptr, nullptr)};
	EXPECT_EQ(write(client, "x", 1), 1);
	EXPECT_EQ(receive(server, 1), "x");
}

TEST_F(UnixSocket, ReportsWhatIsWrongWithAName)
{
	const Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
	EXPECT_ERRNO(connect_name(fd, "missing"), ENOENT);
	EXPECT_ERRNO(bind_name(fd, "missing/server"), ENOENT);

	// WHEN: the name is an ordinary file
	EXPECT_GE(Fd{open(path("file").c_str(), O_CREAT | O_WRONLY, 0600)}, 0);
	EXPECT_ERRNO(connect_name(fd, "file"), {ECONNREFUSED, ENOTSOCK, EPROTOTYPE});
	EXPECT_ERRNO(bind_name(fd, "file"), EADDRINUSE);
	EXPECT_ERRNO(connect_name(fd, "file/below"), ENOTDIR);
	EXPECT_ERRNO(bind_name(fd, "file/below"), ENOTDIR);

	// WHEN: the way there goes in circles
	if (symlink("two", path("one").c_str()) == 0 && symlink("one", path("two").c_str()) == 0) {
		EXPECT_ERRNO(connect_name(fd, "one/server"), ELOOP);
		EXPECT_ERRNO(bind_name(fd, "one/server"), ELOOP);
	}

	// WHEN: the directory is locked
	if (geteuid() != 0) {
		EXPECT_EQ(mkdir(path("locked").c_str(), 0), 0);
		EXPECT_ERRNO(connect_name(fd, "locked/server"), {EACCES, ENOENT});
		EXPECT_EQ(chmod(path("locked").c_str(), 0755), 0);
	}
}

TEST_F(UnixSocket, CarriesDatagramsBetweenNames)
{
	if (applies(conformance::limits::unix_datagram)) {
		EXPECT_ERRNO(socket(AF_UNIX, SOCK_DGRAM, 0), EPROTOTYPE);
		return;
	}

	const Fd receiver{socket(AF_UNIX, SOCK_DGRAM, 0)};
	const Fd sender{socket(AF_UNIX, SOCK_DGRAM, 0)};
	EXPECT_EQ(bind_name(receiver, "receiver"), 0);
	EXPECT_EQ(sendto(sender, "data", 4, 0, generic(named("receiver")), sizeof(sockaddr_un)), 4);
	EXPECT_EQ(receive(receiver, 16), "data");
}
