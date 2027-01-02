/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file internet_socket.cpp
 *
 * AF_INET and AF_INET6: sockets of Winsock that behave like those of POSIX.
 *
 * Every socket of Winsock is in its non-blocking mode. This is the only file that uses Winsock's
 * header for sockets. The names of <sys/socket.h> have the same values there.
 */

#include <winsock2.h>
#include <ws2tcpip.h>
#include <mstcpip.h>
#include <mswsock.h>

#include "path.h"
#include "socket.h"

#include <fcntl.h>
#include <limits.h>
#include <sys/socket.h>

#include <algorithm>

// mingw-w64 lacks some names of <mstcpip.h> and <mswsock.h>
#ifndef SIO_UDP_NETRESET
#define SIO_UDP_NETRESET _WSAIOW(IOC_VENDOR, 15)
#endif
#ifndef SIO_TCP_INITIAL_RTO
#define SIO_TCP_INITIAL_RTO _WSAIOW(IOC_VENDOR, 17)
typedef struct {
	USHORT Rtt;
	UCHAR MaxSynRetransmissions;
} TCP_INITIAL_RTO_PARAMETERS;
#endif
#ifndef TCP_INITIAL_RTO_UNSPECIFIED_RTT
#define TCP_INITIAL_RTO_UNSPECIFIED_RTT ((USHORT)-1)
#endif
#ifndef TCP_INITIAL_RTO_NO_SYN_RETRANSMISSIONS
#define TCP_INITIAL_RTO_NO_SYN_RETRANSMISSIONS ((UCHAR)-2)
#endif

namespace px4_posix
{

static_assert(sizeof(Address::bytes) == sizeof(sockaddr_storage), "room for every address");

namespace
{

int fail_winsock()
{
	return fail_windows(WSAGetLastError());
}

bool is_loopback(const sockaddr *address)
{
	if (address->sa_family == AF_INET) {
		return (ntohl(reinterpret_cast<const sockaddr_in *>(address)->sin_addr.s_addr) >> 24) == 127;
	}

	return address->sa_family == AF_INET6 && IN6_IS_ADDR_LOOPBACK(&reinterpret_cast<const sockaddr_in6 *>(address)->sin6_addr);
}

/** The IPv4 address in an address: 127.0.0.1 also in ::ffff:127.0.0.1. Null if there is none. */
IN_ADDR *ipv4_in(sockaddr *address)
{
	if (address->sa_family == AF_INET) {
		return &reinterpret_cast<sockaddr_in *>(address)->sin_addr;
	}

	IN6_ADDR &ipv6 = reinterpret_cast<sockaddr_in6 *>(address)->sin6_addr;
	return IN6_IS_ADDR_V4MAPPED(&ipv6) ? reinterpret_cast<IN_ADDR *>(&ipv6.s6_addr[12]) : nullptr;
}

/**
 * send() for a stream under Wine.
 *
 * If a block fits only in part, send() reports all of it on both systems, and the rest is sent later. Windows keeps
 * this promise, Wine from version 10 on (its commit 535c8a84c1e) not always. There the calling thread sends the rest.
 * If there is room again while that thread ends, the server hands the rest to it all the same and forgets it with the
 * thread (async_terminate() in server/async.c, clear_apc_queue() in server/thread.c). What Linux and the server see:
 *
 *   sendmsg(8388608 bytes) = 2613675                      not called again, but send() returns 8388608
 *   01e4: send_socket( flags=00000003, ... ) = PENDING    the rest, for thread 01e4
 *   01e4: terminate_thread( handle=fffffffe, exit_code=0 )
 *   activating write queue for socket 0x59ec4f1a1e80
 *   01e4: *killed* exit_code=0
 *
 * An overlapped send that is cancelled tells how much is sent, and leaves nothing behind. Only under Wine, though:
 * Windows reports nothing then and sends the block all the same, so it would arrive twice.
 */
int send_what_fits(SOCKET socket, const char *data, int size, int flags)
{
	WSABUF buffer{static_cast<ULONG>(size), const_cast<char *>(data)};
	OVERLAPPED operation{};
	const int result = WSASend(socket, &buffer, 1, nullptr, flags, &operation, nullptr);

	if (result != 0 && WSAGetLastError() != WSA_IO_PENDING) {
		return SOCKET_ERROR;
	}

	while (!HasOverlappedIoCompleted(&operation)) { // a cancel has no effect while Wine is about to send more
		CancelIoEx(reinterpret_cast<HANDLE>(socket), &operation);
	}

	if (result != 0 && operation.InternalHigh == 0) {
		WSASetLastError(WSAEWOULDBLOCK);
		return SOCKET_ERROR;
	}

	return static_cast<int>(operation.InternalHigh);
}

} // namespace

class InternetSocket final : public Socket
{
public:
	InternetSocket(SOCKET socket, int socket_domain, int socket_type, int socket_protocol, int open_flags);
	~InternetSocket() override;

	static void stop_all();

	int bind(const sockaddr *address, unsigned int length) override;
	int listen(int backlog) override;
	Socket *accept(Address &peer) override;
	int connect(const sockaddr *address, unsigned int length) override;
	int take_error() override;

	int own_address(Address &address) override;
	int peer_address(Address &address) override;

	ssize_t receive(void *buffer, size_t count, int receive_flags, Address *sender, bool &truncated) override;
	ssize_t send(const void *buffer, size_t count, int send_flags, const sockaddr *receiver, unsigned int length) override;
	int shutdown(int how) override;
	int at_mark() override;

	int get_option(int level, int name, void *value, unsigned int &length) override;
	int set_option(int level, int name, const void *value, unsigned int length) override;
	int set_linger(int seconds) override;

	int available() override;

	short poll(short events) override;
	DWORD watch(Waiter &waiter, short events) override;
	void unwatch(Waiter &waiter) override;

	void close() override;
	HANDLE handle() const override { return reinterpret_cast<HANDLE>(_socket); }

private:
	enum class State : unsigned char { idle, connecting, connected, listening };

	/**
	 * Keeps close() in another thread from closing the socket during a call. Winsock could give its
	 * number to a new socket at once, and the call would then reach that one.
	 */
	class Use
	{
	public:
		explicit Use(InternetSocket &socket) : _guard(socket._lock) {}

	private:
		const SharedLockGuard _guard;
	};

	bool is_stream() const { return type == SOCK_STREAM; }
	int check_address(const sockaddr *address, unsigned int length) const;
	const sockaddr *destination(const sockaddr *address, unsigned int length, Address &room);
	int leave_peer();
	void settle_connection();

	static SRWLOCK _list_lock;
	static InternetSocket *_list;
	InternetSocket *_next{nullptr};

	const bool _is_stream_of_wine; ///< see send_what_fits()
	SRWLOCK _lock = SRWLOCK_INIT;  ///< held to close the socket, shared by those who use it
	SOCKET _socket;                ///< INVALID_SOCKET after close(). Winsock then fails with WSAENOTSOCK

	std::atomic<State> _state{State::idle};
	std::atomic<int> _error{0};               ///< errno of a connection that failed
	std::atomic<bool> _reuse_address{false};
	std::atomic<bool> _receiving_ended{false}; ///< shutdown(SHUT_RD)
	std::atomic<bool> _sending_ended{false};   ///< shutdown(SHUT_WR)
	std::atomic<bool> _peer_ended{false};      ///< the peer has closed or shut down its side
	std::atomic<bool> _reset_reported{false};  ///< the program knows that the peer has reset the connection
	std::atomic<bool> _send_failed{false};     ///< the last send found no room, so Winsock will report FD_WRITE
};

SRWLOCK InternetSocket::_list_lock = SRWLOCK_INIT;
InternetSocket *InternetSocket::_list = nullptr;

InternetSocket::InternetSocket(SOCKET socket, int socket_domain, int socket_type, int socket_protocol, int open_flags) :
	Socket(socket_domain, socket_type, socket_protocol, open_flags),
	_is_stream_of_wine(socket_type == SOCK_STREAM && is_wine()),
	_socket(socket)
{
	u_long on = 1;
	ioctlsocket(_socket, FIONBIO, &on);
	const LockGuard guard(_list_lock);
	_next = _list;
	_list = this;
}

InternetSocket::~InternetSocket()
{
	const LockGuard guard(_list_lock);
	InternetSocket **link = &_list;

	while (*link != this) { link = &(*link)->_next; }

	*link = _next;
}

/** Closes every socket and keeps the locks, so that no thread is in a call of Winsock from now on. */
void InternetSocket::stop_all()
{
	AcquireSRWLockExclusive(&_list_lock);

	for (InternetSocket *socket = _list; socket != nullptr; socket = socket->_next) {
		AcquireSRWLockExclusive(&socket->_lock);
		closesocket(socket->_socket);
	}
}

/** Refuses an address that Winsock would misread. */
int InternetSocket::check_address(const sockaddr *address, unsigned int length) const
{
	if (length >= sizeof(address->sa_family) && address->sa_family != domain) {
		return fail(EAFNOSUPPORT);
	}

	return length < (domain == AF_INET6 ? sizeof(sockaddr_in6) : sizeof(sockaddr_in)) ? fail(EINVAL) : 0;
}

/**
 * Where an address leads to. 0.0.0.0 and :: are this computer, and PX4 connects to a simulator with them, but
 * Winsock refuses both. As on Linux, 0.0.0.0 is the address that the socket itself is bound to, if there is one,
 * and otherwise 127.0.0.1. :: is ::1, or ::ffff:127.0.0.1 for a socket that is bound to an address of IPv4.
 *
 * @param address has passed check_address()
 * @param room for the address if it is another one
 */
const sockaddr *InternetSocket::destination(const sockaddr *address, unsigned int length, Address &room)
{
	std::copy_n(reinterpret_cast<const unsigned char *>(address), std::min<size_t>(length, sizeof(room.bytes)), room.bytes);
	IN_ADDR *const ipv4 = ipv4_in(room.get());
	IN6_ADDR &ipv6 = reinterpret_cast<sockaddr_in6 *>(room.get())->sin6_addr;
	const bool has_zeros = ipv4 ? ipv4->s_addr == INADDR_ANY : IN6_IS_ADDR_UNSPECIFIED(&ipv6);

	// Without a port, zeros end the association of a datagram socket. The port is at the same place in both families
	if (!has_zeros || reinterpret_cast<const sockaddr_in *>(address)->sin_port == 0) {
		return address;
	}

	Address own{};
	const IN_ADDR *const own_ipv4 = own_address(own) == 0 ? ipv4_in(own.get()) : nullptr;

	if (ipv4) {
		ipv4->s_addr = own_ipv4 && own_ipv4->s_addr != INADDR_ANY ? own_ipv4->s_addr : htonl(INADDR_LOOPBACK);

	} else if (own_ipv4) {
		ipv6 = reinterpret_cast<const sockaddr_in6 *>(own.get())->sin6_addr;
		ipv4_in(room.get())->s_addr = htonl(INADDR_LOOPBACK);

	} else {
		ipv6.s6_addr[15] = 1; // the others are zero, so this is ::1
	}

	return room.get();
}

int InternetSocket::bind(const sockaddr *address, unsigned int length)
{
	if (check_address(address, length) != 0) {
		return -1;
	}

	const Use use(*this);
	const BOOL on = TRUE;

	// With Winsock's SO_REUSEADDR a program takes a port from another one that uses it, and without
	// an option it still can get it for a single address
	// (learn.microsoft.com/en-us/windows/win32/winsock/using-so-reuseaddr-and-so-exclusiveaddruse).
	// In POSIX the option lets a server bind while old connections still exist, which Winsock allows
	// unless the port is exclusive, and lets several sockets receive the same multicast datagrams.
	if (!_reuse_address) {
		setsockopt(_socket, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char *>(&on), sizeof(on));

	} else if (!is_stream()) {
		setsockopt(_socket, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&on), sizeof(on));
	}

	if (::bind(_socket, address, static_cast<int>(length)) == 0) {
		return 0;
	}

	// WSAEACCES means that another socket has the port for itself
	const int error = WSAGetLastError();
	return error == WSAEACCES ? fail(EADDRINUSE) : fail_windows(error);
}

int InternetSocket::listen(int backlog)
{
	if (!is_stream()) {
		return fail(EOPNOTSUPP);
	}

	settle_connection();

	if (_state == State::connecting || _state == State::connected) {
		return fail(EINVAL);
	}

	const Use use(*this);

	if (::listen(_socket, std::max(backlog, 1)) != 0) {
		return WSAGetLastError() == WSAEINVAL ? fail(EDESTADDRREQ) : fail_winsock(); // WSAEINVAL: it has no address. Wine gives it one
	}

	_state = State::listening;
	return 0;
}

Socket *InternetSocket::accept(Address &peer)
{
	if (_state != State::listening) {
		errno = is_stream() ? EINVAL : EOPNOTSUPP;
		return nullptr;
	}

	int length = sizeof(peer.bytes);
	SOCKET accepted;
	{
		const Use use(*this);
		accepted = ::accept(_socket, peer.get(), &length);
	}

	if (accepted == INVALID_SOCKET) {
		// WSAECONNRESET: the client has gone before it was accepted
		const int error = WSAGetLastError();
		errno = error == WSAECONNRESET ? ECONNABORTED : errno_from_windows(error);
		return nullptr;
	}

	// The new socket has the event of the listening one, and a child process would inherit it
	WSAEventSelect(accepted, nullptr, 0);
	SetHandleInformation(reinterpret_cast<HANDLE>(accepted), HANDLE_FLAG_INHERIT, 0);
	peer.length = length;
	InternetSocket *const socket = new InternetSocket(accepted, domain, type, protocol, 0);
	socket->_state = State::connected;
	return socket;
}

int InternetSocket::connect(const sockaddr *address, unsigned int length)
{
	settle_connection();

	if (is_stream()) {
		switch (_state) {
		case State::connecting:
			return fail(EALREADY);

		case State::connected:
			return fail(EISCONN);

		case State::listening:
			return fail(EOPNOTSUPP);

		default:
			break;
		}

	} else if (length >= sizeof(address->sa_family) && address->sa_family == AF_UNSPEC) {
		return leave_peer();
	}

	if (check_address(address, length) != 0) {
		return -1;
	}

	if (const int error = _error.exchange(0)) {
		return fail(error); // of an earlier attempt, which no call has reported yet. As on Linux, the next call tries again
	}

	Address room;
	address = destination(address, length, room);
	const Use use(*this);

	if (is_stream() && is_loopback(address)) {
		// Windows asks a closed port three times, for two seconds, also if it is on the same computer
		TCP_INITIAL_RTO_PARAMETERS once{TCP_INITIAL_RTO_UNSPECIFIED_RTT, TCP_INITIAL_RTO_NO_SYN_RETRANSMISSIONS};
		DWORD size;
		WSAIoctl(_socket, SIO_TCP_INITIAL_RTO, &once, sizeof(once), nullptr, 0, &size, nullptr, nullptr);
	}

	if (::connect(_socket, address, static_cast<int>(length)) != 0) {
		if (WSAGetLastError() != WSAEWOULDBLOCK) {
			return fail_winsock();
		}

		_state = State::connecting;
		return fail(EINPROGRESS);
	}

	if (is_stream()) {
		_state = State::connected; // rare: even a connection to the same computer takes a moment
	}

	return 0;
}

/** Ends the association of a datagram socket. In POSIX and in Wine the address for that is AF_UNSPEC, in Winsock zeros. */
int InternetSocket::leave_peer()
{
	const Use use(*this);
	const int size = domain == AF_INET6 ? sizeof(sockaddr_in6) : sizeof(sockaddr_in);
	sockaddr_storage none{};

	if (::connect(_socket, reinterpret_cast<const sockaddr *>(&none), size) == 0) {
		return 0;
	}

	none.ss_family = static_cast<ADDRESS_FAMILY>(domain); // for Winsock
	return ::connect(_socket, reinterpret_cast<const sockaddr *>(&none), size) == 0 ? 0 : fail_winsock();
}

/** Finds out whether a connection that was started is there or has failed. */
void InternetSocket::settle_connection()
{
	if (_state != State::connecting) {
		return;
	}

	// WSAPoll() reports a failed connection since Windows 10 2004 only
	const Use use(*this);
	fd_set connected;
	fd_set failed;
	FD_ZERO(&connected);
	FD_ZERO(&failed);
	FD_SET(_socket, &connected);
	FD_SET(_socket, &failed);
	timeval now{};

	if (::select(0, nullptr, &connected, &failed, &now) <= 0) {
		return;
	}

	State expected = State::connecting;

	if (connected.fd_count) {
		_state.compare_exchange_strong(expected, State::connected);

	} else if (_state.compare_exchange_strong(expected, State::idle)) {
		int error = 0;
		int length = sizeof(error);
		getsockopt(_socket, SOL_SOCKET, SO_ERROR, reinterpret_cast<char *>(&error), &length);
		_error = error ? errno_from_windows(error) : ECONNREFUSED;
	}
}

int InternetSocket::take_error()
{
	settle_connection();

	const int connect_error = _error.exchange(0);

	if (connect_error || (is_stream() && _state != State::connected)) {
		return connect_error; // Wine would report the error of the attempt again
	}

	const Use use(*this);
	int error = 0;
	int length = sizeof(error);
	getsockopt(_socket, SOL_SOCKET, SO_ERROR, reinterpret_cast<char *>(&error), &length);
	_reset_reported = _reset_reported || error == WSAECONNRESET;
	return error ? errno_from_windows(error) : 0;
}

int InternetSocket::own_address(Address &address)
{
	const Use use(*this);
	int length = sizeof(address.bytes);

	if (getsockname(_socket, address.get(), &length) != 0) {
		if (WSAGetLastError() != WSAEINVAL) {
			return fail_winsock(); // another thread has closed the socket
		}

		// The socket has no address yet. In POSIX that is no error
		std::fill_n(address.bytes, sizeof(address.bytes), static_cast<unsigned char>(0));
		address.get()->sa_family = static_cast<ADDRESS_FAMILY>(domain);
		length = domain == AF_INET6 ? sizeof(sockaddr_in6) : sizeof(sockaddr_in);
	}

	address.length = length;
	return 0;
}

int InternetSocket::peer_address(Address &address)
{
	const Use use(*this);
	int length = sizeof(address.bytes);

	if (getpeername(_socket, address.get(), &length) != 0) {
		return fail_winsock();
	}

	address.length = length;
	return 0;
}

ssize_t InternetSocket::receive(void *buffer, size_t count, int receive_flags, Address *sender, bool &truncated)
{
	if (_receiving_ended) {
		return 0;
	}

	char none; // Winsock refuses a null pointer also for 0 bytes
	char *const target = count ? static_cast<char *>(buffer) : &none;
	const Use use(*this);

	for (;;) {
		int length = sizeof(Address::bytes);
		const int result = recvfrom(_socket, target, static_cast<int>(count), receive_flags,
					    sender ? sender->get() : nullptr, sender ? &length : nullptr);
		const int error = result == SOCKET_ERROR ? WSAGetLastError() : 0;

		if (sender) {
			sender->length = is_stream() ? 0 : length;
		}

		switch (error) {
		case 0:
			_peer_ended = _peer_ended || (is_stream() && result == 0 && count);
			return result;

		case WSAEMSGSIZE: // the buffer is full, and the rest of the datagram is gone
			truncated = true;
			return static_cast<ssize_t>(count);

		case WSAECONNRESET:
			if (!is_stream()) {
				continue; // an earlier datagram found no receiver. POSIX does not report that here
			}

			return _reset_reported.exchange(true) ? 0 : fail(ECONNRESET);

		case WSAEWOULDBLOCK:
			return fail((receive_flags & MSG_OOB) ? EINVAL : EAGAIN); // recv() never waits for urgent data

		case WSAESHUTDOWN:
			return 0;

		case WSAECONNABORTED:
			return _reset_reported.exchange(true) ? 0 : fail(ECONNRESET);

		case WSAEINVAL: // the socket has no address yet, or MSG_OOB found nothing
			return fail((receive_flags & MSG_OOB) ? EINVAL : is_stream() ? ENOTCONN : EAGAIN);

		default:
			return fail_windows(error);
		}
	}
}

ssize_t InternetSocket::send(const void *buffer, size_t count, int send_flags, const sockaddr *receiver, unsigned int length)
{
	settle_connection();

	if (_sending_ended) {
		return fail(EPIPE);
	}

	if (is_stream() && _state != State::connected) {
		return fail(_state == State::connecting ? EAGAIN : ENOTCONN);
	}

	if (receiver && check_address(receiver, length) != 0) {
		return -1;
	}

	Address room;
	receiver = receiver ? destination(receiver, length, room) : nullptr;
	const Use use(*this);
	const char *const data = static_cast<const char *>(buffer);
	const int size = static_cast<int>(count);
	const int result = _is_stream_of_wine ? send_what_fits(_socket, data, size, send_flags)
			   : receiver ? sendto(_socket, data, size, send_flags, receiver, static_cast<int>(length))
			   : ::send(_socket, data, size, send_flags);
	const int error = result == SOCKET_ERROR ? WSAGetLastError() : 0;
	_send_failed = error == WSAEWOULDBLOCK;

	if (error == 0) {
		return result;
	}

	if (is_stream() && (error == WSAECONNRESET || error == WSAECONNABORTED)) {
		// Told once. After that, and after the end of the stream, the connection is only broken
		return fail(_reset_reported.exchange(true) || _peer_ended ? EPIPE : ECONNRESET);
	}

	return fail_windows(error);
}

int InternetSocket::shutdown(int how)
{
	settle_connection();

	if (is_stream() && _state != State::connected) {
		return fail(ENOTCONN);
	}

	const Use use(*this);

	// Winsock is not told about the end of receiving: it would reset the connection when the peer
	// sends more, while in POSIX the peer does not notice anything
	if (how != SHUT_RD && ::shutdown(_socket, SD_SEND) != 0) {
		return fail_winsock(); // the peer has reset the connection
	}

	_sending_ended = _sending_ended || how != SHUT_RD;
	_receiving_ended = _receiving_ended || how != SHUT_WR;
	return 0;
}

int InternetSocket::at_mark()
{
	const Use use(*this);
	u_long nothing_urgent = 1;
	return ioctlsocket(_socket, SIOCATMARK, &nothing_urgent) == 0 ? !nothing_urgent : fail_winsock();
}

int InternetSocket::get_option(int level, int name, void *value, unsigned int &length)
{
	int number = 0;

	if (level == SOL_SOCKET && name == SO_REUSEADDR) {
		number = _reuse_address;

	} else {
		const Use use(*this);
		int size = static_cast<int>(length);

		if (getsockopt(_socket, level, name, static_cast<char *>(value), &size) != 0) {
			return fail_winsock();
		}

		if (size != 1 || length < sizeof(number)) {
			length = size;
			return 0;
		}

		// Winsock returns some flags as one byte
		number = *static_cast<const unsigned char *>(value);
	}

	length = std::min<unsigned int>(length, sizeof(number));
	std::copy_n(reinterpret_cast<const char *>(&number), length, static_cast<char *>(value));
	return 0;
}

int InternetSocket::set_option(int level, int name, const void *value, unsigned int length)
{
	int number = 0;

	if (level == SOL_SOCKET && length < sizeof(number)) {
		return fail(EINVAL);
	}

	if (level == SOL_SOCKET && name == SO_REUSEADDR) {
		_reuse_address = *static_cast<const int *>(value) != 0; // bind() has the rest
		return 0;
	}

	if (length == 1) {
		// The multicast options of BSD are one byte, Winsock takes numbers
		number = *static_cast<const unsigned char *>(value);
		value = &number;
		length = sizeof(number);
	}

	const Use use(*this);
	return setsockopt(_socket, level, name, static_cast<const char *>(value), static_cast<int>(length)) == 0 ? 0 : fail_winsock();
}

/**
 * Only a time of 0 goes to Winsock, for a close() that resets the connection. With another time,
 * closesocket() waits until the peer has read everything, and resets the connection if that takes longer.
 * So data gets lost that is on its way. Without a time Windows sends it after closesocket() has returned.
 */
int InternetSocket::set_linger(int seconds)
{
	const Use use(*this);
	const ::linger value{static_cast<u_short>(seconds == 0), 0};
	return setsockopt(_socket, SOL_SOCKET, SO_LINGER, reinterpret_cast<const char *>(&value), sizeof(value)) == 0 ? 0 : fail_winsock();
}

int InternetSocket::available()
{
	const Use use(*this);
	u_long bytes = 0;
	return ioctlsocket(_socket, FIONREAD, &bytes) == 0 ? static_cast<int>(std::min<u_long>(bytes, INT_MAX)) : fail_winsock();
}

short InternetSocket::poll(short events)
{
	settle_connection();
	const State state = _state;
	short result = _error ? BROKEN : 0;

	if (state == State::connecting) {
		return 0;
	}

	if (is_stream() && state == State::idle) {
		return static_cast<short>(result | HUNG_UP | (events & (READABLE | WRITABLE)));
	}

	WSAPOLLFD entry{};
	{
		const Use use(*this);
		entry.fd = _socket;
		entry.events = POLLRDNORM | POLLRDBAND | POLLWRNORM;
		WSAPoll(&entry, 1, 0);
	}

	// The end of the stream is something that can be read, and an error can be read and written
	_peer_ended = _peer_ended || (entry.revents & POLLHUP);
	const bool reset = entry.revents & POLLERR;

	if ((entry.revents & (POLLRDNORM | POLLHUP)) || reset || _receiving_ended) {
		result |= READABLE;
	}

	if ((entry.revents & POLLWRNORM) || reset || _sending_ended) {
		result |= WRITABLE;
	}

	if (entry.revents & POLLRDBAND) {
		result |= URGENT;
	}

	// Windows calls a stream hung up when the peer has sent its last byte, POSIX when both directions are closed
	if (reset || ((_peer_ended || _receiving_ended) && _sending_ended)) {
		result |= HUNG_UP;
	}

	return static_cast<short>(reset ? result | BROKEN : result);
}

DWORD InternetSocket::watch(Waiter &waiter, short events)
{
	const State state = _state;
	DWORD look_again = INFINITE;
	long changes = FD_CLOSE;

	if (events & READABLE) {
		changes |= state == State::listening ? FD_ACCEPT : FD_READ;
	}

	if (events & URGENT) {
		changes |= FD_OOB;
	}

	if (state == State::connecting) {
		changes = FD_CONNECT;

	} else if (events & WRITABLE) {
		// Windows reports free room only after a send has failed. Before that, the room can end
		// without a failure, and an old report would set the event at once and for ever
		if (_send_failed) {
			changes |= FD_WRITE;

		} else {
			look_again = 5; // the last send that succeeded may have filled the last byte
		}
	}

	if (_peer_ended) {
		// Reported already, and would be again each time. What can still come is a reset
		changes &= ~FD_CLOSE;
		look_again = std::min<DWORD>(look_again, 100);
	}

	const Use use(*this);
	WSAEventSelect(_socket, waiter.event, changes);
	return look_again;
}

void InternetSocket::unwatch(Waiter &)
{
	const Use use(*this);
	WSAEventSelect(_socket, nullptr, 0);
}

void InternetSocket::close()
{
	const LockGuard guard(_lock);
	closesocket(_socket);
	_socket = INVALID_SOCKET;
}

static std::atomic<bool> winsock_runs{false};

void start_winsock()
{
	static SRWLOCK lock = SRWLOCK_INIT;

	if (winsock_runs) {
		return;
	}

	const LockGuard guard(lock);

	if (!winsock_runs) {
		WSADATA data;
		winsock_runs = WSAStartup(MAKEWORD(2, 2), &data) == 0;
	}
}

void stop_internet_sockets() { InternetSocket::stop_all(); }

Socket *create_internet_socket(int domain, int type, int protocol, int open_flags)
{
	start_winsock();
	const SOCKET handle = WSASocketW(domain, type, protocol, nullptr, 0, WSA_FLAG_OVERLAPPED | WSA_FLAG_NO_HANDLE_INHERIT);

	if (handle == INVALID_SOCKET) {
		fail_winsock();
		return nullptr;
	}

	if (domain == AF_INET6) {
		// In POSIX a socket of IPv6 also speaks IPv4 unless it is told not to
		const DWORD off = 0;
		setsockopt(handle, IPPROTO_IPV6, IPV6_V6ONLY, reinterpret_cast<const char *>(&off), sizeof(off));
	}

	if (type == SOCK_DGRAM) {
		// If a datagram found its port closed or its time to live over, the next receive call would fail
		for (DWORD request : {
			     static_cast<DWORD>(SIO_UDP_CONNRESET), static_cast<DWORD>(SIO_UDP_NETRESET)
		     }) {
			BOOL off = FALSE;
			DWORD size;
			WSAIoctl(handle, request, &off, sizeof(off), nullptr, 0, &size, nullptr, nullptr);
		}
	}

	if (protocol == 0) {
		protocol = type == SOCK_STREAM ? IPPROTO_TCP : type == SOCK_DGRAM ? IPPROTO_UDP : 0;
	}

	return new InternetSocket(handle, domain, type, protocol, open_flags);
}

} // namespace px4_posix
