/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file unix_socket.cpp
 *
 * AF_UNIX: the sockets through which the px4-MODULE clients reach a running px4.
 *
 * Winsock has this family too, but Wine does not, and a port of TCP is open to every program and user
 * on the computer. So the sockets are named pipes that only the user of the process can open.
 *
 * bind() creates an ordinary file with the name of the socket. Its content is a mark and a random
 * name, from which the names of the pipes are made:
 *
 *	<name>-to-server   from the client to the server
 *	<name>-to-client   from the server to the client
 *
 * With one pipe for each direction, shutdown() can close one and leave the other. A client opens them
 * in this order. The server offers one pair at a time, so a client that gets the first pipe also gets
 * the second one of the pair, and other clients try again until accept() has made the next pair.
 *
 * socketpair() uses the same pipes without a file. For datagrams they are pipes with messages. One
 * byte in front of each keeps an empty datagram apart from no datagram.
 */

#include "path.h"
#include "pipe_end.h"
#include "socket.h"

#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>

#include <stddef.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace px4_posix
{

namespace
{

constexpr char SOCKET_FILE_MARK[] = "!<socket of the POSIX layer of PX4>\n";
constexpr DWORD MARK_LENGTH = sizeof(SOCKET_FILE_MARK) - 1;

/** The pipes of a socket file. Empty if the file is something else. */
std::wstring read_socket_file(HANDLE file)
{
	char content[256];
	DWORD length = 0;
	OVERLAPPED start{};

	if (!ReadFile(file, content, sizeof(content), &length, &start) || length <= MARK_LENGTH
	    || !std::equal(SOCKET_FILE_MARK, SOCKET_FILE_MARK + MARK_LENGTH, content)) {
		return std::wstring();
	}

	return std::wstring(content + MARK_LENGTH, content + length);
}

} // namespace

bool is_socket_file(HANDLE file)
{
	const Handle reader = reopen(file, GENERIC_READ);
	return reader && !read_socket_file(reader.get()).empty();
}

class UnixSocket final : public Socket
{
public:
	UnixSocket(int socket_type, int open_flags) : Socket(AF_UNIX, socket_type, 0, open_flags) {}

	/** Connects two new sockets with each other. */
	static bool connect_pair(UnixSocket &first, UnixSocket &second);

	int bind(const sockaddr *address, unsigned int length) override;
	int listen(int backlog) override;
	Socket *accept(Address &peer) override;
	int connect(const sockaddr *address, unsigned int length) override;
	int take_error() override { return _error.exchange(0); }

	int own_address(Address &address) override;
	int peer_address(Address &address) override;

	ssize_t receive(void *buffer, size_t count, int receive_flags, Address *sender, bool &truncated) override;
	ssize_t send(const void *buffer, size_t count, int send_flags, const sockaddr *receiver, unsigned int length) override;
	int shutdown(int how) override;
	int at_mark() override { return 0; }
	int available() override { return _reader.available(); }

	int get_option(int level, int name, void *value, unsigned int &length) override;
	int set_option(int level, int name, const void *value, unsigned int length) override;
	int set_linger(int) override { return 0; } // what is written stays in the pipe after close()

	short poll(short events) override;
	DWORD watch(Waiter &waiter, short events) override;
	void unwatch(Waiter &waiter) override;

	void close() override;
	HANDLE handle() const override { return nullptr; }

private:
	enum class State : unsigned char { idle, connecting, connected, listening };

	bool is_datagram() const { return type == SOCK_DGRAM; }
	bool offer_pipes(bool is_first);
	bool has_client();
	int open_pipes();

	std::atomic<State> _state{State::idle};
	std::atomic<int> _error{0};
	std::atomic<bool> _receiving_ended{false};
	std::atomic<bool> _sending_ended{false};

	PipeReader _reader; ///< of a listening socket: the pipes that wait for a client
	PipeWriter _writer;

	SRWLOCK _connection_lock = SRWLOCK_INIT; ///< for changes of the members below and of the pipes
	std::wstring _pipes;        ///< names of the pipes that bind() has chosen
	std::wstring _server_pipes; ///< names of the pipes of the server that connect() has found
	sockaddr_un _own{AF_UNIX, {}};
	sockaddr_un _peer{AF_UNIX, {}};
};

namespace
{

/** Copies the path of an address, which need not end with a null byte. False with errno. */
bool copy_path(const sockaddr *address, unsigned int length, sockaddr_un &target)
{
	constexpr unsigned int PATH_START = offsetof(sockaddr_un, sun_path);

	if (length >= sizeof(address->sa_family) && address->sa_family != AF_UNIX) {
		errno = EAFNOSUPPORT;
		return false;
	}

	if (length <= PATH_START || length > sizeof(sockaddr_un) || !reinterpret_cast<const sockaddr_un *>(address)->sun_path[0]) {
		errno = EINVAL;
		return false;
	}

	target = sockaddr_un{AF_UNIX, {}};
	std::copy_n(reinterpret_cast<const sockaddr_un *>(address)->sun_path, length - PATH_START, target.sun_path);

	if (target.sun_path[sizeof(target.sun_path) - 1]) {
		errno = ENAMETOOLONG;
		return false;
	}

	return true;
}

void copy_name(const sockaddr_un &name, Address &address)
{
	std::copy_n(reinterpret_cast<const unsigned char *>(&name), sizeof(name), address.bytes);

	// An address without a path is that of a socket without a name
	const size_t path_length = std::char_traits<char>::length(name.sun_path);
	address.length = static_cast<unsigned int>(offsetof(sockaddr_un, sun_path) + (path_length ? path_length + 1 : 0));
}

} // namespace

bool UnixSocket::connect_pair(UnixSocket &first, UnixSocket &second)
{
	if (!create_pipe(first._reader, second._writer, first.is_datagram())
	    || !create_pipe(second._reader, first._writer, first.is_datagram())) {
		return false; // Windows has no handles left
	}

	first._state = State::connected;
	second._state = State::connected;
	return true;
}

int UnixSocket::bind(const sockaddr *address, unsigned int length)
{
	const LockGuard guard(_connection_lock);
	sockaddr_un name;
	Path path;

	if (!copy_path(address, length, name)) {
		return -1;
	}

	if (_state != State::idle || !_pipes.empty()) {
		return fail(EINVAL);
	}

	if (!translate(AT_FDCWD, name.sun_path, path, Purpose::create)) {
		return -1;
	}

	const Handle file(CreateFileW(path.name.c_str(), GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr, CREATE_NEW,
				      FILE_ATTRIBUTE_SYSTEM, nullptr));

	if (!file) {
		const DWORD error = GetLastError();
		return error == ERROR_FILE_EXISTS || error == ERROR_ALREADY_EXISTS ? fail(EADDRINUSE) : fail_path(path.name, error);
	}

	const std::wstring pipes = random_pipe_name();
	const std::string content = SOCKET_FILE_MARK + std::string(pipes.begin(), pipes.end());
	DWORD written;

	if (!WriteFile(file.get(), content.data(), static_cast<DWORD>(content.size()), &written, nullptr)) {
		return fail_windows(); // the disk is full
	}

	_pipes = pipes;
	_own = name;
	return 0;
}

/** Creates the pipes for the next client. The first pipe that a client opens comes last. */
bool UnixSocket::offer_pipes(bool is_first)
{
	const HANDLE writer = create_pipe_server((_pipes + L"-to-client").c_str(), false, false, is_first);

	if (writer == INVALID_HANDLE_VALUE) { // Windows has no handles left
		fail_windows();
		return false;
	}

	const HANDLE reader = create_pipe_server((_pipes + L"-to-server").c_str(), true, false, is_first);

	if (reader == INVALID_HANDLE_VALUE) {
		fail_windows();
		CloseHandle(writer);
		return false;
	}

	_writer.open(writer);
	_reader.open(reader);
	return true;
}

int UnixSocket::listen(int)
{
	const LockGuard guard(_connection_lock);

	if (_state == State::listening) {
		return 0;
	}

	if (_state != State::idle) {
		return fail(EINVAL);
	}

	if (_pipes.empty()) {
		return fail(EDESTADDRREQ);
	}

	if (!offer_pipes(true)) {
		return -1; // Windows has no handles left
	}

	_state = State::listening;
	return 0;
}

/** True if a client has opened both pipes. */
bool UnixSocket::has_client()
{
	const PipeState reader = _reader.state();

	if (reader.is_listening) {
		return false;
	}

	if (!_writer.state().is_listening) {
		return true;
	}

	if (!reader.is_connected) {
		// The client ended after the first of the two pipes. No other client may get the second one
		_writer.close();
		offer_pipes(false);
	}

	return false;
}

Socket *UnixSocket::accept(Address &peer)
{
	const LockGuard guard(_connection_lock);

	if (_state != State::listening) {
		errno = EINVAL;
		return nullptr;
	}

	if (!has_client()) {
		errno = EAGAIN;
		return nullptr;
	}

	std::unique_ptr<UnixSocket, void (*)(Object *)> socket(new UnixSocket(type, 0), discard);
	socket->_reader.open(_reader.take());
	socket->_writer.open(_writer.take());
	socket->_own = _own;
	socket->_state = State::connected;

	if (!offer_pipes(false)) { // Windows has no handles left. The client stays for the next call
		_reader.open(socket->_reader.take());
		_writer.open(socket->_writer.take());
		return nullptr;
	}

	copy_name(socket->_peer, peer);
	return socket.release();
}

int UnixSocket::connect(const sockaddr *address, unsigned int length)
{
	const LockGuard guard(_connection_lock);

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

	Path path;

	if (!copy_path(address, length, _peer) || !translate(AT_FDCWD, _peer.sun_path, path)) {
		return -1;
	}

	const Handle file = open_existing(path.name, GENERIC_READ);

	if (!file) {
		return fail_path(path);
	}

	_server_pipes = read_socket_file(file.get());
	return _server_pipes.empty() ? fail(ECONNREFUSED) : open_pipes();
}

/** Connects to the server, or fails with EINPROGRESS while other clients are first. */
int UnixSocket::open_pipes()
{
	const HANDLE writer = open_pipe((_server_pipes + L"-to-server").c_str(), false, false);
	const DWORD writer_error = GetLastError();
	const HANDLE reader = writer == INVALID_HANDLE_VALUE ? writer : open_pipe((_server_pipes + L"-to-client").c_str(), true, false);
	const DWORD error = writer == INVALID_HANDLE_VALUE ? writer_error : GetLastError();

	if (reader != INVALID_HANDLE_VALUE) {
		_writer.open(writer);
		_reader.open(reader);
		_state = State::connected;
		return 0;
	}

	if (writer != INVALID_HANDLE_VALUE) {
		CloseHandle(writer); // the server has ended between the two pipes
	}

	if (error == ERROR_PIPE_BUSY) {
		_state = State::connecting;
		return fail(EINPROGRESS);
	}

	_state = State::idle;
	return error == ERROR_FILE_NOT_FOUND ? fail(ECONNREFUSED) : fail_windows(error);
}

int UnixSocket::own_address(Address &address)
{
	const LockGuard guard(_connection_lock);
	copy_name(_own, address);
	return 0;
}

int UnixSocket::peer_address(Address &address)
{
	const LockGuard guard(_connection_lock);

	if (_state != State::connected) {
		return fail(ENOTCONN);
	}

	copy_name(_peer, address);
	return 0;
}

ssize_t UnixSocket::receive(void *buffer, size_t count, int receive_flags, Address *sender, bool &truncated)
{
	if (receive_flags & MSG_OOB) {
		return fail(EOPNOTSUPP);
	}

	if (_state != State::connected) {
		return fail(ENOTCONN);
	}

	if (sender) {
		sender->length = 0;
	}

	if (_receiving_ended) {
		return 0;
	}

	if (!is_datagram()) {
		return _reader.read(buffer, count, receive_flags & MSG_PEEK, truncated);
	}

	std::vector<char> message(std::min<size_t>(count, PIPE_SIZE) + 1); // no message is longer
	const ssize_t length = _reader.read(message.data(), message.size(), receive_flags & MSG_PEEK, truncated);

	if (length <= 0) {
		return length;
	}

	std::copy_n(message.data() + 1, length - 1, static_cast<char *>(buffer));
	return length - 1;
}

ssize_t UnixSocket::send(const void *buffer, size_t count, int send_flags, const sockaddr *receiver, unsigned int)
{
	if (send_flags & MSG_OOB) {
		return fail(EOPNOTSUPP);
	}

	if (_state != State::connected) {
		return fail(ENOTCONN);
	}

	if (receiver) {
		return fail(EISCONN);
	}

	if (_sending_ended) {
		return fail(EPIPE);
	}

	if (!is_datagram()) {
		return count ? _writer.write(buffer, count, false) : 0;
	}

	if (count >= PIPE_SIZE) {
		return fail(EMSGSIZE);
	}

	std::vector<char> message(count + 1);
	std::copy_n(static_cast<const char *>(buffer), count, message.data() + 1);
	return _writer.write(message.data(), message.size(), true) < 0 ? -1 : static_cast<ssize_t>(count);
}

int UnixSocket::shutdown(int how)
{
	if (_state != State::connected) {
		return fail(ENOTCONN);
	}

	// What is already in a pipe can still be read by the other side
	if (how != SHUT_RD) {
		_sending_ended = true;
		_writer.close();
	}

	if (how != SHUT_WR) {
		_receiving_ended = true;
		_reader.close();
	}

	return 0;
}

int UnixSocket::get_option(int level, int name, void *value, unsigned int &length)
{
	int result;

	if (level == SOL_SOCKET && name == SO_ACCEPTCONN) {
		result = _state == State::listening;

	} else if (level == SOL_SOCKET && (name == SO_SNDBUF || name == SO_RCVBUF)) {
		result = PIPE_SIZE;

	} else {
		return fail(ENOPROTOOPT);
	}

	length = std::min<unsigned int>(length, sizeof(result));
	std::copy_n(reinterpret_cast<const char *>(&result), length, static_cast<char *>(value));
	return 0;
}

int UnixSocket::set_option(int level, int name, const void *, unsigned int length)
{
	if (level == SOL_SOCKET && (name == SO_SNDBUF || name == SO_RCVBUF)) {
		// Everywhere the size is a wish, and getsockopt() tells what it is. Here it is always that of the pipe
		return length < sizeof(int) ? fail(EINVAL) : 0;
	}

	return fail(ENOPROTOOPT);
}

short UnixSocket::poll(short events)
{
	if (_state == State::connecting) {
		const LockGuard guard(_connection_lock);

		if (_state == State::connecting && open_pipes() != 0 && errno != EINPROGRESS) {
			_error = errno;
		}
	}

	switch (_state) {
	case State::connecting:
		return 0;

	case State::listening: {
			const LockGuard guard(_connection_lock);
			return has_client() ? READABLE : 0;
		}

	case State::connected:
		break;

	default:
		return static_cast<short>(HUNG_UP | (_error ? BROKEN : 0) | (events & (READABLE | WRITABLE)));
	}

	const short reader = _receiving_ended ? READABLE | HUNG_UP : _reader.poll();
	const short writer = _sending_ended ? WRITABLE | BROKEN : _writer.poll();
	const bool hung_up = (reader & HUNG_UP) && (writer & BROKEN);
	return static_cast<short>((reader & READABLE) | (writer & WRITABLE) | (hung_up ? HUNG_UP : 0));
}

DWORD UnixSocket::watch(Waiter &waiter, short events)
{
	waiter.operation = OVERLAPPED{};

	if (_state == State::connecting) {
		return 2;
	}

	if (_state == State::listening) {
		if (!_reader.state().is_listening) {
			return 1; // a client is between the two pipes
		}

		_reader.watch_for_client(waiter);
		return INFINITE;
	}

	DWORD look_again = (events & WRITABLE) ? 1 : INFINITE; // Windows does not report room in a pipe

	if (_receiving_ended || _reader.poll()) {
		// The event would be set at once and for ever, so the end of the other direction has to be looked for
		return std::min<DWORD>(look_again, 10);
	}

	_reader.watch(waiter);
	return look_again;
}

void UnixSocket::unwatch(Waiter &waiter)
{
	_reader.unwatch(waiter);
}

void UnixSocket::close()
{
	_writer.close();
	_reader.close();
}

Socket *create_unix_socket(int type, int open_flags)
{
	if (type != SOCK_STREAM) {
		errno = EPROTOTYPE;
		return nullptr;
	}

	return new UnixSocket(type, open_flags);
}

bool create_unix_socket_pair(int type, int open_flags, Socket *sockets[2])
{
	if (type != SOCK_STREAM && type != SOCK_DGRAM) {
		errno = EPROTOTYPE;
		return false;
	}

	using Owner = std::unique_ptr<UnixSocket, void (*)(Object *)>;
	Owner first(new UnixSocket(type, open_flags), discard);
	Owner second(new UnixSocket(type, open_flags), discard);

	if (!UnixSocket::connect_pair(*first, *second)) {
		return false; // Windows has no handles left
	}

	sockets[0] = first.release();
	sockets[1] = second.release();
	return true;
}

} // namespace px4_posix
