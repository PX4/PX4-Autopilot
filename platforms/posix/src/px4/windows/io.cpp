/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file io.cpp
 *
 * POSIX file, terminal and socket functions on Win32.
 *
 * Descriptors are either C runtime descriptors (files, pipes, the console,
 * COM ports) or Winsock sockets: poll(), fcntl() and ioctl() accept both and
 * tell them apart with getsockopt(SO_TYPE).
 */

#include "px4_windows_internal.h"

#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <libgen.h>
#include <locale.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <termios.h>
#include <unistd.h>

#include <io.h>

#include <px4_windows/px4_windows.h>

#include <winioctl.h>

#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <string>
#include <vector>

namespace
{

HANDLE os_handle(int fd)
{
	return reinterpret_cast<HANDLE>(_get_osfhandle(fd));
}

std::wstring widen(const char *text, UINT code_page = CP_UTF8)
{
	const int length = MultiByteToWideChar(code_page, 0, text, -1, nullptr, 0);

	if (length <= 0) {
		return std::wstring();
	}

	std::wstring wide(static_cast<size_t>(length - 1), L'\0');
	MultiByteToWideChar(code_page, 0, text, -1, &wide[0], length);
	return wide;
}

// The code page in which the C runtime reads file names: UTF-8 with a UTF-8
// locale, else the ANSI (or OEM) code page.
UINT crt_file_name_code_page()
{
	if (___lc_codepage_func() == CP_UTF8) {
		return CP_UTF8;
	}

	return AreFileApisANSI() ? CP_ACP : CP_OEMCP;
}

void narrow(const wchar_t *wide, char *out, size_t out_size)
{
	if (WideCharToMultiByte(CP_UTF8, 0, wide, -1, out, static_cast<int>(out_size), nullptr, nullptr) <= 0) {
		out[0] = '\0';
	}
}

int set_errno_from_win32(DWORD error)
{
	switch (error) {
	case ERROR_FILE_NOT_FOUND:
	case ERROR_PATH_NOT_FOUND:
	case ERROR_INVALID_NAME:
	case ERROR_INVALID_DRIVE:
	case ERROR_BAD_NETPATH:
	case ERROR_BAD_NET_NAME:
		errno = ENOENT;
		break;

	case ERROR_ACCESS_DENIED:
	case ERROR_PRIVILEGE_NOT_HELD:
		errno = EACCES;
		break;

	case ERROR_ALREADY_EXISTS:
	case ERROR_FILE_EXISTS:
		errno = EEXIST;
		break;

	case ERROR_LOCK_VIOLATION:
	case ERROR_IO_PENDING:
		errno = EWOULDBLOCK;
		break;

	case ERROR_SHARING_VIOLATION:
		// Another program has the file open without sharing that access (the
		// layer's open() shares all of it). POSIX allows EBUSY for a file
		// that is in use, for example in rename() and unlink().
		errno = EBUSY;
		break;

	case ERROR_TOO_MANY_OPEN_FILES:
		errno = EMFILE;
		break;

	case ERROR_DISK_FULL:
	case ERROR_HANDLE_DISK_FULL:
		errno = ENOSPC;
		break;

	case ERROR_FILENAME_EXCED_RANGE:
		errno = ENAMETOOLONG;
		break;

	case ERROR_INVALID_PARAMETER:
		errno = EINVAL;
		break;

	case ERROR_NOT_ENOUGH_MEMORY:
	case ERROR_OUTOFMEMORY:
		errno = ENOMEM;
		break;

	case ERROR_WRITE_PROTECT:
		errno = EROFS;
		break;

	case ERROR_INVALID_HANDLE:
		errno = EBADF;
		break;

	case ERROR_NOT_SUPPORTED:
		errno = ENOTSUP;
		break;

	case ERROR_DIR_NOT_EMPTY:
		errno = ENOTEMPTY;
		break;

	case ERROR_NOT_SAME_DEVICE:
		errno = EXDEV;
		break;

	default:
		errno = EIO;
		break;
	}

	return -1;
}

bool is_console_input(HANDLE handle)
{
	DWORD events;
	return GetNumberOfConsoleInputEvents(handle, &events) != 0;
}

/** Characters waiting in a console input buffer. Other events are dropped, so they do not keep it signaled. */
DWORD console_input_available(HANDLE handle)
{
	INPUT_RECORD records[64];
	DWORD count = 0;

	if (!PeekConsoleInputW(handle, records, 64, &count)) {
		return 0;
	}

	DWORD characters = 0;
	DWORD leading_others = 0;
	bool seen_character = false;

	for (DWORD i = 0; i < count; i++) {
		const bool character = records[i].EventType == KEY_EVENT && records[i].Event.KeyEvent.bKeyDown
				       && records[i].Event.KeyEvent.uChar.UnicodeChar != 0;

		if (character) {
			characters++;
			seen_character = true;

		} else if (!seen_character) {
			leading_others++;
		}
	}

	if (leading_others > 0) {
		DWORD read;
		ReadConsoleInputW(handle, records, leading_others, &read);
	}

	return characters;
}

/** Bytes that can be read from a C runtime descriptor without blocking, or -1 when that is unknown. */
long long readable_bytes(HANDLE handle, bool *hangup)
{
	*hangup = false;

	switch (GetFileType(handle)) {
	case FILE_TYPE_PIPE: {
			DWORD available = 0;

			if (!PeekNamedPipe(handle, nullptr, 0, nullptr, &available, nullptr)) {
				*hangup = true;
				return 0;
			}

			return available;
		}

	case FILE_TYPE_CHAR: {
			if (is_console_input(handle)) {
				return console_input_available(handle);
			}

			COMSTAT status;
			DWORD errors;

			if (ClearCommError(handle, &errors, &status)) {
				return status.cbInQue;
			}

			return -1; // NUL and other devices never block
		}

	case FILE_TYPE_DISK: {
			LARGE_INTEGER size, position, zero;
			zero.QuadPart = 0;

			if (GetFileSizeEx(handle, &size) && SetFilePointerEx(handle, zero, &position, FILE_CURRENT)) {
				return size.QuadPart > position.QuadPart ? size.QuadPart - position.QuadPart : 0;
			}

			return -1;
		}

	default:
		return -1;
	}
}

int set_pipe_nonblocking(HANDLE handle, bool nonblocking)
{
	DWORD mode = nonblocking ? PIPE_NOWAIT : PIPE_WAIT;
	return SetNamedPipeHandleState(handle, &mode, nullptr, nullptr) ? 0 : set_errno_from_win32(GetLastError());
}

int set_nonblocking(int fd, bool nonblocking)
{
	if (px4_windows::is_socket(fd)) {
		u_long value = nonblocking ? 1 : 0;

		if (ioctlsocket(static_cast<SOCKET>(fd), FIONBIO, &value) != 0) {
			px4_windows_socket_errno();
			return -1;
		}

		return 0;
	}

	HANDLE handle = os_handle(fd);

	if (handle == INVALID_HANDLE_VALUE) {
		errno = EBADF;
		return -1;
	}

	if (GetFileType(handle) == FILE_TYPE_PIPE) {
		return set_pipe_nonblocking(handle, nonblocking);
	}

	return 0;
}

int lock_range(HANDLE handle, int type, bool wait, const struct flock *lock)
{
	// POSIX: l_start is relative to l_whence, and a negative l_len covers the bytes before it
	long long start = lock->l_start;
	long long length = lock->l_len;

	if (lock->l_whence == SEEK_CUR || lock->l_whence == SEEK_END) {
		LARGE_INTEGER base{}, zero{};
		const BOOL ok = (lock->l_whence == SEEK_CUR) ? SetFilePointerEx(handle, zero, &base, FILE_CURRENT) :
				GetFileSizeEx(handle, &base);

		if (!ok) {
			return set_errno_from_win32(GetLastError());
		}

		start += base.QuadPart;
	}

	if (length < 0) {
		start += length;
		length = -length;
	}

	if (start < 0) {
		errno = EINVAL;
		return -1;
	}

	OVERLAPPED overlapped{};
	overlapped.Offset = static_cast<DWORD>(start);
	overlapped.OffsetHigh = static_cast<DWORD>(start >> 32);
	// l_len 0 reaches to the end of the file, however far it grows
	const DWORD length_low = length > 0 ? static_cast<DWORD>(length) : MAXDWORD;
	const DWORD length_high = length > 0 ? static_cast<DWORD>(length >> 32) : MAXDWORD;

	if (type == F_UNLCK) {
		// POSIX: unlocking a range that holds no lock is not an error
		if (!UnlockFileEx(handle, 0, length_low, length_high, &overlapped) && GetLastError() != ERROR_NOT_LOCKED) {
			return set_errno_from_win32(GetLastError());
		}

		return 0;
	}

	DWORD flags = (type == F_WRLCK) ? LOCKFILE_EXCLUSIVE_LOCK : 0;

	if (!wait) {
		flags |= LOCKFILE_FAIL_IMMEDIATELY;
	}

	if (!LockFileEx(handle, flags, 0, length_low, length_high, &overlapped)) {
		set_errno_from_win32(GetLastError());

		if (errno == EWOULDBLOCK) {
			errno = EAGAIN;
		}

		return -1;
	}

	return 0;
}

} // namespace

namespace px4_windows
{

bool is_socket(int fd)
{
	if (fd < 0) {
		return false;
	}

	int type = 0;
	int length = sizeof(type);
	const int saved_error = WSAGetLastError();
	const bool socket = getsockopt(static_cast<SOCKET>(fd), SOL_SOCKET, SO_TYPE, reinterpret_cast<char *>(&type),
				       &length) == 0;
	WSASetLastError(saved_error);
	return socket;
}

int errno_from_wsa(int wsa_error)
{
	switch (wsa_error) {
	case 0: return 0;

	case WSAEINTR: return EINTR;

	case WSAEBADF: return EBADF;

	case WSAEACCES: return EACCES;

	case WSAEFAULT: return EFAULT;

	case WSAEINVAL: return EINVAL;

	case WSAEMFILE: return EMFILE;

	case WSAEWOULDBLOCK: return EAGAIN;

	case WSAEINPROGRESS: return EINPROGRESS;

	case WSAEALREADY: return EALREADY;

	case WSAENOTSOCK: return ENOTSOCK;

	case WSAEDESTADDRREQ: return EDESTADDRREQ;

	case WSAEMSGSIZE: return EMSGSIZE;

	case WSAEPROTOTYPE: return EPROTOTYPE;

	case WSAENOPROTOOPT: return ENOPROTOOPT;

	case WSAEPROTONOSUPPORT: return EPROTONOSUPPORT;

	case WSAEOPNOTSUPP: return EOPNOTSUPP;

	case WSAEAFNOSUPPORT: return EAFNOSUPPORT;

	case WSAEADDRINUSE: return EADDRINUSE;

	case WSAEADDRNOTAVAIL: return EADDRNOTAVAIL;

	case WSAENETDOWN: return ENETDOWN;

	case WSAENETUNREACH: return ENETUNREACH;

	case WSAENETRESET: return ENETRESET;

	case WSAECONNABORTED: return ECONNABORTED;

	case WSAECONNRESET: return ECONNRESET;

	case WSAENOBUFS: return ENOBUFS;

	case WSAEISCONN: return EISCONN;

	case WSAENOTCONN: return ENOTCONN;

	case WSAETIMEDOUT: return ETIMEDOUT;

	case WSAECONNREFUSED: return ECONNREFUSED;

	case WSAEHOSTUNREACH: return EHOSTUNREACH;

	default: return EIO;
	}
}

} // namespace px4_windows

// sockets

int px4_windows_socket_errno(void)
{
	errno = px4_windows::errno_from_wsa(WSAGetLastError());
	return errno;
}

int px4_windows_set_socket_timeout(SOCKET s, int optname, const struct timeval *tv)
{
	// Winsock takes the timeout in milliseconds as a DWORD, where 0 means none: round up,
	// so that a timeout below a millisecond still times out (POSIX: only {0, 0} means none)
	const long long total_ms = static_cast<long long>(tv->tv_sec) * 1000 + (static_cast<long long>(tv->tv_usec) + 999) / 1000;
	const DWORD ms = total_ms <= 0 ? 0 : (total_ms >= MAXDWORD ? MAXDWORD - 1 : static_cast<DWORD>(total_ms));

	if (setsockopt(s, SOL_SOCKET, optname, reinterpret_cast<const char *>(&ms), sizeof(ms)) != 0) {
		px4_windows_socket_errno();
		return -1;
	}

	return 0;
}

int px4_windows_setsockopt(SOCKET s, int level, int optname, const void *optval, socklen_t optlen)
{
	if (level == SOL_SOCKET && (optname == SO_SNDTIMEO || optname == SO_RCVTIMEO)
	    && optval != nullptr && optlen == static_cast<socklen_t>(sizeof(struct timeval))) {
		return px4_windows_set_socket_timeout(s, optname, static_cast<const struct timeval *>(optval));
	}

	if (::setsockopt(s, level, optname, static_cast<const char *>(optval), optlen) != 0) {
		px4_windows_socket_errno();
		return -1;
	}

	return 0;
}

int inet_aton(const char *cp, struct in_addr *inp)
{
	return inet_pton(AF_INET, cp, inp) == 1 ? 1 : 0;
}

// poll

int poll(struct pollfd *fds, nfds_t nfds, int timeout)
{
	bool sockets_only = true;
	bool any_socket = false;

	for (nfds_t i = 0; i < nfds; i++) {
		const int fd = static_cast<int>(fds[i].fd);

		if (fd < 0) {
			continue;
		}

		if (px4_windows::is_socket(fd)) {
			any_socket = true;

		} else {
			sockets_only = false;
		}
	}

	if (sockets_only && any_socket) {
		// POSIX: poll() leaves events alone and ignores a negative fd (revents 0), while
		// WSAPoll() rejects flags other than POLLIN and POLLOUT and reports POLLNVAL for
		// INVALID_SOCKET: poll a copy of the valid entries
		std::vector<WSAPOLLFD> sockets;
		sockets.reserve(nfds);

		for (nfds_t i = 0; i < nfds; i++) {
			fds[i].revents = 0;

			if (static_cast<int>(fds[i].fd) >= 0) {
				sockets.push_back(WSAPOLLFD{fds[i].fd, static_cast<SHORT>(fds[i].events & (POLLIN | POLLOUT)), 0});
			}
		}

		const int result = WSAPoll(sockets.data(), static_cast<ULONG>(sockets.size()), timeout);

		if (result == SOCKET_ERROR) {
			px4_windows_socket_errno();
			return -1;
		}

		for (nfds_t i = 0, j = 0; i < nfds; i++) {
			if (static_cast<int>(fds[i].fd) >= 0) {
				fds[i].revents = sockets[j++].revents;
			}
		}

		return result;
	}

	const long long deadline = timeout < 0 ? -1 : px4_windows::clock_ns(CLOCK_MONOTONIC) + timeout * 1000000LL;

	for (;;) {
		int ready = 0;

		for (nfds_t i = 0; i < nfds; i++) {
			struct pollfd &entry = fds[i];
			const int fd = static_cast<int>(entry.fd);
			entry.revents = 0;

			if (fd < 0) {
				continue;
			}

			if (px4_windows::is_socket(fd)) {
				WSAPOLLFD single{entry.fd, static_cast<SHORT>(entry.events & (POLLIN | POLLOUT)), 0};

				if (WSAPoll(&single, 1, 0) > 0) {
					entry.revents = single.revents;
				}

			} else {
				HANDLE handle = os_handle(fd);

				if (handle == INVALID_HANDLE_VALUE) {
					entry.revents = POLLNVAL;

				} else {
					bool hangup = false;
					const long long available = readable_bytes(handle, &hangup);

					// POSIX: a regular file always polls readable, also at its end
					if ((entry.events & POLLIN) && (available != 0 || GetFileType(handle) == FILE_TYPE_DISK)) {
						entry.revents |= POLLIN;
					}

					if (hangup) {
						entry.revents |= POLLHUP;
					}

					if ((entry.events & POLLOUT) && !is_console_input(handle)) {
						entry.revents |= POLLOUT;
					}
				}
			}

			if (entry.revents) {
				ready++;
			}
		}

		if (ready > 0 || timeout == 0) {
			return ready;
		}

		if (deadline >= 0 && px4_windows::clock_ns(CLOCK_MONOTONIC) >= deadline) {
			return 0;
		}

		Sleep(1);
	}
}

// fcntl, ioctl, flock

int fcntl(int fd, int cmd, ...)
{
	va_list args;
	va_start(args, cmd);
	int result = 0;

	switch (cmd) {
	case F_GETFL: {
			result = O_RDWR;

			// report the O_NONBLOCK that F_SETFL put on a pipe (Winsock cannot tell it for a socket)
			HANDLE handle = px4_windows::is_socket(fd) ? INVALID_HANDLE_VALUE : os_handle(fd);
			DWORD state = 0;

			if (handle != INVALID_HANDLE_VALUE && GetFileType(handle) == FILE_TYPE_PIPE
			    && GetNamedPipeHandleState(handle, &state, nullptr, nullptr, nullptr, nullptr, 0) && (state & PIPE_NOWAIT)) {
				result |= O_NONBLOCK;
			}

			break;
		}

	case F_SETFL:
		result = set_nonblocking(fd, (va_arg(args, int) & O_NONBLOCK) != 0);
		break;

	case F_GETFD:
		result = 0;
		break;

	case F_SETFD: {
			const int flags = va_arg(args, int);

			if (!px4_windows::is_socket(fd)) {
				HANDLE handle = os_handle(fd);

				if (handle != INVALID_HANDLE_VALUE) {
					SetHandleInformation(handle, HANDLE_FLAG_INHERIT, (flags & FD_CLOEXEC) ? 0 : HANDLE_FLAG_INHERIT);
				}
			}

			result = 0;
			break;
		}

	case F_DUPFD:
		result = _dup(fd);
		break;

	case F_GETLK:
	case F_SETLK:
	case F_SETLKW: {
			struct flock *lock = va_arg(args, struct flock *);
			HANDLE handle = os_handle(fd);

			if (handle == INVALID_HANDLE_VALUE || lock == nullptr) {
				errno = EBADF;
				result = -1;

			} else if (cmd == F_GETLK) {
				// test by taking the lock and releasing it again
				if (lock_range(handle, lock->l_type, false, lock) == 0) {
					struct flock unlock = *lock;
					lock_range(handle, F_UNLCK, false, &unlock);
					lock->l_type = F_UNLCK;

				} else {
					lock->l_type = F_WRLCK;
					lock->l_pid = 0;
				}

			} else {
				result = lock_range(handle, lock->l_type, cmd == F_SETLKW, lock);
			}

			break;
		}

	default:
		errno = EINVAL;
		result = -1;
		break;
	}

	va_end(args);
	return result;
}

int ioctl(int fd, unsigned long request, ...)
{
	// PX4 passes pointers as unsigned long (32 bits on Windows): px4.exe is
	// linked without /LARGEADDRESSAWARE, so they fit and the high half of
	// the variadic slot is not part of the value.
	va_list args;
	va_start(args, request);
	void *argument = reinterpret_cast<void *>(va_arg(args, uintptr_t) & 0xffffffffu);
	va_end(args);

	if (request == static_cast<unsigned long>(FIONBIO)) {
		return set_nonblocking(fd, argument && *static_cast<int *>(argument) != 0);
	}

	if (request == static_cast<unsigned long>(FIONREAD)) {
		if (argument == nullptr) {
			errno = EFAULT;
			return -1;
		}

		if (px4_windows::is_socket(fd)) {
			u_long available = 0;

			if (ioctlsocket(static_cast<SOCKET>(fd), FIONREAD, &available) != 0) {
				px4_windows_socket_errno();
				return -1;
			}

			*static_cast<int *>(argument) = static_cast<int>(available);
			return 0;
		}

		HANDLE handle = os_handle(fd);

		if (handle == INVALID_HANDLE_VALUE) {
			errno = EBADF;
			return -1;
		}

		bool hangup = false;
		const long long available = readable_bytes(handle, &hangup);
		*static_cast<int *>(argument) = available > 0 ? static_cast<int>(available) : 0;
		return 0;
	}

	if (request == TIOCGWINSZ) {
		CONSOLE_SCREEN_BUFFER_INFO info;
		struct winsize *size = static_cast<struct winsize *>(argument);

		if (size == nullptr || !GetConsoleScreenBufferInfo(os_handle(fd), &info)) {
			errno = ENOTTY;
			return -1;
		}

		size->ws_col = static_cast<unsigned short>(info.srWindow.Right - info.srWindow.Left + 1);
		size->ws_row = static_cast<unsigned short>(info.srWindow.Bottom - info.srWindow.Top + 1);
		size->ws_xpixel = 0;
		size->ws_ypixel = 0;
		return 0;
	}

	errno = ENOTTY;
	return -1;
}

int flock(int fd, int operation)
{
	HANDLE handle = os_handle(fd);

	if (handle == INVALID_HANDLE_VALUE) {
		errno = EBADF;
		return -1;
	}

	// A flock() lock belongs to the open file: flock() again converts it, and LOCK_UN
	// without a lock succeeds. LockFileEx() locks stack per handle instead, so drop the
	// lock of this handle first (ERROR_NOT_LOCKED is fine). Like on Linux, a conversion
	// is not atomic.
	OVERLAPPED overlapped{};
	UnlockFileEx(handle, 0, MAXDWORD, MAXDWORD, &overlapped);

	if (operation & LOCK_UN) {
		return 0;
	}

	DWORD flags = (operation & LOCK_EX) ? LOCKFILE_EXCLUSIVE_LOCK : 0;

	if (operation & LOCK_NB) {
		flags |= LOCKFILE_FAIL_IMMEDIATELY;
	}

	return LockFileEx(handle, flags, 0, MAXDWORD, MAXDWORD, &overlapped) ? 0 : set_errno_from_win32(GetLastError());
}

// files

namespace
{

// open() as the C runtime's, but sharing deletion as well as reading and
// writing (FILE_SHARE_DELETE): the C runtime shares only those two, so while
// PX4 had a file open, nothing could rename or delete it, which POSIX allows.
// Current Windows then deletes such a file with POSIX semantics on NTFS: the
// name goes at once, and descriptors that have the file open keep it. Flags
// that PX4 does not use (Unicode text, temporary files, access hints) are left
// to the C runtime.
int open_file(const char *path, int flags, int mode)
{
	if (path == nullptr) {
		errno = EINVAL;
		return -1;
	}

	constexpr int crt_flags = _O_WTEXT | _O_U16TEXT | _O_U8TEXT | _O_TEMPORARY | _O_SHORT_LIVED | _O_OBTAIN_DIR
				  | _O_SEQUENTIAL | _O_RANDOM;

	if (flags & crt_flags) {
		int fd = -1;
		_sopen_s(&fd, path, flags, _SH_DENYNO, mode & (_S_IREAD | _S_IWRITE));
		return fd;
	}

	DWORD access = GENERIC_READ;

	switch (flags & (_O_RDONLY | _O_WRONLY | _O_RDWR)) {
	case _O_RDONLY:
		access = GENERIC_READ;
		break;

	case _O_WRONLY:
		access = GENERIC_WRITE;
		break;

	case _O_RDWR:
		access = GENERIC_READ | GENERIC_WRITE;
		break;

	default:
		errno = EINVAL;
		return -1;
	}

	// as in the C runtime, _O_EXCL without _O_CREAT is ignored
	DWORD disposition = OPEN_EXISTING;

	switch (flags & (_O_CREAT | _O_EXCL | _O_TRUNC)) {
	case _O_CREAT:
		disposition = OPEN_ALWAYS;
		break;

	case _O_CREAT | _O_EXCL:
	case _O_CREAT | _O_EXCL | _O_TRUNC:
		disposition = CREATE_NEW;
		break;

	case _O_TRUNC:
	case _O_TRUNC | _O_EXCL:
		disposition = TRUNCATE_EXISTING;
		break;

	case _O_CREAT | _O_TRUNC:
		disposition = CREATE_ALWAYS;
		break;

	default:
		break;
	}

	// a new file that the mode lets nobody write is read-only (PX4 sets no umask)
	const DWORD attributes = (flags & _O_CREAT) && !(mode & _S_IWRITE) ? FILE_ATTRIBUTE_READONLY : FILE_ATTRIBUTE_NORMAL;
	SECURITY_ATTRIBUTES security{sizeof(security), nullptr, (flags & _O_NOINHERIT) ? FALSE : TRUE};
	HANDLE handle = CreateFileW(widen(path, crt_file_name_code_page()).c_str(), access,
				    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, &security, disposition, attributes, nullptr);

	if (handle == INVALID_HANDLE_VALUE) {
		return set_errno_from_win32(GetLastError());
	}

	// binary, unless text is asked for or is the default (process.cpp makes binary the default)
	int text = flags & _O_TEXT;

	if (!(flags & (_O_TEXT | _O_BINARY))) {
		int default_mode = _O_BINARY;
		_get_fmode(&default_mode);
		text = default_mode == _O_BINARY ? 0 : _O_TEXT;
	}

	const int fd = _open_osfhandle(reinterpret_cast<intptr_t>(handle), (flags & (_O_APPEND | _O_NOINHERIT)) | text);

	if (fd < 0) {
		const int error = errno;
		CloseHandle(handle);
		errno = error;
	}

	return fd;
}

// open() and _open() in C, and open() in C++ (oldnames.lib makes open() an alias of _open())
int open_variadic(const char *path, int flags, ...)
{
	int mode = 0;

	if (flags & _O_CREAT) {
		va_list args;
		va_start(args, flags);
		mode = va_arg(args, int);
		va_end(args);
	}

	return open_file(path, flags, mode);
}

// _open() and _sopen() in C++: <io.h> defines them inline, on _sopen_dispatch()
errno_t sopen_dispatch(const char *path, int flags, int share, int mode, int *fd, int secure)
{
	(void)secure; // 0 from <io.h>: the mode is not checked

	if (fd == nullptr) {
		errno = EINVAL;
		return EINVAL;
	}

	if (share != _SH_DENYNO) {
		// a sharing mode that denies access is the C runtime's to apply
		return _sopen_s(fd, path, flags, share, mode & (_S_IREAD | _S_IWRITE));
	}

	*fd = open_file(path, flags, mode);
	return *fd < 0 ? errno : 0;
}

// fopen() on open_file(), so that streams share deletion too. Modes other than
// r, w or a, with +, b, t, x and e (glibc's: not inherited), are the C runtime's.
FILE *open_stream(const char *path, const char *mode)
{
	if (path == nullptr || mode == nullptr) {
		errno = EINVAL;
		return nullptr;
	}

	int flags = 0;

	switch (mode[0]) {
	case 'r':
		flags = _O_RDONLY;
		break;

	case 'w':
		flags = _O_WRONLY | _O_CREAT | _O_TRUNC;
		break;

	case 'a':
		flags = _O_WRONLY | _O_CREAT | _O_APPEND;
		break;

	default:
		errno = EINVAL;
		return nullptr;
	}

	bool update = false;
	char translation = '\0';

	for (const char *c = mode + 1; *c != '\0'; c++) {
		switch (*c) {
		case '+':
			update = true;
			break;

		case 'b':
			flags |= _O_BINARY;
			translation = 'b';
			break;

		case 't':
			flags |= _O_TEXT;
			translation = 't';
			break;

		case 'x':
			flags |= _O_EXCL;
			break;

		case 'e':
			flags |= _O_NOINHERIT;
			break;

		default:
			return _fsopen(path, mode, _SH_DENYNO);
		}
	}

	// the mode that _fdopen() takes: r, w or a, then + and b or t
	char stream_mode[4] = {mode[0]};
	size_t length = 1;

	if (update) {
		flags = (flags & ~_O_WRONLY) | _O_RDWR;
		stream_mode[length++] = '+';
	}

	if (translation != '\0') {
		stream_mode[length++] = translation;
	}

	const int fd = open_file(path, flags, _S_IREAD | _S_IWRITE);

	if (fd < 0) {
		return nullptr;
	}

	FILE *stream = _fdopen(fd, stream_mode);

	if (stream == nullptr) {
		const int error = errno;
		_close(fd);
		errno = error;
	}

	return stream;
}

} // namespace

// The C runtime's open() and fopen() open files without FILE_SHARE_DELETE. As
// with __imp_rename below, these definitions take the place of the entries of
// the C runtime's import library, so that every caller in the program opens
// files with open_file(): open() and _open(), the inline _open() and _sopen()
// of C++, and fopen().
extern "C" int (*__imp__open)(const char *, int, ...) = open_variadic;
extern "C" errno_t (*__imp__sopen_dispatch)(const char *, int, int, int, int *, int) = sopen_dispatch;
extern "C" FILE *(*__imp_fopen)(const char *, const char *) = open_stream;

int fsync(int fd)
{
	return _commit(fd);
}

int fdatasync(int fd)
{
	return _commit(fd);
}

int ftruncate(int fd, off_t length)
{
	const errno_t error = _chsize_s(fd, length);

	if (error != 0) {
		errno = error;
		return -1;
	}

	return 0;
}

int truncate(const char *path, off_t length)
{
	const int fd = open_file(path, _O_RDWR | _O_BINARY, 0);

	if (fd < 0) {
		return -1;
	}

	const int result = ftruncate(fd, length);
	_close(fd);
	return result;
}

ssize_t pread(int fd, void *buf, size_t count, off_t offset)
{
	const long long position = _lseeki64(fd, 0, SEEK_CUR);

	if (position < 0 || _lseeki64(fd, offset, SEEK_SET) < 0) {
		return -1;
	}

	const int result = _read(fd, buf, static_cast<unsigned>(count));
	_lseeki64(fd, position, SEEK_SET);
	return result;
}

ssize_t pwrite(int fd, const void *buf, size_t count, off_t offset)
{
	const long long position = _lseeki64(fd, 0, SEEK_CUR);

	if (position < 0 || _lseeki64(fd, offset, SEEK_SET) < 0) {
		return -1;
	}

	const int result = _write(fd, buf, static_cast<unsigned>(count));
	_lseeki64(fd, position, SEEK_SET);
	return result;
}

int pipe(int fds[2])
{
	return _pipe(fds, 65536, _O_BINARY);
}

int symlink(const char *target, const char *linkpath)
{
	if (target == nullptr || linkpath == nullptr) {
		errno = EINVAL;
		return -1;
	}

	// A relative target is relative to the link's directory, not to the
	// working directory.
	std::string resolved = target;
	const bool absolute = target[0] == '/' || target[0] == '\\' || (target[0] != '\0' && target[1] == ':');

	if (!absolute) {
		const std::string link = linkpath;
		const size_t slash = link.find_last_of("/\\");

		if (slash != std::string::npos) {
			resolved = link.substr(0, slash + 1) + target;
		}
	}

	const DWORD attributes = GetFileAttributesW(widen(resolved.c_str()).c_str());
	const bool directory = attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_DIRECTORY);
	DWORD flags = SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE;

	if (directory) {
		flags |= SYMBOLIC_LINK_FLAG_DIRECTORY;
	}

	// Windows follows a relative link only if its separators are backslashes.
	std::wstring stored = widen(target);

	for (wchar_t &c : stored) {
		if (c == L'/') {
			c = L'\\';
		}
	}

	if (CreateSymbolicLinkW(widen(linkpath).c_str(), stored.c_str(), flags)) {
		return 0;
	}

	const DWORD error = GetLastError();

	// Symbolic links need Developer Mode or administrator rights. A junction
	// needs neither, and links a directory like a symbolic link does.
	if (error == ERROR_PRIVILEGE_NOT_HELD && directory) {
		return px4_windows_link_directory(resolved.c_str(), linkpath);
	}

	return set_errno_from_win32(error);
}

ssize_t readlink(const char *path, char *buf, size_t bufsize)
{
	if (path == nullptr || buf == nullptr || bufsize == 0) {
		errno = EINVAL;
		return -1;
	}

	HANDLE handle = CreateFileW(widen(path).c_str(), FILE_READ_ATTRIBUTES,
				    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING,
				    FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);

	if (handle == INVALID_HANDLE_VALUE) {
		return set_errno_from_win32(GetLastError());
	}

	std::vector<char> data(MAXIMUM_REPARSE_DATA_BUFFER_SIZE);
	DWORD returned = 0;
	const BOOL ok = DeviceIoControl(handle, FSCTL_GET_REPARSE_POINT, nullptr, 0, data.data(),
					static_cast<DWORD>(data.size()), &returned, nullptr);
	const DWORD error = GetLastError();
	CloseHandle(handle);

	if (!ok) {
		if (error == ERROR_NOT_A_REPARSE_POINT) {
			errno = EINVAL; // not a link
			return -1;
		}

		return set_errno_from_win32(error);
	}

	// REPARSE_DATA_BUFFER: the tag, two lengths, then the offsets and lengths
	// of the substitute name (the NT path, "\??\C:\..." for an absolute one)
	// and of the print name, then the names. A symbolic link has 4 bytes of
	// flags before its names, a junction (mount point) none.
	uint32_t tag = 0;
	memcpy(&tag, data.data(), sizeof(tag));
	size_t names = 0;

	if (tag == IO_REPARSE_TAG_SYMLINK) {
		names = 20;

	} else if (tag == IO_REPARSE_TAG_MOUNT_POINT) {
		names = 16;

	} else {
		errno = EINVAL;
		return -1;
	}

	auto get16 = [&data](size_t offset) {
		uint16_t value = 0;
		memcpy(&value, &data[offset], sizeof(value));
		return static_cast<size_t>(value);
	};

	const bool print = get16(14) > 0;
	const size_t offset = names + (print ? get16(12) : get16(8));
	const size_t length = print ? get16(14) : get16(10);

	if (offset + length > returned) {
		errno = EIO;
		return -1;
	}

	std::wstring target(length / sizeof(wchar_t), L'\0');
	memcpy(&target[0], &data[offset], target.size() * sizeof(wchar_t));

	if (!print && target.compare(0, 4, L"\\??\\") == 0) {
		target.erase(0, 4);
	}

	for (wchar_t &c : target) {
		if (c == L'\\') {
			c = L'/'; // as realpath() reports paths
		}
	}

	const int utf8_length = WideCharToMultiByte(CP_UTF8, 0, target.data(), static_cast<int>(target.size()), nullptr, 0,
				nullptr, nullptr);
	std::string utf8(static_cast<size_t>(utf8_length > 0 ? utf8_length : 0), '\0');

	if (utf8_length > 0) {
		WideCharToMultiByte(CP_UTF8, 0, target.data(), static_cast<int>(target.size()), &utf8[0], utf8_length, nullptr,
				    nullptr);
	}

	// POSIX: no terminating null character, and silently truncated to bufsize.
	const size_t copied = utf8.size() < bufsize ? utf8.size() : bufsize;
	memcpy(buf, utf8.data(), copied);
	return static_cast<ssize_t>(copied);
}

int link(const char *oldpath, const char *newpath)
{
	if (!CreateHardLinkW(widen(newpath).c_str(), widen(oldpath).c_str(), nullptr)) {
		return set_errno_from_win32(GetLastError());
	}

	return 0;
}

namespace
{

// FileRenameInfoEx (Windows 10 1607), which <minwinbase.h> declares only for
// NTDDI_VERSION >= NTDDI_WIN10_RS1
constexpr FILE_INFO_BY_HANDLE_CLASS file_rename_info_ex = static_cast<FILE_INFO_BY_HANDLE_CLASS>(22);

// A rename with POSIX semantics (NTFS, Windows 10 1607 and later), which
// replaces newpath even while it is open: descriptors that have it open keep
// the file they opened.
bool rename_posix_semantics(const std::wstring &from, const std::wstring &to)
{
	// the new name as a full path, since the rename is relative to no directory
	const DWORD size = GetFullPathNameW(to.c_str(), 0, nullptr, nullptr);

	if (size == 0) {
		return false;
	}

	std::wstring target(size, L'\0');
	const DWORD length = GetFullPathNameW(to.c_str(), size, &target[0], nullptr);

	if (length == 0 || length >= size) {
		return false;
	}

	target.resize(length);

	HANDLE handle = CreateFileW(from.c_str(), DELETE | SYNCHRONIZE, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
				    nullptr, OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT | FILE_FLAG_BACKUP_SEMANTICS, nullptr);

	if (handle == INVALID_HANDLE_VALUE) {
		return false;
	}

	// FILE_RENAME_INFO ends in the new name, of FileNameLength bytes
	const DWORD name_bytes = static_cast<DWORD>(target.size() * sizeof(wchar_t));
	std::vector<std::uint64_t> storage((sizeof(FILE_RENAME_INFO) + name_bytes + 7) / 8);
	FILE_RENAME_INFO *info = reinterpret_cast<FILE_RENAME_INFO *>(storage.data());
	info->Flags = FILE_RENAME_FLAG_REPLACE_IF_EXISTS | FILE_RENAME_FLAG_POSIX_SEMANTICS;
	info->RootDirectory = nullptr;
	info->FileNameLength = name_bytes;
	memcpy(info->FileName, target.data(), name_bytes);
	const bool renamed = SetFileInformationByHandle(handle, file_rename_info_ex, info,
			     static_cast<DWORD>(storage.size() * sizeof(std::uint64_t))) != FALSE;
	CloseHandle(handle);
	return renamed;
}

// rename() with POSIX semantics: an existing file at newpath is replaced, also
// while it is open, and so is an empty directory when oldpath is a directory.
// The C runtime's rename() fails with EACCES when newpath exists. As
// open_file(), it reads names as the C runtime does.
int posix_rename(const char *oldpath, const char *newpath)
{
	if (oldpath == nullptr || newpath == nullptr) {
		errno = EINVAL;
		return -1;
	}

	const std::wstring from = widen(oldpath, crt_file_name_code_page());
	const std::wstring to = widen(newpath, crt_file_name_code_page());

	if (MoveFileExW(from.c_str(), to.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_COPY_ALLOWED)) {
		return 0;
	}

	DWORD error = GetLastError();
	const DWORD from_attributes = GetFileAttributesW(from.c_str());
	const DWORD to_attributes = GetFileAttributesW(to.c_str());
	const bool from_is_directory = from_attributes != INVALID_FILE_ATTRIBUTES
				       && (from_attributes & FILE_ATTRIBUTE_DIRECTORY);
	const bool to_is_directory = to_attributes != INVALID_FILE_ATTRIBUTES && (to_attributes & FILE_ATTRIBUTE_DIRECTORY);

	if (from_is_directory && to_is_directory) {
		// MoveFileEx does not replace directories: remove the target, which
		// fails unless it is empty, as POSIX requires
		if (!RemoveDirectoryW(to.c_str())) {
			return set_errno_from_win32(GetLastError());
		}

		if (MoveFileExW(from.c_str(), to.c_str(), 0)) {
			return 0;
		}

		error = GetLastError();

	} else if (!from_is_directory && to_is_directory && from_attributes != INVALID_FILE_ATTRIBUTES) {
		errno = EISDIR;
		return -1;

	} else if (from_is_directory && to_attributes != INVALID_FILE_ATTRIBUTES) {
		errno = ENOTDIR;
		return -1;

	} else if (error == ERROR_ACCESS_DENIED && from_attributes != INVALID_FILE_ATTRIBUTES
		   && to_attributes != INVALID_FILE_ATTRIBUTES) {
		// MoveFileEx does not replace a file that is open
		if (rename_posix_semantics(from, to)) {
			return 0;
		}
	}

	return set_errno_from_win32(error);
}

} // namespace

// <stdio.h> declares the C runtime's rename() dllimport, so every caller in the
// program calls it through its import address table entry, __imp_rename. This
// definition takes the place of the one in the C runtime's import library, so
// those calls, PX4's included (mavlink_ftp.cpp, mavlink_log_handler.cpp), get
// the POSIX semantics above without a rename macro, which would also rename
// std::filesystem::rename.
extern "C" int (*__imp_rename)(const char *, const char *) = posix_rename;

int lstat(const char *path, struct stat *buf)
{
	if (stat(path, buf) != 0) {
		return -1;
	}

	const DWORD attributes = GetFileAttributesW(widen(path).c_str());

	if (attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_REPARSE_POINT)) {
		buf->st_mode = static_cast<unsigned short>((buf->st_mode & ~S_IFMT) | S_IFLNK);
	}

	return 0;
}

int fchmod(int fd, mode_t mode)
{
	(void)fd;
	(void)mode;
	return 0;
}

int statfs(const char *path, struct statfs *buf)
{
	ULARGE_INTEGER available, total, free;

	if (!GetDiskFreeSpaceExW(widen(path).c_str(), &available, &total, &free)) {
		return set_errno_from_win32(GetLastError());
	}

	memset(buf, 0, sizeof(*buf));
	buf->f_bsize = 4096;
	buf->f_frsize = 4096;
	buf->f_blocks = total.QuadPart / 4096;
	buf->f_bfree = free.QuadPart / 4096;
	buf->f_bavail = available.QuadPart / 4096;
	buf->f_namelen = 255;
	return 0;
}

char *realpath(const char *path, char *resolved_path)
{
	char *result = _fullpath(resolved_path, path, PATH_MAX);

	if (result == nullptr) {
		errno = ENAMETOOLONG;
		return nullptr;
	}

	if (GetFileAttributesW(widen(result).c_str()) == INVALID_FILE_ATTRIBUTES) {
		if (resolved_path == nullptr) {
			free(result);
		}

		errno = ENOENT;
		return nullptr;
	}

	for (char *c = result; *c; c++) {
		if (*c == '\\') {
			*c = '/';
		}
	}

	return result;
}

int mkstemp(char *template_name)
{
	// POSIX: the template ends in XXXXXX, replaced by characters that make a new file.
	// _mktemp_s() has only 26 names per template and process, so try random ones.
	const size_t length = template_name ? strlen(template_name) : 0;

	if (length < 6 || strcmp(template_name + length - 6, "XXXXXX") != 0) {
		errno = EINVAL;
		return -1;
	}

	static const char characters[] = "abcdefghijklmnopqrstuvwxyz0123456789"; // case-insensitive file names
	static volatile LONG64 counter = 0;
	char *suffix = template_name + length - 6;

	for (int attempt = 0; attempt < 100; attempt++) {
		LARGE_INTEGER now;
		QueryPerformanceCounter(&now);
		unsigned long long bits = static_cast<unsigned long long>(now.QuadPart)
					  ^ (static_cast<unsigned long long>(GetCurrentProcessId()) << 40)
					  ^ (static_cast<unsigned long long>(GetCurrentThreadId()) << 20)
					  ^ (static_cast<unsigned long long>(InterlockedIncrement64(&counter)) * 0x9E3779B97F4A7C15ULL);
		// splitmix64 finalizer
		bits = (bits ^ (bits >> 30)) * 0xBF58476D1CE4E5B9ULL;
		bits = (bits ^ (bits >> 27)) * 0x94D049BB133111EBULL;
		bits ^= bits >> 31;

		for (int i = 0; i < 6; i++) {
			suffix[i] = characters[bits % 36];
			bits /= 36;
		}

		const int fd = open_file(template_name, _O_CREAT | _O_EXCL | _O_RDWR | _O_BINARY, _S_IREAD | _S_IWRITE);

		if (fd >= 0 || errno != EEXIST) {
			return fd;
		}
	}

	errno = EEXIST;
	return -1;
}

// paths

static bool is_separator(char c)
{
	return c == '/' || c == '\\';
}

char *basename(char *path)
{
	static char dot[] = ".";

	if (path == nullptr || *path == '\0') {
		return dot;
	}

	size_t end = strlen(path);

	while (end > 1 && is_separator(path[end - 1])) {
		path[--end] = '\0';
	}

	if (end == 1 && is_separator(path[0])) {
		return path; // POSIX: the base name of "/" is "/"
	}

	size_t start = end;

	while (start > 0 && !is_separator(path[start - 1]) && path[start - 1] != ':') {
		start--;
	}

	return path + start;
}

char *dirname(char *path)
{
	static char dot[] = ".";

	if (path == nullptr || *path == '\0') {
		return dot;
	}

	size_t end = strlen(path);

	while (end > 1 && is_separator(path[end - 1])) {
		end--;
	}

	while (end > 0 && !is_separator(path[end - 1])) {
		end--;
	}

	if (end == 0) {
		return dot;
	}

	while (end > 1 && is_separator(path[end - 1])) {
		end--;
	}

	// keep the root of "/x" and "C:/x"
	if (end == 2 && path[1] == ':') {
		end = 3;
	}

	path[end] = '\0';
	return path;
}

// strings

char *strndup(const char *s, size_t n)
{
	const size_t length = strnlen(s, n);
	char *copy = static_cast<char *>(malloc(length + 1));

	if (copy) {
		memcpy(copy, s, length);
		copy[length] = '\0';
	}

	return copy;
}

char *strsep(char **stringp, const char *delim)
{
	char *start = *stringp;

	if (start == nullptr) {
		return nullptr;
	}

	char *end = start + strcspn(start, delim);

	if (*end) {
		*end = '\0';
		*stringp = end + 1;

	} else {
		*stringp = nullptr;
	}

	return start;
}

// directories

struct px4_windows_dir {
	HANDLE find{INVALID_HANDLE_VALUE};
	WIN32_FIND_DATAW data{};
	bool pending{false};
	std::wstring pattern;
	struct dirent entry {};
};

static bool dir_open(DIR *dir)
{
	dir->find = FindFirstFileExW(dir->pattern.c_str(), FindExInfoBasic, &dir->data, FindExSearchNameMatch, nullptr,
				     FIND_FIRST_EX_LARGE_FETCH);
	dir->pending = dir->find != INVALID_HANDLE_VALUE;
	return dir->pending;
}

DIR *opendir(const char *name)
{
	const std::wstring path = widen(name);
	const DWORD attributes = GetFileAttributesW(path.c_str());

	if (attributes == INVALID_FILE_ATTRIBUTES) {
		errno = ENOENT;
		return nullptr;
	}

	if (!(attributes & FILE_ATTRIBUTE_DIRECTORY)) {
		errno = ENOTDIR;
		return nullptr;
	}

	DIR *dir = new px4_windows_dir();
	dir->pattern = path;

	if (!dir->pattern.empty() && dir->pattern.back() != L'/' && dir->pattern.back() != L'\\') {
		dir->pattern += L'\\';
	}

	dir->pattern += L'*';

	if (!dir_open(dir) && GetLastError() != ERROR_FILE_NOT_FOUND) {
		set_errno_from_win32(GetLastError());
		delete dir;
		return nullptr;
	}

	return dir;
}

struct dirent *readdir(DIR *dir)
{
	if (dir == nullptr || dir->find == INVALID_HANDLE_VALUE) {
		return nullptr;
	}

	if (!dir->pending && !FindNextFileW(dir->find, &dir->data)) {
		return nullptr;
	}

	dir->pending = false;
	narrow(dir->data.cFileName, dir->entry.d_name, sizeof(dir->entry.d_name));
	// directory junctions and links count as what they point to
	dir->entry.d_type = (dir->data.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? DT_DIR : DT_REG;
	dir->entry.d_reclen = sizeof(dir->entry);
	dir->entry.d_ino = 0;
	return &dir->entry;
}

int closedir(DIR *dir)
{
	if (dir == nullptr) {
		errno = EBADF;
		return -1;
	}

	if (dir->find != INVALID_HANDLE_VALUE) {
		FindClose(dir->find);
	}

	delete dir;
	return 0;
}

void rewinddir(DIR *dir)
{
	if (dir->find != INVALID_HANDLE_VALUE) {
		FindClose(dir->find);
	}

	dir_open(dir);
}

// terminals: the console and COM ports

int tcgetattr(int fd, struct termios *termios_p)
{
	HANDLE handle = os_handle(fd);
	memset(termios_p, 0, sizeof(*termios_p));
	termios_p->c_cflag = CS8 | CREAD | CLOCAL;
	termios_p->c_cc[VMIN] = 1;
	termios_p->c_ispeed = termios_p->c_ospeed = B38400;

	DWORD mode;

	if (GetConsoleMode(handle, &mode)) {
		termios_p->c_oflag = OPOST | ONLCR;
		termios_p->c_iflag = ICRNL;

		if (mode & ENABLE_LINE_INPUT) { termios_p->c_lflag |= ICANON; }

		if (mode & ENABLE_ECHO_INPUT) { termios_p->c_lflag |= ECHO; }

		if (mode & ENABLE_PROCESSED_INPUT) { termios_p->c_lflag |= ISIG; }

		return 0;
	}

	DCB dcb{};
	dcb.DCBlength = sizeof(dcb);

	if (GetCommState(handle, &dcb)) {
		termios_p->c_ispeed = termios_p->c_ospeed = dcb.BaudRate;
		termios_p->c_cflag = CREAD | CLOCAL;
		termios_p->c_cflag |= (dcb.ByteSize == 5) ? CS5 : (dcb.ByteSize == 6) ? CS6 : (dcb.ByteSize == 7) ? CS7 : CS8;

		if (dcb.Parity != NOPARITY) { termios_p->c_cflag |= PARENB; }

		if (dcb.Parity == ODDPARITY) { termios_p->c_cflag |= PARODD; }

		if (dcb.StopBits == TWOSTOPBITS) { termios_p->c_cflag |= CSTOPB; }

		if (dcb.fOutxCtsFlow) { termios_p->c_cflag |= CRTSCTS; }

		return 0;
	}

	errno = ENOTTY;
	return -1;
}

int tcsetattr(int fd, int optional_actions, const struct termios *termios_p)
{
	(void)optional_actions;
	HANDLE handle = os_handle(fd);
	DWORD mode;

	if (GetConsoleMode(handle, &mode)) {
		if (is_console_input(handle)) {
			mode &= ~(ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT | ENABLE_PROCESSED_INPUT | ENABLE_VIRTUAL_TERMINAL_INPUT);

			if (termios_p->c_lflag & ICANON) {
				mode |= ENABLE_LINE_INPUT;

				// the console only echoes in line mode
				if (termios_p->c_lflag & ECHO) { mode |= ENABLE_ECHO_INPUT; }

			} else {
				// raw input: arrow keys arrive as VT escape sequences
				mode |= ENABLE_VIRTUAL_TERMINAL_INPUT;
			}

			if (termios_p->c_lflag & ISIG) { mode |= ENABLE_PROCESSED_INPUT; }

			if (!SetConsoleMode(handle, mode)) {
				return set_errno_from_win32(GetLastError());
			}
		}

		return 0;
	}

	DCB dcb{};
	dcb.DCBlength = sizeof(dcb);

	if (GetCommState(handle, &dcb)) {
		dcb.BaudRate = termios_p->c_ospeed;
		dcb.fBinary = TRUE;

		switch (termios_p->c_cflag & CSIZE) {
		case CS5: dcb.ByteSize = 5; break;

		case CS6: dcb.ByteSize = 6; break;

		case CS7: dcb.ByteSize = 7; break;

		default: dcb.ByteSize = 8; break;
		}

		dcb.fParity = (termios_p->c_cflag & PARENB) ? TRUE : FALSE;
		dcb.Parity = (termios_p->c_cflag & PARENB) ? ((termios_p->c_cflag & PARODD) ? ODDPARITY : EVENPARITY) : NOPARITY;
		dcb.StopBits = (termios_p->c_cflag & CSTOPB) ? TWOSTOPBITS : ONESTOPBIT;
		const bool hardware_flow = (termios_p->c_cflag & CRTSCTS) != 0;
		dcb.fOutxCtsFlow = hardware_flow;
		dcb.fRtsControl = hardware_flow ? RTS_CONTROL_HANDSHAKE : RTS_CONTROL_ENABLE;
		dcb.fOutX = (termios_p->c_iflag & IXON) ? TRUE : FALSE;
		dcb.fInX = (termios_p->c_iflag & IXOFF) ? TRUE : FALSE;

		if (!SetCommState(handle, &dcb)) {
			return set_errno_from_win32(GetLastError());
		}

		// VMIN/VTIME: VMIN 0 and VTIME 0 is a non-blocking read
		COMMTIMEOUTS timeouts{};
		const unsigned vmin = termios_p->c_cc[VMIN];
		const unsigned vtime = termios_p->c_cc[VTIME];

		if (vmin == 0 && vtime == 0) {
			timeouts.ReadIntervalTimeout = MAXDWORD;

		} else if (vtime > 0) {
			timeouts.ReadIntervalTimeout = vtime * 100;
			timeouts.ReadTotalTimeoutConstant = vmin == 0 ? vtime * 100 : 0;
		}

		SetCommTimeouts(handle, &timeouts);
		return 0;
	}

	errno = ENOTTY;
	return -1;
}

int tcflush(int fd, int queue_selector)
{
	HANDLE handle = os_handle(fd);

	if (is_console_input(handle)) {
		FlushConsoleInputBuffer(handle);
		return 0;
	}

	DWORD flags = 0;

	if (queue_selector == TCIFLUSH || queue_selector == TCIOFLUSH) { flags |= PURGE_RXCLEAR; }

	if (queue_selector == TCOFLUSH || queue_selector == TCIOFLUSH) { flags |= PURGE_TXCLEAR; }

	PurgeComm(handle, flags);
	return 0;
}

int tcdrain(int fd)
{
	FlushFileBuffers(os_handle(fd));
	return 0;
}

int tcflow(int fd, int action)
{
	(void)fd;
	(void)action;
	return 0;
}

int tcsendbreak(int fd, int duration)
{
	(void)duration;
	HANDLE handle = os_handle(fd);
	SetCommBreak(handle);
	Sleep(250);
	ClearCommBreak(handle);
	return 0;
}

void cfmakeraw(struct termios *termios_p)
{
	termios_p->c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
	termios_p->c_oflag &= ~OPOST;
	termios_p->c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	termios_p->c_cflag &= ~(CSIZE | PARENB);
	termios_p->c_cflag |= CS8;
	termios_p->c_cc[VMIN] = 1;
	termios_p->c_cc[VTIME] = 0;
}

speed_t cfgetispeed(const struct termios *termios_p)
{
	return termios_p->c_ispeed;
}

speed_t cfgetospeed(const struct termios *termios_p)
{
	return termios_p->c_ospeed;
}

int cfsetispeed(struct termios *termios_p, speed_t speed)
{
	termios_p->c_ispeed = speed;
	return 0;
}

int cfsetospeed(struct termios *termios_p, speed_t speed)
{
	termios_p->c_ospeed = speed;
	return 0;
}

int cfsetspeed(struct termios *termios_p, speed_t speed)
{
	termios_p->c_ispeed = termios_p->c_ospeed = speed;
	return 0;
}

// formatted output to a descriptor

int vdprintf(int fd, const char *format, va_list args)
{
	char stack_buffer[512];
	va_list copy;
	va_copy(copy, args);
	const int length = vsnprintf(stack_buffer, sizeof(stack_buffer), format, copy);
	va_end(copy);

	if (length < 0) {
		return length;
	}

	if (static_cast<size_t>(length) < sizeof(stack_buffer)) {
		return _write(fd, stack_buffer, static_cast<unsigned>(length));
	}

	std::string buffer(static_cast<size_t>(length) + 1, '\0');
	vsnprintf(&buffer[0], buffer.size(), format, args);
	return _write(fd, buffer.data(), static_cast<unsigned>(length));
}

int dprintf(int fd, const char *format, ...)
{
	va_list args;
	va_start(args, format);
	const int result = vdprintf(fd, format, args);
	va_end(args);
	return result;
}

// directory junctions

int px4_windows_link_directory(const char *target, const char *link_path)
{
	wchar_t full_target[MAX_PATH * 2];
	const DWORD target_length = GetFullPathNameW(widen(target).c_str(), MAX_PATH * 2, full_target, nullptr);

	if (target_length == 0 || target_length >= MAX_PATH * 2) {
		errno = ENAMETOOLONG;
		return -1;
	}

	for (wchar_t *c = full_target; *c; c++) {
		if (*c == L'/') {
			*c = L'\\';
		}
	}

	const std::wstring link = widen(link_path);

	if (!CreateDirectoryW(link.c_str(), nullptr)) {
		return set_errno_from_win32(GetLastError());
	}

	HANDLE handle = CreateFileW(link.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
				    FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);

	if (handle == INVALID_HANDLE_VALUE) {
		const DWORD error = GetLastError();
		RemoveDirectoryW(link.c_str());
		return set_errno_from_win32(error);
	}

	// REPARSE_DATA_BUFFER of a mount point: the NT path "\??\<target>",
	// then the path to show, each followed by a null character.
	const std::wstring substitute = std::wstring(L"\\??\\") + full_target;
	const size_t substitute_bytes = substitute.size() * sizeof(wchar_t);
	const size_t print_bytes = wcslen(full_target) * sizeof(wchar_t);
	std::vector<char> buffer(16 + substitute_bytes + 2 + print_bytes + 2, 0);

	auto put = [&buffer](size_t offset, uint32_t value, size_t size) {
		memcpy(&buffer[offset], &value, size);
	};

	put(0, IO_REPARSE_TAG_MOUNT_POINT, 4);
	put(4, static_cast<uint32_t>(buffer.size() - 8), 2); // ReparseDataLength
	put(8, 0, 2); // SubstituteNameOffset
	put(10, static_cast<uint32_t>(substitute_bytes), 2); // SubstituteNameLength
	put(12, static_cast<uint32_t>(substitute_bytes + 2), 2); // PrintNameOffset
	put(14, static_cast<uint32_t>(print_bytes), 2); // PrintNameLength
	memcpy(&buffer[16], substitute.data(), substitute_bytes);
	memcpy(&buffer[16 + substitute_bytes + 2], full_target, print_bytes);

	DWORD returned = 0;
	const BOOL ok = DeviceIoControl(handle, FSCTL_SET_REPARSE_POINT, buffer.data(), static_cast<DWORD>(buffer.size()),
					nullptr, 0, &returned, nullptr);
	const DWORD error = GetLastError();
	CloseHandle(handle);

	if (!ok) {
		RemoveDirectoryW(link.c_str());
		return set_errno_from_win32(error);
	}

	return 0;
}
