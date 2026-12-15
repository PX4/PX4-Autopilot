/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sys/socket.h
 *
 * BSD socket names on top of Winsock. A Winsock SOCKET is not a C runtime
 * descriptor: close it with closesocket() and read its error with
 * px4_windows_socket_errno(), which maps WSAGetLastError() to errno.
 */

#pragma once

#include <px4_windows/winsdk.h>
#include <sys/types.h>

typedef unsigned short sa_family_t;

#define SHUT_RD   SD_RECEIVE
#define SHUT_WR   SD_SEND
#define SHUT_RDWR SD_BOTH

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // Winsock never raises SIGPIPE
#endif
#ifndef MSG_DONTWAIT
#define MSG_DONTWAIT 0 // use a non-blocking socket instead
#endif

#ifndef SOCK_CLOEXEC
#define SOCK_CLOEXEC 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Sets errno from WSAGetLastError() and returns it. */
int px4_windows_socket_errno(void);

/** Sets a socket's send (SO_SNDTIMEO) or receive (SO_RCVTIMEO) timeout from a struct timeval. */
int px4_windows_set_socket_timeout(SOCKET s, int optname, const struct timeval *tv);

/** setsockopt() with POSIX arguments: a timeout is a struct timeval, not a DWORD of milliseconds. */
int px4_windows_setsockopt(SOCKET s, int level, int optname, const void *optval, socklen_t optlen);

#ifdef __cplusplus
}

/*
 * POSIX passes socket data and option values as void *, Winsock as char *, to
 * which C++ converts no other pointer. These overloads take any pointer, as
 * POSIX does; for a char * argument, Winsock's own function is the better match.
 */
template <typename T>
inline int setsockopt(SOCKET s, int level, int optname, const T *optval, socklen_t optlen)
{
	return px4_windows_setsockopt(s, level, optname, static_cast<const void *>(optval), optlen);
}

template <typename T>
inline int getsockopt(SOCKET s, int level, int optname, T *optval, socklen_t *optlen)
{
	return ::getsockopt(s, level, optname, static_cast<char *>(static_cast<void *>(optval)), optlen);
}

template <typename T>
inline ssize_t send(SOCKET s, const T *buf, size_t len, int flags)
{
	return ::send(s, static_cast<const char *>(static_cast<const void *>(buf)), static_cast<int>(len), flags);
}

template <typename T>
inline ssize_t recv(SOCKET s, T *buf, size_t len, int flags)
{
	return ::recv(s, static_cast<char *>(static_cast<void *>(buf)), static_cast<int>(len), flags);
}

template <typename T>
inline ssize_t sendto(SOCKET s, const T *buf, size_t len, int flags, const struct sockaddr *to, socklen_t tolen)
{
	return ::sendto(s, static_cast<const char *>(static_cast<const void *>(buf)), static_cast<int>(len), flags, to, tolen);
}

template <typename T>
inline ssize_t recvfrom(SOCKET s, T *buf, size_t len, int flags, struct sockaddr *from, socklen_t *fromlen)
{
	return ::recvfrom(s, static_cast<char *>(static_cast<void *>(buf)), static_cast<int>(len), flags, from, fromlen);
}
#endif
