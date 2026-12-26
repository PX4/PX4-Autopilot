/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file socket.h
 *
 * <sys/socket.h>: sockets as descriptors.
 *
 * Structures and values are those of Winsock, so that addresses and options need no translation.
 * Where the two differ for a caller, the layer does what POSIX says: a timeout is a struct timeval,
 * the rest of a datagram that is too long for its buffer is dropped, a datagram to a closed port has no
 * consequences, and SO_REUSEADDR does not give away the port of a running program.
 *
 * Limits against POSIX:
 *
 *  - Sending to a connection that is gone fails with EPIPE and does not raise SIGPIPE.
 *  - AF_UNIX has stream sockets, and socketpair() also has datagrams.
 *  - Descriptors cannot be sent to another process: SCM_RIGHTS and MSG_CMSG_CLOEXEC are not declared.
 *
 * A file that includes <winsock2.h> first keeps the types and functions of Winsock. This header then
 * adds only the names that Winsock does not have, and <poll.h>, <sys/select.h> and the other headers
 * for sockets do the same.
 */

#pragma once

#include <px4_posix/descriptors.h>

#include <sys/uio.h>

// Flags that Winsock does not have, above all of its own. The layer removes them
#define SOCK_NONBLOCK 0x0100000
#define SOCK_CLOEXEC  0x1000000

#define MSG_DONTWAIT  0x0100000
#define MSG_NOSIGNAL  0x0200000
#define MSG_EOR       0x0400000

#define SHUT_RD   0
#define SHUT_WR   1
#define SHUT_RDWR 2

#define SO_DOMAIN   0x100001
#define SO_PROTOCOL 0x100002

#if defined(WSADESCRIPTION_LEN) && !defined(_WINSOCK2API_)
#error "<windows.h> has brought the first version of Winsock, whose sockets are no descriptors: include it after <sys/socket.h>"
#endif

#ifndef _WINSOCK2API_

#include <sys/time.h> // struct timeval for SO_RCVTIMEO and SO_SNDTIMEO

typedef unsigned int socklen_t;
typedef unsigned short sa_family_t;

struct sockaddr {
	sa_family_t sa_family;
	char sa_data[14];
};

struct sockaddr_storage {
	sa_family_t ss_family;
	char ss_padding[6];
	int64_t ss_alignment;
	char ss_more_padding[112];
};

struct linger {
	int l_onoff;
	int l_linger; ///< seconds
};

struct msghdr {
	void *msg_name;
	socklen_t msg_namelen;
	struct iovec *msg_iov;
	int msg_iovlen;
	void *msg_control;
	socklen_t msg_controllen;
	int msg_flags;
};

struct cmsghdr {
	size_t cmsg_len;
	int cmsg_level;
	int cmsg_type;
	// data follows
};

#define CMSG_ALIGN(length) (((length) + sizeof(size_t) - 1) & ~(sizeof(size_t) - 1))
#define CMSG_DATA(header) ((unsigned char *)((struct cmsghdr *)(header) + 1))
#define CMSG_LEN(length) (sizeof(struct cmsghdr) + (length))
#define CMSG_SPACE(length) (sizeof(struct cmsghdr) + CMSG_ALIGN(length))
#define CMSG_FIRSTHDR(message) \
	((message)->msg_controllen >= sizeof(struct cmsghdr) ? (struct cmsghdr *)(message)->msg_control : (struct cmsghdr *)0)
#define CMSG_NXTHDR(message, header) \
	((char *)(header) + CMSG_ALIGN((header)->cmsg_len) + sizeof(struct cmsghdr) \
	 > (char *)(message)->msg_control + (message)->msg_controllen \
	 ? (struct cmsghdr *)0 : (struct cmsghdr *)(void *)((char *)(header) + CMSG_ALIGN((header)->cmsg_len)))

#define AF_UNSPEC 0
#define AF_UNIX   1
#define AF_LOCAL  AF_UNIX
#define AF_INET   2
#define AF_INET6  23

#define PF_UNSPEC AF_UNSPEC
#define PF_UNIX   AF_UNIX
#define PF_LOCAL  AF_LOCAL
#define PF_INET   AF_INET
#define PF_INET6  AF_INET6

#define SOCK_STREAM    1
#define SOCK_DGRAM     2
#define SOCK_RAW       3
#define SOCK_SEQPACKET 5

#define SOL_SOCKET 0xffff

#define SO_DEBUG      0x0001
#define SO_ACCEPTCONN 0x0002
#define SO_REUSEADDR  0x0004
#define SO_KEEPALIVE  0x0008
#define SO_DONTROUTE  0x0010
#define SO_BROADCAST  0x0020
#define SO_LINGER     0x0080
#define SO_OOBINLINE  0x0100
#define SO_SNDBUF     0x1001
#define SO_RCVBUF     0x1002
#define SO_SNDLOWAT   0x1003
#define SO_RCVLOWAT   0x1004
#define SO_SNDTIMEO   0x1005
#define SO_RCVTIMEO   0x1006
#define SO_ERROR      0x1007
#define SO_TYPE       0x1008

#define SOMAXCONN 0x7fffffff

#define MSG_OOB       0x0001
#define MSG_PEEK      0x0002
#define MSG_DONTROUTE 0x0004
#define MSG_WAITALL   0x0008
#define MSG_TRUNC     0x0100
#define MSG_CTRUNC    0x0200

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int accept(int fd, struct sockaddr *address, socklen_t *length)
{
	return px4_posix_accept(fd, address, length, 0);
}

PX4_POSIX_INLINE int accept4(int fd, struct sockaddr *address, socklen_t *length, int flags)
{
	return px4_posix_accept(fd, address, length, flags);
}

PX4_POSIX_INLINE int bind(int fd, const struct sockaddr *address, socklen_t length)
{
	return px4_posix_bind(fd, address, length);
}

PX4_POSIX_INLINE int connect(int fd, const struct sockaddr *address, socklen_t length)
{
	return px4_posix_connect(fd, address, length);
}

PX4_POSIX_INLINE int getpeername(int fd, struct sockaddr *address, socklen_t *length)
{
	return px4_posix_getpeername(fd, address, length);
}

PX4_POSIX_INLINE int getsockname(int fd, struct sockaddr *address, socklen_t *length)
{
	return px4_posix_getsockname(fd, address, length);
}

PX4_POSIX_INLINE int getsockopt(int fd, int level, int name, void *value, socklen_t *length)
{
	return px4_posix_getsockopt(fd, level, name, value, length);
}

PX4_POSIX_INLINE int listen(int fd, int backlog)
{
	return px4_posix_listen(fd, backlog);
}

PX4_POSIX_INLINE ssize_t recv(int fd, void *buffer, size_t length, int flags)
{
	return px4_posix_recvfrom(fd, buffer, length, flags, 0, 0);
}

PX4_POSIX_INLINE ssize_t recvfrom(int fd, void *buffer, size_t length, int flags,
				  struct sockaddr *address, socklen_t *address_length)
{
	return px4_posix_recvfrom(fd, buffer, length, flags, address, address_length);
}

PX4_POSIX_INLINE ssize_t recvmsg(int fd, struct msghdr *message, int flags)
{
	return px4_posix_recvmsg(fd, message, flags);
}

PX4_POSIX_INLINE ssize_t send(int fd, const void *buffer, size_t length, int flags)
{
	return px4_posix_sendto(fd, buffer, length, flags, 0, 0);
}

PX4_POSIX_INLINE ssize_t sendto(int fd, const void *buffer, size_t length, int flags,
				const struct sockaddr *address, socklen_t address_length)
{
	return px4_posix_sendto(fd, buffer, length, flags, address, address_length);
}

PX4_POSIX_INLINE ssize_t sendmsg(int fd, const struct msghdr *message, int flags)
{
	return px4_posix_sendmsg(fd, message, flags);
}

PX4_POSIX_INLINE int setsockopt(int fd, int level, int name, const void *value, socklen_t length)
{
	return px4_posix_setsockopt(fd, level, name, value, length);
}

PX4_POSIX_INLINE int shutdown(int fd, int how) { return px4_posix_shutdown(fd, how); }
PX4_POSIX_INLINE int sockatmark(int fd) { return px4_posix_sockatmark(fd); }
PX4_POSIX_INLINE int socket(int domain, int type, int protocol) { return px4_posix_socket(domain, type, protocol); }

PX4_POSIX_INLINE int socketpair(int domain, int type, int protocol, int fds[2])
{
	return px4_posix_socketpair(domain, type, protocol, fds);
}

PX4_POSIX_INLINE_END

#endif // _WINSOCK2API_
