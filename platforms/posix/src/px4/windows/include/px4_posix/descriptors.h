/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file descriptors.h
 *
 * What the headers for descriptors, sockets and terminals forward to. The types need no definition
 * here, so that the implementation can include this file next to the headers of Windows.
 */

#pragma once

#include <px4_posix/linkage.h>
#include <sys/types.h>

struct addrinfo;
struct hostent;
struct if_nameindex;
struct ifaddrs;
struct iovec;
struct msghdr;
struct netent;
struct pollfd;
struct protoent;
struct servent;
struct sockaddr;
struct termios;
struct timespec;
struct winsize;

PX4_POSIX_C_BEGIN

// <unistd.h>, <fcntl.h>, <sys/ioctl.h>, <sys/uio.h>
int px4_posix_close(int fd);
int px4_posix_dup(int fd);
int px4_posix_dup2(int fd, int wanted);
int px4_posix_dup3(int fd, int wanted, int flags);
int px4_posix_fcntl(int fd, int command, int argument);
int px4_posix_ioctl(int fd, unsigned long request, void *argument);
int px4_posix_isatty(int fd);
ssize_t px4_posix_read(int fd, void *buffer, size_t count);
ssize_t px4_posix_readv(int fd, const struct iovec *parts, int count);
char *px4_posix_ttyname(int fd);
int px4_posix_ttyname_r(int fd, char *name, size_t size);
ssize_t px4_posix_write(int fd, const void *buffer, size_t count);
ssize_t px4_posix_writev(int fd, const struct iovec *parts, int count);

// <poll.h>, <sys/select.h>
int px4_posix_poll(struct pollfd *entries, unsigned long count, int timeout_ms);
int px4_posix_ppoll(struct pollfd *entries, unsigned long count, const struct timespec *timeout, const sigset_t *mask);
int px4_posix_select(int count, uint64_t *readable, uint64_t *writable, uint64_t *exceptional,
		     const struct timespec *timeout, const sigset_t *mask);

// <termios.h>
int px4_posix_tcdrain(int fd);
int px4_posix_tcflow(int fd, int action);
int px4_posix_tcflush(int fd, int queue);
int px4_posix_tcgetattr(int fd, struct termios *attributes);
int px4_posix_tcgetwinsize(int fd, struct winsize *size);
int px4_posix_tcsendbreak(int fd, int duration);
int px4_posix_tcsetattr(int fd, int action, const struct termios *attributes);
int px4_posix_tcsetwinsize(int fd, const struct winsize *size);

// <sys/socket.h>. Lengths are socklen_t
int px4_posix_accept(int fd, struct sockaddr *address, unsigned int *length, int flags);
int px4_posix_bind(int fd, const struct sockaddr *address, unsigned int length);
int px4_posix_connect(int fd, const struct sockaddr *address, unsigned int length);
int px4_posix_getpeername(int fd, struct sockaddr *address, unsigned int *length);
int px4_posix_getsockname(int fd, struct sockaddr *address, unsigned int *length);
int px4_posix_getsockopt(int fd, int level, int name, void *value, unsigned int *length);
int px4_posix_listen(int fd, int backlog);
ssize_t px4_posix_recvfrom(int fd, void *buffer, size_t count, int flags, struct sockaddr *address, unsigned int *length);
ssize_t px4_posix_recvmsg(int fd, struct msghdr *message, int flags);
ssize_t px4_posix_sendto(int fd, const void *buffer, size_t count, int flags,
			 const struct sockaddr *address, unsigned int length);
ssize_t px4_posix_sendmsg(int fd, const struct msghdr *message, int flags);
int px4_posix_setsockopt(int fd, int level, int name, const void *value, unsigned int length);
int px4_posix_shutdown(int fd, int how);
int px4_posix_sockatmark(int fd);
int px4_posix_socket(int domain, int type, int protocol);
int px4_posix_socketpair(int domain, int type, int protocol, int fds[2]);

// <arpa/inet.h>. IPv4 addresses are in network byte order
int px4_posix_inet_aton(const char *text, uint32_t *address);
char *px4_posix_inet_ntoa(uint32_t address);
const char *px4_posix_inet_ntop(int family, const void *address, char *buffer, unsigned int size);
int px4_posix_inet_pton(int family, const char *text, void *address);

// <netdb.h>
enum { PX4_POSIX_HOSTS, PX4_POSIX_NETWORKS, PX4_POSIX_PROTOCOLS, PX4_POSIX_SERVICES };

void px4_posix_freeaddrinfo(struct addrinfo *list);
const char *px4_posix_gai_strerror(int error);
int px4_posix_getaddrinfo(const char *host, const char *service, const struct addrinfo *hints, struct addrinfo **list);
struct hostent *px4_posix_gethostbyname(const char *name);
struct hostent *px4_posix_gethostent(void);
struct netent *px4_posix_getnetbyaddr(uint32_t number, int family);
struct netent *px4_posix_getnetbyname(const char *name);
struct netent *px4_posix_getnetent(void);
int px4_posix_getnameinfo(const struct sockaddr *address, unsigned int length, char *host, unsigned int host_size,
			  char *service, unsigned int service_size, int flags);
struct protoent *px4_posix_getprotobyname(const char *name);
struct protoent *px4_posix_getprotobynumber(int number);
struct protoent *px4_posix_getprotoent(void);
struct servent *px4_posix_getservbyname(const char *name, const char *protocol);
struct servent *px4_posix_getservbyport(int port, const char *protocol);
struct servent *px4_posix_getservent(void);
int *px4_posix_h_errno(void);
void px4_posix_rewind_list(int list);

// <net/if.h>, <ifaddrs.h>
void px4_posix_freeifaddrs(struct ifaddrs *list);
int px4_posix_getifaddrs(struct ifaddrs **list);
void px4_posix_if_freenameindex(struct if_nameindex *list);
char *px4_posix_if_indextoname(unsigned int index, char *name);
struct if_nameindex *px4_posix_if_nameindex(void);
unsigned int px4_posix_if_nametoindex(const char *name);

PX4_POSIX_C_END
