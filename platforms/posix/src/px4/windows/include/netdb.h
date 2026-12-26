/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file netdb.h
 *
 * <netdb.h>: names of hosts, services and protocols. Windows looks them up, and names are UTF-8.
 */

#pragma once

#include <netinet/in.h>
#include <sys/socket.h>

#ifndef _WINSOCK2API_

struct addrinfo {
	int ai_flags;
	int ai_family;
	int ai_socktype;
	int ai_protocol;
	socklen_t ai_addrlen;
	struct sockaddr *ai_addr;
	char *ai_canonname;
	struct addrinfo *ai_next;
};

struct hostent {
	char *h_name;
	char **h_aliases;
	int h_addrtype;
	int h_length;
	char **h_addr_list;
};

#define h_addr h_addr_list[0]

struct netent {
	char *n_name;
	char **n_aliases;
	int n_addrtype;
	uint32_t n_net;
};

struct protoent {
	char *p_name;
	char **p_aliases;
	int p_proto;
};

struct servent {
	char *s_name;
	char **s_aliases;
	int s_port; ///< in network byte order
	char *s_proto;
};

#define IPPORT_RESERVED 1024

#define AI_PASSIVE     0x0001
#define AI_CANONNAME   0x0002
#define AI_NUMERICHOST 0x0004
#define AI_NUMERICSERV 0x0008
#define AI_ALL         0x0100
#define AI_ADDRCONFIG  0x0400
#define AI_V4MAPPED    0x0800

#define NI_NOFQDN       0x01
#define NI_NUMERICHOST  0x02
#define NI_NAMEREQD     0x04
#define NI_NUMERICSERV  0x08
#define NI_DGRAM        0x10
#define NI_NUMERICSCOPE 0x20

#define NI_MAXHOST 1025
#define NI_MAXSERV 32

#define EAI_AGAIN    1
#define EAI_BADFLAGS 2
#define EAI_FAIL     3
#define EAI_FAMILY   4
#define EAI_MEMORY   5
#define EAI_NONAME   6
#define EAI_OVERFLOW 7
#define EAI_SERVICE  8
#define EAI_SOCKTYPE 9
#define EAI_SYSTEM   10

// For gethostbyname()
#define HOST_NOT_FOUND 1
#define TRY_AGAIN      2
#define NO_RECOVERY    3
#define NO_DATA        4

#define h_errno (*px4_posix_h_errno())

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE void freeaddrinfo(struct addrinfo *list) { px4_posix_freeaddrinfo(list); }
PX4_POSIX_INLINE const char *gai_strerror(int error) { return px4_posix_gai_strerror(error); }

PX4_POSIX_INLINE int getaddrinfo(const char *host, const char *service, const struct addrinfo *hints, struct addrinfo **list)
{
	return px4_posix_getaddrinfo(host, service, hints, list);
}

PX4_POSIX_INLINE int getnameinfo(const struct sockaddr *address, socklen_t length, char *host, socklen_t host_size,
				 char *service, socklen_t service_size, int flags)
{
	return px4_posix_getnameinfo(address, length, host, host_size, service, service_size, flags);
}

// The results are valid until the next call in the same thread. Each thread goes through the lists on
// its own, and no file stays open, whatever the argument of sethostent() and the others says
PX4_POSIX_INLINE void endhostent(void) { px4_posix_rewind_list(PX4_POSIX_HOSTS); }
PX4_POSIX_INLINE void endnetent(void) { px4_posix_rewind_list(PX4_POSIX_NETWORKS); }
PX4_POSIX_INLINE void endprotoent(void) { px4_posix_rewind_list(PX4_POSIX_PROTOCOLS); }
PX4_POSIX_INLINE void endservent(void) { px4_posix_rewind_list(PX4_POSIX_SERVICES); }
PX4_POSIX_INLINE struct hostent *gethostbyname(const char *name) { return px4_posix_gethostbyname(name); }
PX4_POSIX_INLINE struct hostent *gethostent(void) { return px4_posix_gethostent(); }
PX4_POSIX_INLINE struct netent *getnetbyaddr(uint32_t number, int family) { return px4_posix_getnetbyaddr(number, family); }
PX4_POSIX_INLINE struct netent *getnetbyname(const char *name) { return px4_posix_getnetbyname(name); }
PX4_POSIX_INLINE struct netent *getnetent(void) { return px4_posix_getnetent(); }
PX4_POSIX_INLINE struct protoent *getprotobyname(const char *name) { return px4_posix_getprotobyname(name); }
PX4_POSIX_INLINE struct protoent *getprotobynumber(int number) { return px4_posix_getprotobynumber(number); }
PX4_POSIX_INLINE struct protoent *getprotoent(void) { return px4_posix_getprotoent(); }
PX4_POSIX_INLINE struct servent *getservent(void) { return px4_posix_getservent(); }
PX4_POSIX_INLINE void sethostent(int stay_open) { (void)stay_open; px4_posix_rewind_list(PX4_POSIX_HOSTS); }
PX4_POSIX_INLINE void setnetent(int stay_open) { (void)stay_open; px4_posix_rewind_list(PX4_POSIX_NETWORKS); }
PX4_POSIX_INLINE void setprotoent(int stay_open) { (void)stay_open; px4_posix_rewind_list(PX4_POSIX_PROTOCOLS); }
PX4_POSIX_INLINE void setservent(int stay_open) { (void)stay_open; px4_posix_rewind_list(PX4_POSIX_SERVICES); }

PX4_POSIX_INLINE struct servent *getservbyname(const char *name, const char *protocol)
{
	return px4_posix_getservbyname(name, protocol);
}

/** `port` is in network byte order. */
PX4_POSIX_INLINE struct servent *getservbyport(int port, const char *protocol)
{
	return px4_posix_getservbyport(port, protocol);
}

PX4_POSIX_INLINE_END

#endif // _WINSOCK2API_
