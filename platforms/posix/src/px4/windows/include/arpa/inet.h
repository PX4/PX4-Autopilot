/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <netinet/in.h> // inet_ntoa(), inet_addr(), inet_pton() and inet_ntop() come from Winsock

#ifdef __cplusplus
extern "C" {
#endif

int inet_aton(const char *cp, struct in_addr *inp);

#ifdef __cplusplus
}
#endif
