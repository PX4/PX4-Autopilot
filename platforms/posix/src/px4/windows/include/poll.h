/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file poll.h
 *
 * poll() for Windows. struct pollfd and the POLL* flags come from
 * <winsock2.h>, which defines them unconditionally. poll() accepts sockets
 * and C runtime descriptors (pipes, the console, files) in the same set.
 */

#pragma once

#include <px4_windows/winsdk.h>

typedef unsigned long nfds_t;

#ifdef __cplusplus
extern "C" {
#endif

int poll(struct pollfd *fds, nfds_t nfds, int timeout);

#ifdef __cplusplus
}
#endif
