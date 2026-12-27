/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file tcp.h
 *
 * <netinet/tcp.h>: options of the level IPPROTO_TCP, with the values of Winsock.
 */

#pragma once

#ifndef _WINSOCK2API_

#define TCP_NODELAY   1
#define TCP_KEEPIDLE  3  // seconds without data before the first probe
#define TCP_MAXSEG    4
#define TCP_KEEPCNT   16 // probes without an answer before the connection is dropped
#define TCP_KEEPINTVL 17 // seconds between two probes

#endif
