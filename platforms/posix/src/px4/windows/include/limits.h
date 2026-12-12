/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include_next <limits.h>

#ifndef PATH_MAX
#define PATH_MAX 1024
#endif

#ifndef NAME_MAX
#define NAME_MAX 255
#endif

#ifndef SSIZE_MAX
#define SSIZE_MAX LLONG_MAX
#endif

#ifndef IOV_MAX
#define IOV_MAX 1024
#endif
