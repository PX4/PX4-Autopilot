/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// See <cstdlib> in this directory

#pragma once

#pragma GCC system_header // #include_next is an extension

#include <stdlib.h>

#include_next <bits/std_abs.h>

using std::abs; // the <stdlib.h> of GCC has the overloads for other types in the global namespace too
