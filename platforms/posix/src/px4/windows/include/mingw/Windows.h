/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Libraries for Windows include <Windows.h>, but its name is <windows.h> where upper and lower case matter:
// when a program for Windows is built on Linux

#pragma once

#pragma GCC system_header // #include_next is an extension

#include_next <windows.h>
