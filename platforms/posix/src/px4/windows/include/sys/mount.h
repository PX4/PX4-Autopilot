/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** @file mount.h <sys/mount.h>: has statfs() on macOS. mount() and umount() do not exist on Windows. */

#pragma once

#include <sys/statfs.h>
