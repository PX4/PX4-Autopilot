/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_windows.h
 *
 * What common/main.cpp needs on Windows besides the POSIX layer.
 */

#pragma once

#include <functional>
#include <string>

namespace px4_windows
{

/**
 * Runs a startup script. Windows has no /bin/sh, so PX4 has a shell of its own that runs in this process.
 * The environment variable PX4_SH can name another one, such as C:/Program Files/Git/usr/bin/sh.exe. (The one
 * in Git/bin starts bash without its POSIX mode, in which scripts have no aliases.)
 *
 * @param stop  the script ends when this returns true
 * @return the exit status of the script
 */
int run_startup_script(const std::string &script, int instance, const std::function<bool()> &stop);

} // namespace px4_windows
