/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file startup_script.h
 *
 * Runs a startup script inside of px4, with the shell in startup_shell/ and the commands of px4. Only a px4 for simulations
 * has it, every other one uses /bin/sh.
 */

#pragma once

#include <px4_platform_common/px4_config.h>

#include <functional>
#include <string>

namespace px4
{

#if defined(__PX4_WINDOWS) || defined(CONFIG_MODULES_SIMULATION_SIMULATOR_LINK)

/**
 * Where no /bin/sh can start the commands of px4, and for a simulation program that steps px4. Other processes take their
 * time, and they can outlive px4 and go on with the next one.
 */
bool uses_own_shell();

/**
 * Runs a startup script without another process.
 * The environment variable PX4_SH can name another shell, such as C:/Program Files/Git/usr/bin/sh.exe. (The one
 * in Git/bin starts bash without its POSIX mode, in which scripts have no aliases.)
 *
 * @param stop  the script ends when this returns true
 * @return the exit status of the script
 */
int run_startup_script(const std::string &script, int instance, const std::function<bool()> &stop);

#else

constexpr bool uses_own_shell() { return false; }
inline int run_startup_script(const std::string &, int, const std::function<bool()> &) { return -1; }

#endif

} // namespace px4
