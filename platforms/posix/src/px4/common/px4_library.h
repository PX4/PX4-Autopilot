/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_library.h
 *
 * PX4 SITL as a library, for systems on which a program cannot start another one, such as iOS. Everywhere else a px4 for
 * each vehicle is the better way: this library runs one vehicle, once for each process, and a crash is that of the program.
 *
 * The program is the simulator. It steps PX4 with the turns that link_protocol.hpp describes, in function calls in place
 * of a socket. PX4 runs in threads of its own and uses the working folder and the output of the program. They run until the
 * program ends, so the library must not be unloaded.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Boot PX4. It can be started once.
 * @param argv as for the program px4: -d -i <instance> -w <folder> <etc>. px4-alias.sh is in the folder of argv[0]
 * @param environment what PX4 gets in place of the variables of the program: "PX4_SIM_MODEL=none_iris" and so on, then nullptr.
 *        Nobody needs the two lists after the call
 * @return 0 when PX4 waits for the first turn, otherwise the exit code of px4
 */
int px4_sitl_start(int argc, char **argv, char **environment);

/**
 * Hand a turn to PX4 and wait for the answer. From any thread, one at a time.
 * @param size of the turn, 0 to get the greeting
 * @param answer stays valid until the next call
 * @return 0, or -1 when PX4 does not run: it has not been started, or it has ended
 */
int px4_sitl_exchange(const uint8_t *turn, size_t size, const uint8_t **answer, size_t *answer_size);

/**
 * Stop PX4 for good: nobody in the network reaches it any more, and it completes its log file (but for a PX4 that the command
 * `shutdown` has ended). A PX4 that has ended by itself needs this too, because its threads go on to receive.
 * @param timeout_ms of the wall clock, -1: no limit
 * @return 0, or -1 if PX4 still works with files in the folder of the vehicle then. Another call goes on with it
 */
int px4_sitl_stop(int timeout_ms);

/**
 * Be px4 in a process that has no program file for it, such as a service of an Android app. The process belongs to PX4 and
 * ends with it, so this does not return while PX4 runs: call it in a thread that has nothing else to do. PX4_SIM_FD in
 * `environment` names the connection to the program.
 * @return the exit code, if px4 cannot start
 */
int px4_sitl_run(int argc, char **argv, char **environment);

#ifdef __cplusplus
}
#endif
