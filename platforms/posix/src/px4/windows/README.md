# POSIX Layer for Windows

PX4's POSIX platform (`platforms/posix`) needs functions that Windows does not have: threads, sockets and files behind one kind of descriptor, `poll()`, signals, serial ports. This directory provides them for GCC (MinGW-w64), Clang and Visual C++, on Windows and with Wine. It is not compiled for any other system, and `include/` and `posix/` do not use the rest of PX4.

## How a Call Gets Here

`#include <poll.h>` finds `include/poll.h`, because `include/` comes first in the include path (`px4_windows_add_flags()` in `platforms/posix/cmake/windows.cmake`). `poll()` is an inline function there that calls `px4_posix_poll()` in `posix/poll.cpp`. The prefix keeps it apart from the function with the same name in the C runtime or in Winsock, see `include/px4_posix/linkage.h`. Functions that only POSIX has, such as `pthread_create()`, need no prefix.

## Where to Find What

| Header | Source in `posix/` |
| --- | --- |
| `unistd.h`, `fcntl.h`, `sys/ioctl.h`, `sys/uio.h` | `descriptor.cpp`: the table of descriptors, `read()`, `write()`, `close()`, `dup2()`<br>`file.cpp`: `open()`, `lseek()`, `fsync()`<br>`filesystem.cpp`: `unlink()`, `rename()`, `symlink()`<br>`path.cpp`: `chdir()`, `getcwd()`, `realpath()`<br>`pipe.cpp`: `pipe()`<br>`file_lock.cpp`: the locks of `fcntl()`, `flock()`<br>`sysconf.cpp`: `sysconf()`, `uname()` |
| `stdio.h` | `stream.cpp`, `format.cpp` (`printf()`), `scan.cpp` (`scanf()`) |
| `sys/stat.h`, `sys/statvfs.h`, `dirent.h` | `filesystem.cpp`, `directory.cpp` |
| `sys/socket.h`, `sys/un.h` | `socket.cpp`: what all sockets have in common<br>`internet_socket.cpp`: Winsock<br>`unix_socket.cpp`: `AF_UNIX` on named pipes, for the `px4-<command>` clients |
| `netdb.h`, `arpa/inet.h` | `netdb.cpp`, `netdb_files.cpp` (`gethostbyname()` and the lists of Windows, such as its hosts file) |
| `net/if.h`, `ifaddrs.h` | `net_interface.cpp`, `network.cpp` |
| `poll.h`, `sys/select.h` | `poll.cpp` |
| `termios.h` | `terminal.cpp`, `serial.cpp`, `console.cpp` |
| `pthread.h`, `sched.h` | `thread.cpp`, `sync.cpp` (mutexes, condition variables) |
| `semaphore.h` | `sync.cpp` |
| `signal.h` | `signal.cpp` |
| `time.h`, `sys/time.h`, `sys/resource.h` | `clock.cpp`, `calendar.cpp` (`strftime()`, time zones), `timer.cpp` |
| `stdlib.h`, `string.h`, `libgen.h`, `getopt.h`, `syslog.h` | `libc.cpp`, `environment.cpp` (`getenv()`), `aligned_memory.cpp` |
| `spawn.h`, `sys/wait.h` | `process.cpp`, also `system()` and `popen()` |
| `dlfcn.h`, `sys/mman.h`, `pwd.h`, `grp.h`, `glob.h`, `fnmatch.h` | `dlfcn.cpp`, `mman.cpp`, `pwd.cpp`, `fnmatch.cpp` |

`px4/` has the few things that only `px4.exe` needs: its `main()` and the startup script. `gnu_extensions.h` gives Visual C++ the extensions of GCC that PX4 uses.

## Read This First

The comments at the top of these files explain the design:

1. `posix/descriptor.h`: what a descriptor is, how long its object lives, and why no function of an object blocks.
2. `posix/wait.h`: the one function in which a thread blocks, and how a signal or `pthread_cancel()` ends that.
3. `posix/sync.cpp` and `posix/thread.cpp`: how threads sleep and wake up, and how they end.
4. `posix/path.h`: how a POSIX path becomes one of Windows, and what `/tmp` is.

What Windows cannot do is in the comment at the top of the header.

## Rules for Changes

- Do what POSIX says, including the return value and `errno`. Set `errno` with the functions in `posix/error.h`.
- Block only in `wait_for()`.
- Do not declare what Windows cannot do. Code that uses it then does not compile, which is better than a function that does nothing.
- Look for Wine (`is_wine()`) only where it behaves differently from Windows, and describe the difference in a comment.

How to build and test without a Windows computer: [Maintaining Windows Native Support](https://docs.px4.io/main/en/dev_setup/dev_env_windows_native_maintenance).
