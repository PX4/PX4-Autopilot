# Maintaining Windows Native Support

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

This topic is for PX4 contributors.
It explains what your changes mean for Windows, what to do if a Windows job fails, and how to change and test the Windows code.

You do not need a Windows computer: CI builds `px4.exe` and flies it, and you can [do the same on Linux](#linux).

To use PX4 on Windows, see [Windows Native Development Environment](../dev_setup/dev_env_windows_native.md) instead.

## Windows Requirements by Type of Change

| What you change                                       | What to do for Windows                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Modules, libraries, drivers, messages, parameters     | Nothing. CI builds `px4.exe` with your change on Linux, and flies it with [Wine](#linux).<br>If this fails, see [Fixing a Failed Windows Job](#ci_failure).                                                                                                                                                                                                                                                                                                                                  |
| The POSIX platform, or the build system               | Nothing. CI also builds PX4 with all compilers on Windows, and flies it there.                                                                                                                                                                                                                                                                                                                                                                                                               |
| Startup scripts (`ROMFS/px4fmu_common/init.d-posix/`) | On Windows a shell inside PX4 runs these scripts, with [some limits](#startup_shell).<br>Use only the POSIX commands in [builtins.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/common/startup_shell/builtins.cpp) and the programs in [programs.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/common/startup_shell/programs.cpp), such as `awk`, `grep` and `sed`.<br>A unit test checks this on Linux too, and it has to pass. |
| Windows code                                          | Follow the [rules](#rules), and [run the tests](#tests).                                                                                                                                                                                                                                                                                                                                                                                                                                     |

## Startup Shell Limits {#startup_shell}

On Windows, PX4 runs the startup scripts in `ROMFS/px4fmu_common/init.d-posix/` with its own shell.
It runs the commands used by PX4, including a subset of the options and expressions in `awk`, `grep` and `sed`.

The shell rejects scripts that use the following features.

- Job control (`set -m`), `wait` with a process ID, and signal handlers (`trap`).
- `exec`, `getopts`, `readonly`, `umask` and `command -v`.
- `CDPATH`, `~user`, `$LINENO`, `$'…'` and redirections with file descriptors above 9.
- Running a shell script as a separate program.
  Use `. filename` to run it in the current shell.

The [shell tests](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/common/startup_shell/test/constructs.txt) give examples in the order of the POSIX shell specification.
Search for `==> refused` to find scripts the shell rejects.
For a local script that needs other features, set [`PX4_SH`](#architecture) to the path of an external shell.

## Fixing a Failed Windows Job {#ci_failure}

A failed Windows job does not stop your pull request from being merged, and you are not expected to learn Windows programming.

1. Open the failed job and find the first line that contains `error`.
   Later errors are often caused by the first one.
2. Look for the message in the table below, and fix the code.
3. Push the fix.
   To check it first, [build px4.exe on Linux](#linux).

If this does not help, ask for help in the pull request.
The contact for questions about Windows is Matthias Grob ([@MaEtUgR](https://github.com/MaEtUgR)).

| Message                                                                                                                                                                       | Cause and fix                                                                                                                                                         |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Segmentation fault: exception 0xc0000005 at px4.exe+0x12ab34`                                                                                                                | PX4 has crashed. The number is the place in `px4.exe`: [find the line](#crash).                                                                                       |
| `cast from 'void*' to 'long unsigned int' loses precision`                                                                                                                    | On Windows `long` has 32 bits, even in 64-bit programs.<br>Use `uintptr_t` for a number that holds a pointer.                                                         |
| `format '%lu' expects argument of type 'long unsigned int', but argument 2 has type 'uint64_t'`                                                                               | `long` has 32 bits on Windows, and `uint64_t` has 64.<br>Use the macros of `<inttypes.h>`: `"%" PRIu64`.                                                              |
| `error C2131: expression did not evaluate to a constant`                                                                                                                      | Visual C++ does not support arrays with a size that is only known when the program runs.<br>Use a constant maximum size, and check that the size you need fits in it. |
| `warning C5101: use of preprocessor directive in function-like macro argument list is undefined behavior`                                                                     | There is an `#if` inside `DEFINE_PARAMETERS()`.<br>Use [PARAMS_IF()](../advanced/parameters_and_configurations.md#c-api) instead.                                     |
| `error C2143` at `case 1 ... 5:`<br>`error C3861: 'typeof': identifier not found`                                                                                             | These are extensions of GCC and Clang.<br>Write one `case` for each value, and use `decltype()`.                                                                      |
| `fatal error: <name>.h: No such file or directory`<br>`error C1083: Cannot open include file`<br>`'<name>' was not declared`<br>`error C3861: '<name>': identifier not found` | PX4 does not provide this POSIX header or function on Windows.<br>See [POSIX Interfaces](#posix_interfaces).                                                          |
| `No autopilot found within 25 s`                                                                                                                                              | PX4 did not start, or it ended early.<br>The reason is in the PX4 output above this message.                                                                          |
| `The action 'Use PX4 from a second window' has timed out`                                                                                                                     | A command such as `px4-commander.exe` does not reach PX4 (`error connecting to socket` is above it), or PX4 does not end (`Exiting NOW.` is above it).                |
| `px4 exited with 3221225781` or `3221225785`                                                                                                                                  | `px4.exe` needs a DLL that other computers do not have.<br>Link this library statically.                                                                              |

## Building px4.exe on Linux {#linux}

The _MinGW-w64_ compiler creates Windows executables on Linux, and _Wine_ runs them.

1. Install the compiler (Ubuntu 24.04):

   ```sh
   sudo apt install g++-mingw-w64-x86-64-posix
   ```

2. Install [Wine](https://gitlab.winehq.org/wine/wine/-/wikis/Debian-Ubuntu) 10 or later from WineHQ, because the version in Ubuntu 24.04 is too old.
3. Build PX4 and start it:

   ```sh
   make px4_sitl_mingw
   PX4_SIM_MODEL=sihsim_quadx wine build/px4_sitl_mingw/bin/px4.exe
   ```

To run the [flight tests](../test_and_ci/integration_testing_mavsdk.md) with it, add `--build-dir build/px4_sitl_mingw` to their command.

This finds most errors, but not those of Visual C++.

### Finding the Line of a Crash {#crash}

If PX4 crashes, `px4.exe` prints the place, for example `px4.exe+0x12ab34`.
This command shows the line in the source code.
Replace `0x12ab34` with your number:

```sh
x86_64-w64-mingw32-addr2line -e build/px4_sitl_mingw/bin/px4.exe $(printf %x $((0x140000000 + 0x12ab34)))
```

The number is only right for the same `px4.exe`, so repeat a crash from CI with your own build first.

## How PX4 Runs on Windows {#architecture}

Windows is not a separate PX4 platform.
PX4 uses its POSIX platform ([platforms/posix](https://github.com/PX4/PX4-Autopilot/tree/main/platforms/posix)), as on Linux and macOS.
The _Windows POSIX layer_ provides the POSIX functions that Windows does not have:

![Diagram with four levels. PX4 modules and the POSIX platform are shared by all systems. Below them, Linux and macOS use their C library, and Windows uses the Windows POSIX layer, which is the part written for Windows](../../assets/toolchain/windows_native/windows_posix_layer.svg)

The [README of the layer](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/windows/README.md) explains how it works, where to find what, and the rules for its code.

- The clock, the scheduler and SIH are the same code as on Linux, and run in lockstep.
- The startup scripts run in a shell that is part of PX4.
  To use another one, set `PX4_SH` to its path, for example `C:\Program Files\Git\usr\bin\sh.exe` (the `sh.exe` in `Git\bin` does not work).
- `px4-commander.exe` and the other `px4-<command>.exe` files are hard links to `px4.exe`.
  They send the command to the running PX4 through a pipe that only the same user can open.

### Directories {#directories}

| Path                                            | Content                                                                              |
| ----------------------------------------------- | ------------------------------------------------------------------------------------ |
| `platforms/posix/src/px4/windows/`              | Windows POSIX layer, and what `px4.exe` needs besides it                             |
| `platforms/posix/src/px4/common/startup_shell/` | Shell for the startup scripts                                                        |
| `platforms/posix/cmake/windows*.cmake`          | Compiler and linker options                                                          |
| `platforms/posix/test/conformance/`             | POSIX conformance tests for Linux, macOS and Windows                                 |
| `Tools/setup/windows/`                          | List of the tools that [Pixi](https://pixi.prefix.dev/latest/installation/) installs |
| `.github/workflows/compile_windows.yml`         | CI jobs                                                                              |

### Rules for Windows Code {#rules}

- Keep Windows code in these directories.
  If shared code has to differ on Windows, use `#if defined(__PX4_WINDOWS)` and explain the reason in a comment.
- A change for Windows must not change what PX4 does on Linux, macOS or NuttX.
- If a compiler rejects shared code, use standard C or C++ that all compilers accept.

## POSIX Interfaces {#posix_interfaces}

Some POSIX functions behave differently on Windows.
These are the differences that matter most for PX4:

| Interface                       | On Windows                                                                                                                                                                                                                                 |
| ------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `pthread_kill()`                | The signal handler runs when the thread next calls a function that can wait.                                                                                                                                                               |
| `kill()`                        | Other processes only accept `SIGKILL` and `SIGTERM`, and both end them at once.                                                                                                                                                            |
| `SIGPIPE`, `SIGCHLD`            | Windows never sends these signals.<br>Look for the error `EPIPE`, and use `waitpid()`.                                                                                                                                                     |
| `socket()` with `AF_UNIX`       | Only `SOCK_STREAM` is supported.                                                                                                                                                                                                           |
| `open()`, `mkdir()`, `rename()` | `/` separates names, as on Linux. Only a full Windows path can have `\`, such as `C:\Users\me\x.bson`.<br>Names cannot contain `:`, `?`, `*`, `<`, `>`, `\|` or `"`, and names that differ only in upper and lower case are the same file. |
| `symlink()`                     | A link to a file needs administrator rights, or the _Developer Mode_ of Windows.<br>A link to a directory always works.                                                                                                                    |
| `chmod()`, `umask()`            | Only the permission to write is kept.                                                                                                                                                                                                      |

[known_limits.h](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/test/conformance/known_limits.h) lists more of them, each with its reason.

Windows does not support these interfaces at all, so code that uses them does not compile:

| Interface                                         | Use instead                                                               |
| ------------------------------------------------- | ------------------------------------------------------------------------- |
| `fork()`, `exec*()`, `daemon()`                   | `px4_task_spawn_cmd()` for a task, or `posix_spawn()` for another program |
| `alarm()`                                         | `hrt_call_after()` or `timer_create()`                                    |
| `mkfifo()`, `mknod()`                             | An `AF_UNIX` socket                                                       |
| `sem_open()`, `PTHREAD_PROCESS_SHARED`            | An `AF_UNIX` socket, if two processes have to work together               |
| `mlockall()`, `setuid()`, `setsid()`, `setpgid()` | There is no replacement                                                   |

[absent.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/test/conformance/absent.cpp) lists all of them.

### Adding a POSIX Interface {#add_interface}

1. Add tests for the function to the [conformance tests](#tests), for success and for every error that POSIX describes.
2. Run the tests on Linux.
   They must pass there, which shows that the tests are correct.
3. Add the function to the layer.
   Its [README](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/windows/README.md) explains where a function belongs.
4. Run the tests on Windows, for example by pushing your branch, so that CI runs them.
   Tests [with Wine](#linux) are faster, but Wine does not behave like Windows in every detail.

If Windows supports only a part of what POSIX describes, add the difference to `known_limits.h`.
If it does not support the function at all, do not declare it, and add it to `absent.cpp`.

## Running the Tests {#tests}

The [POSIX conformance tests](../test_and_ci/unit_tests.md#posix_conformance) compare the Windows POSIX layer with the behaviour that POSIX describes.
Run them in the [PX4 environment](../dev_setup/dev_env_windows_native.md#environment), with the same commands as on Linux.

The [MAVSDK integration tests](../test_and_ci/integration_testing_mavsdk.md) fly PX4 on Windows and with Wine too.

In CI, the [Windows workflow](https://github.com/PX4/PX4-Autopilot/blob/main/.github/workflows/compile_windows.yml) builds `px4.exe` on Linux for each pull request that changes PX4 code, and flies it with Wine.
If the pull request changes the POSIX platform or the build system, the workflow also builds PX4 with each compiler on Windows, runs the conformance tests, and flies on both systems.
It does the same on `main`, and every Monday with all flight tests, PX4's unit tests, and the newest version of Wine.
Maintainers can run all flight tests for any branch: select **Actions > Windows build > Run workflow**.

The workflow sets PX4 up with the same commands as the [setup guide](../dev_setup/dev_env_windows_native.md), so change them in both places.

## Updating the Toolchain {#toolchain}

Everybody gets the versions of the compiler and the tools that are in `Tools/setup/windows/pixi.lock`.
To update them, install [Pixi](https://pixi.prefix.dev/latest/installation/) (on any system), and run:

```sh
pixi update -m Tools/setup/windows
```
