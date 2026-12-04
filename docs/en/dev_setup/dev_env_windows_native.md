# Windows Native Toolchain (Experimental)

This page explains how to build PX4 SITL natively on Windows 10 or 11 and run it with [Gazebo](../sim_gazebo_gz/index.md) (Harmonic) or [SIH](../sim_sih/index.md).
No WSL, virtual machine or Cygwin is involved.

:::warning
This toolchain is experimental.
It has been tested on Windows 11 with the Gazebo `gz_x500` model and with SIH (`sihsim_quadx`).
Other targets may build, but have not been tested.
:::

## How It Works

- PX4's POSIX code is compiled with _clang_ for the MSVC ABI (`x86_64-pc-windows-msvc`), against the Visual Studio C++ standard library and the Windows SDK.
  This lets PX4 link against the Gazebo libraries, which conda-forge builds with MSVC.
- A POSIX compatibility layer (`platforms/posix/src/px4/windows`) maps threads, time, signals, sockets, files and serial settings onto Win32.
- Gazebo Harmonic, _clang_, _CMake_, _Ninja_ and Python come from one [conda-forge](https://conda-forge.org/) environment, which [Pixi](https://pixi.sh) creates from `Tools/setup/windows/pixi.toml`.
- PX4's startup scripts (`rcS`) run in the POSIX `sh` that comes with _Git for Windows_.
- `Tools/setup/windows/px4_windows.ps1` loads these environments and then builds or runs a target, like `make px4_sitl <target>` does on Linux.

## Requirements

- Windows 10 (version 1809 or later) or Windows 11, 64-bit (x64).
- [Visual Studio 2022](https://visualstudio.microsoft.com/) or [Build Tools for Visual Studio 2022](https://visualstudio.microsoft.com/visual-cpp-build-tools/), with the **Desktop development with C++** workload.
  PX4 uses its C++ standard library and the Windows SDK; the compiler comes from the Pixi environment.
- [Git for Windows](https://gitforwindows.org/).
- [Pixi](https://pixi.sh), for example installed with `winget install prefix-dev.pixi`.
- About 12 GB of free disk space: the Pixi environment takes about 5 GB, Pixi's package cache about as much again, and the build about 250 MB.
- A ground station, such as [QGroundControl](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html#windows).
  As on Linux, PX4 doesn't arm without one.

## Get the Source Code

Clone the repository into a short path, such as `C:\px4`:

```powershell
git clone https://github.com/PX4/PX4-Autopilot.git C:\px4
cd C:\px4
```

The build creates paths of up to about 175 characters below the source folder, and many Windows tools fail on paths longer than 260 characters.

The build fetches the Git submodules it needs by itself.
Cloning with `--recursive` also works, but downloads much more.

## Install the Toolchain

```powershell
.\Tools\setup\windows\px4_windows.ps1 install
```

This creates the Pixi environment in `Tools\setup\windows\.pixi`.
The first time, it downloads a few GB.

:::tip
If PowerShell refuses to run the script ("running scripts is disabled on this system"), allow local scripts for your user account:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

:::

## Build

```powershell
.\Tools\setup\windows\px4_windows.ps1 build
```

This configures and builds `build\px4_sitl_windows`.
The result is `build\px4_sitl_windows\bin\px4.exe`, plus a `px4-<command>.exe` hardlink to it for each PX4 command.

## Check That It Works

```powershell
.\Tools\setup\windows\px4_windows.ps1 test
```

This builds PX4 if needed, starts it with Gazebo (without the Gazebo window), and flies the x500.
It checks that PX4 starts, that the simulated sensors and clock run, that a ground station receives PX4's MAVLink messages, that the vehicle takes off and lands, and that PX4 and Gazebo exit afterwards.
It takes about a minute, prints `PASS` or `FAIL` for each check, and keeps the logs in `build\px4_sitl_windows\test`.

- `test sihsim_quadx` runs the same checks with SIH instead of Gazebo.
- `-Gui` shows the Gazebo window during the test.

:::tip
Close _QGroundControl_ before the test.
The test brings its own stand-in ground station, which needs UDP port 14550.
:::

## Run PX4 with Gazebo

1. Start _QGroundControl_.
1. Run:

   ```powershell
   .\Tools\setup\windows\px4_windows.ps1 run gz_x500
   ```

   This builds PX4 and the Gazebo plugins if needed, starts Gazebo with the default world, spawns the x500 quadcopter, and starts PX4 with its shell (`pxh>`).

1. At the `pxh>` prompt, enter `commander takeoff`.
   The vehicle climbs to 2.5 m and hovers.
   Enter `commander land` to land it.
1. Enter `shutdown` to stop PX4.
   Gazebo stops with it.

To start Gazebo without its window, set `HEADLESS` first:

```powershell
$env:HEADLESS = 1
```

## Run PX4 with SIH

SIH simulates the vehicle inside PX4, without Gazebo:

```powershell
.\Tools\setup\windows\px4_windows.ps1 run sihsim_quadx
```

## Send Commands from Another Terminal

While PX4 runs, each `px4-<command>.exe` sends its command to it.
Like `px4.exe`, these need the Gazebo libraries from the Pixi environment, so first load the environment into the terminal (note the leading `.`):

```powershell
. .\Tools\setup\windows\px4_windows.ps1 env
.\build\px4_sitl_windows\bin\px4-listener.exe vehicle_status
```

## Known Limitations

- Modules that don't build on Windows yet are disabled in `boards/px4/sitl/windows.px4board`: `uxrce_dds_client` (ROS 2), `zenoh`, `dyn` and `dyn_hello`.
  The startup script reports "command not found" for them, which is harmless.
- The Gazebo `OpticalFlowSystem` and `GstCameraSystem` plugins aren't built: they need OpenCV and GStreamer.
  Gazebo reports that it failed to load them, which is harmless for models that don't use them.
- Serial ports and the MAVLink shell are untested.

## Troubleshooting

| Message                                                                                             | Fix                                                                                                                           |
| --------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `Visual Studio 2022 (or Build Tools) with the "Desktop development with C++" workload is required.` | Install that workload with the Visual Studio Installer.                                                                       |
| `Git for Windows (sh.exe) was not found.`                                                           | Install Git for Windows, or set `PX4_SH` to the full path of a POSIX `sh.exe`.                                                |
| `pixi was not found.`                                                                               | Install Pixi, or set `PIXI_EXE` to the full path of `pixi.exe`.                                                               |
| A build error about a path that can't be found                                                      | Move the source to a shorter path, such as `C:\px4`.                                                                          |
| A dialog saying that `gz-transport13.dll` (or another DLL) was not found                            | Load the environment first: `. .\Tools\setup\windows\px4_windows.ps1 env`.                                                    |
| `DynamicFactory(): Unable to parse descriptor set`                                                  | Harmless: Gazebo's gz-msgs library prints it on Windows unless `GZ_MSGS_INSTALL_PREFIX` is set, which `px4_windows.ps1` does. |
| The `MAVLink` check of `test` is skipped                                                            | Another program, usually _QGroundControl_, uses UDP port 14550: close it.                                                     |

When reporting a problem, include the Windows version, the command you ran, and its complete output.
For `test`, also attach the folder whose path it printed (`build\px4_sitl_windows\test\<date>-<target>`).
