# Windows Native Toolchain (Experimental)

This page explains how to build PX4 SITL natively on Windows 10 or 11 and run it with [Gazebo](../sim_gazebo_gz/index.md) (Harmonic) or [SIH](../sim_sih/index.md).
No WSL, virtual machine or Cygwin is involved.

:::warning
This toolchain is experimental.
It has been tested on Windows 11 with the Gazebo `gz_x500` model and with SIH (`sihsim_quadx`), and CI tests both on Windows Server 2022.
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
A path with characters that aren't ASCII, such as `ë` or `ł`, needs Windows 10 version 1903 or later.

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
- `-SpeedFactor <n>` runs the test [faster than real time](#run-faster-than-real-time).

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

   This builds PX4 and the Gazebo plugins if needed, starts Gazebo with the default world and the x500 quadcopter, and starts PX4 with its shell (`pxh>`).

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

## Run Faster than Real Time

As on Linux, the simulation can run faster (or slower) than real time: set `PX4_SIM_SPEED_FACTOR` (see [Run Simulation Faster than Realtime](../simulation/index.md#simulation_speed)), or give `-SpeedFactor` to `run` or `test`:

```powershell
.\Tools\setup\windows\px4_windows.ps1 run sihsim_quadx -SpeedFactor 10
```

How fast it can run depends on the computer.
On a laptop with an Intel Core i5-12500H, SIH passed `test` at 20 times real time.
Gazebo (`gz_x500`) passed at 10 times, but its clock reached only about 8 times real time.

## Run Several Vehicles

On Linux, each additional PX4 instance spawns its vehicle into the running Gazebo (see [Multi-Vehicle Simulation](../sim_gazebo_gz/multi_vehicle_simulation.md)).
On Windows, a vehicle spawned into a running Gazebo often crashes Gazebo (see [Known Limitations](#known-limitations)).
Instead, put all the vehicles into the world file, and start each PX4 instance so that it attaches to its vehicle:

1. Copy `Tools\simulation\gz\worlds\default.sdf` to a new file in the same folder, such as `two_x500.sdf`.
1. In the copy, give the world the name of the file: `<world name="two_x500">`.
1. Just before `</world>`, add the vehicles, each with its own name and position:

   ```xml
   <include><name>x500_0</name><uri>model://x500</uri><pose>0 0 0 0 0 0</pose></include>
   <include><name>x500_1</name><uri>model://x500</uri><pose>0 1 0 0 0 0</pose></include>
   ```

1. In a terminal, start the first instance, which also starts Gazebo:

   ```powershell
   . .\Tools\setup\windows\px4_windows.ps1 env
   $env:GZ_IP = '127.0.0.1'
   $env:PX4_SYS_AUTOSTART = 4001
   $env:PX4_GZ_WORLD = 'two_x500'
   $env:PX4_GZ_MODEL_NAME = 'x500_0'
   .\build\px4_sitl_windows\bin\px4.exe -i 0
   ```

1. In a second terminal, start the second instance the same way, but with `$env:PX4_GZ_MODEL_NAME = 'x500_1'` and `-i 1`.

As on Linux, each instance has its own MAVLink system ID (the instance number plus one) and its own UDP ports.

## Send Commands from Another Terminal

While PX4 runs, each `px4-<command>.exe` sends its command to it.
Like `px4.exe`, these need the Gazebo libraries from the Pixi environment, so first load the environment into the terminal (note the leading `.`):

```powershell
. .\Tools\setup\windows\px4_windows.ps1 env
.\build\px4_sitl_windows\bin\px4-listener.exe vehicle_status
```

## Use ROS 2

PX4 starts the [uXRCE-DDS](../middleware/uxrce_dds.md) client by default, which connects over UDP to a Micro XRCE-DDS Agent on port 8888 of the same computer.
The agent and ROS 2 can run natively on Windows too.
This was tested with ROS 2 Jazzy from [RoboStack](https://robostack.github.io/), which installs with Pixi, and the agent v2.4.3 built against the Fast DDS that comes with it:

1. In a new folder, such as `C:\ros2`, create a file named `pixi.toml` with this content:

   ```toml
   [workspace]
   name = "ros2"
   channels = ["robostack-jazzy", "conda-forge"]
   platforms = ["win-64"]

   [dependencies]
   ros-jazzy-ros-core = "*"
   colcon-common-extensions = "*"
   cmake = "*"
   ninja = "*"
   vs2022_win-64 = "*"
   ```

1. In that folder, install ROS 2 and build the agent:

   ```powershell
   pixi install
   git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git agent
   (Get-Content agent/include/uxr/agent/utils/Time.hpp) -replace 'high_resolution_clock', 'system_clock' | Set-Content agent/include/uxr/agent/utils/Time.hpp
   $env:CXXFLAGS = '/DNOMINMAX'
   pixi run cmake -S agent -B agent/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON -DUAGENT_P2P_PROFILE=OFF -DUAGENT_LOGGER_PROFILE=OFF
   pixi run cmake --build agent/build
   ```

   The third line makes the agent use the system clock, as it does on Linux.
   The clock it uses otherwise counts from the start of Windows, so the timestamps of PX4's messages in ROS 2 wouldn't match ROS 2's time.
   The build leaves out two parts of the agent.
   PX4 doesn't use its P2P profile (`UAGENT_P2P_PROFILE=OFF`), which would need the XRCE-DDS client library.
   Its logging doesn't compile against the newer `fmt` library of RoboStack (`UAGENT_LOGGER_PROFILE=OFF`), so the agent prints nothing.

1. Build `px4_msgs` with the messages of your PX4 source (here `C:\px4`):

   ```powershell
   git clone --depth 1 https://github.com/PX4/px4_msgs.git ws/src/px4_msgs
   Remove-Item ws/src/px4_msgs/msg/*.msg, ws/src/px4_msgs/srv/*.srv
   Copy-Item C:\px4\msg\*.msg, C:\px4\msg\versioned\*.msg ws/src/px4_msgs/msg
   Copy-Item C:\px4\srv\*.srv ws/src/px4_msgs/srv
   pixi run colcon build --base-paths ws/src --build-base ws/build --install-base ws/install --merge-install --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
   ```

1. Add these lines to the end of `pixi.toml`, so that `pixi run` and `pixi shell` also load `px4_msgs`:

   ```toml
   [activation]
   scripts = ["ws/install/setup.bat"]
   ```

1. Start PX4, for example with `run sihsim_quadx`.
   In another terminal, start the agent:

   ```powershell
   cd C:\ros2
   pixi run agent/build/MicroXRCEAgent.exe udp4 -p 8888
   ```

   PX4 prints `synchronized with time offset` and then each topic that it creates.

1. In a third terminal, list PX4's topics and show a message from one of them:

   ```powershell
   cd C:\ros2
   pixi run ros2 topic list
   pixi run ros2 topic echo --once /fmu/out/sensor_combined
   ```

Run ROS 2 commands and nodes in this folder with `pixi run`, as in the last step, or in the shell that `pixi shell` opens.
ROS 2 nodes then work with PX4 as the [ROS 2 User Guide](../ros2/user_guide.md) describes.

## Known Limitations

- Gazebo's console logging (in gz-common 5) is not thread-safe.
  On Windows, this can crash the Gazebo server when a vehicle is spawned into a running simulation.
  PX4 therefore starts Gazebo with its vehicle already in the world, and [several vehicles](#run-several-vehicles) need a world file that contains all of them.
  A vehicle that PX4 spawns into a Gazebo you started yourself (`PX4_GZ_STANDALONE`) is affected too.
- PX4 and the Gazebo it starts use UTF-8 as their code page, which Windows supports from Windows 10 version 1903.
  On older versions, the path of the source folder must contain only ASCII characters.
  A Gazebo that you start yourself with `gz sim` runs in the environment's own Ruby, which reads paths in the Windows ANSI code page.
- Modules that don't build on Windows yet are disabled in `boards/px4/sitl/windows.px4board`: `zenoh`, `dyn` and `dyn_hello`.
  For ROS 2, use uXRCE-DDS, which PX4 starts by default.
- The uXRCE-DDS client (`uxrce_dds_client`) has no serial transport on Windows.
  It connects to the agent over UDP, as in simulation on Linux.
- The Gazebo `OpticalFlowSystem` and `GstCameraSystem` plugins aren't built: they need OpenCV and GStreamer.
  Gazebo reports that it failed to load them, which is harmless for models that don't use them.
- Ending a `px4-<command>.exe` early (for example with **Ctrl+C**) doesn't stop the command in PX4: it runs on until it ends by itself.
- Serial ports are untested.

## Troubleshooting

| Message                                                                                                         | Fix                                                                                                                            |
| --------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| `Visual Studio 2022 (or Build Tools) with the "Desktop development with C++" workload is required.`             | Install that workload with the Visual Studio Installer.                                                                        |
| `Git for Windows (sh.exe) was not found.`                                                                       | Install Git for Windows, or set `PX4_SH` to the full path of a POSIX `sh.exe`.                                                 |
| `pixi was not found.`                                                                                           | Install Pixi, or set `PIXI_EXE` to the full path of `pixi.exe`.                                                                |
| A build error about a path that can't be found                                                                  | Clone the source again into a shorter path, such as `C:\px4`.                                                                  |
| `Timed out waiting for Gazebo world`, after `Could not resolve file` or a stack trace through `gz::common::cwd` | The source path has characters that aren't ASCII, which need Windows 10 version 1903 or later: clone it again into `C:\px4`.   |
| A dialog saying that `gz-transport13.dll` (or another DLL) was not found                                        | Load the environment first: `. .\Tools\setup\windows\px4_windows.ps1 env`.                                                     |
| `DynamicFactory(): Unable to parse descriptor set`                                                              | Harmless: Gazebo's gz-msgs library prints it on Windows unless `GZ_MSGS_INSTALL_PREFIX` is set, which `px4_windows.ps1` does.  |
| The `MAVLink` check of `test` is skipped                                                                        | Another program, usually _QGroundControl_, uses UDP port 14550: close it.                                                      |
| `Error opening log file: ...\server_console.log`                                                                | Harmless: the name of Gazebo's log folder contains `:`, which Windows doesn't allow, so Gazebo writes no log file.             |
| `timed out waiting for the clock of Gazebo world`                                                               | The Gazebo server stopped, or doesn't run that world. For several vehicles, see [Run Several Vehicles](#run-several-vehicles). |

When reporting a problem, include the Windows version, the command you ran, and its complete output.
For `test`, also attach the folder whose path it printed (`build\px4_sitl_windows\test\<date>-<target>`).
