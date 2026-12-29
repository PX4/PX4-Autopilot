# Windows Native Development Environment (CMD/PowerShell)

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

::: warning
This development environment is [community supported and maintained](../advanced/community_supported_dev_env.md).
It may or may not work with current versions of PX4.

The [Windows WSL2-Based Development Environment](../dev_setup/dev_env_windows_wsl.md) should be used by preference for most developers.

See [Toolchain Installation](../dev_setup/dev_env.md) for information about the environments and tools supported by the core development team.
:::

The following instructions explain how to set up a native (non-WSL) PX4 development environment on Windows 11, building directly from CMD or PowerShell.
Use it if you cannot install WSL2, or if you want PX4 to run next to other Windows programs, such as [your own simulator](../simulation/index.md#custom_simulator).

This environment can be used to build PX4 for:

- [SIH Simulation](../sim_sih/index.md)
- [Gazebo Harmonic](#gazebo) with the optional Clang toolchain
- [Your own simulator](../simulation/index.md#custom_simulator)

::: warning
Use the [WSL2-based environment](../dev_setup/dev_env_windows_wsl.md) to build firmware for flight controllers.
:::

## Overview

PX4 SITL is built natively on Windows using the same `make` targets that are used on Linux and macOS.
The build creates the executable `px4.exe`, which contains both PX4 and the SIH simulator.
Companion utilities (`px4-commander`, `px4-listener`, etc.) are created as additional `.exe` files alongside `px4.exe`.

## Installation

### Preconditions

Before you start, you need:

- _Windows 11_ (_Windows 10_ is untested).
- About 5 GB of free disk space, and 6 GB more for [Gazebo](#gazebo), which also needs _Visual Studio_.
- _QGroundControl_ ([download](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html#windows)) for the Gazebo x500 flight below.
  It is optional for SIH.

### Get the PX4 Source Code

1. Open a _PowerShell_ window (press **Start**, type _PowerShell_, press **Enter**).
2. Install _Git for Windows_ and _Pixi_ (if they aren't already installed):

   ```powershell
   winget install --id Git.Git -e --source winget
   winget install --id prefix-dev.pixi -e --source winget
   ```

   If `winget` does not work on your computer, download the installers of [Git](https://git-scm.com/downloads/win) and [Pixi](https://pixi.prefix.dev/latest/installation/) instead.

   _Pixi_ will install the compiler and other tools for the default SIH build.
   [Gazebo](#gazebo) also requires the Microsoft C++ build tools.

   ::: info
   The installer of _Git_ needs administrator rights.
   If you do not have them, install _Pixi_, open a new _PowerShell_ window, and enter `pixi global install --expose git git` instead.
   :::

3. Close and reopen the _PowerShell_ window so the new commands are on `PATH`.
4. Clone the repository into a directory you have rights over (for example `C:\px4`):

   ```powershell
   git clone https://github.com/PX4/PX4-Autopilot.git --recursive C:\px4
   ```

   ::: info
   Keep the path short and simple: it can have up to 60 characters, and no spaces or special characters such as `é`.
   Avoid directories that _OneDrive_ synchronises (the default `Documents` is often one).
   :::

### Enter the PX4 Environment {#environment}

Start a _PowerShell_ that has the compiler and the other tools:

```powershell
cd C:\px4
pixi run -m Tools\setup\windows powershell
```

The first time, this downloads about 220 MB and installs the tools in the PX4 directory.
It does not change `PATH` or other settings of your computer.
If the download breaks off, enter the command again.

Do this in every new window in which you want to build PX4.
Without it, _PowerShell_ does not recognise `make`.

::: info
Do not use `pixi shell` instead.
It runs a script, which _PowerShell_ blocks by default, and leaves you in a window without the tools.

Write `pwsh` instead of `powershell` for _PowerShell 7_, or `cmd` for the _Command Prompt_.
:::

## Build PX4 and Fly {#first_flight}

1. Optionally, start _QGroundControl_.
2. In the [PX4 environment](#environment), build and start PX4:

   ```powershell
   make px4_sitl_sih sihsim_quadx
   ```

   The first build takes about 5 to 15 minutes.
   PX4 then starts and shows its `pxh>` prompt.

   ::: info
   When PX4 starts for the first time, Windows may ask whether `px4.exe` is allowed to communicate on your networks.
   This is only needed for connections from other computers, so you can select **Cancel**.
   :::

3. Wait until PX4 prints `Ready for takeoff!`, and then enter this command at the `pxh>` prompt:

   ```sh
   commander takeoff
   ```

   _QGroundControl_ connects to PX4 automatically, and shows the vehicle as it takes off and hovers:

   ![PowerShell window with the PX4 shell after takeoff, next to QGroundControl, which shows the simulated quadcopter on its map](../../assets/toolchain/windows_native/px4_and_qgroundcontrol.jpg)

4. Enter `commander land` to land, and `shutdown` to stop PX4.

Subsequent builds are incremental and finish in seconds.
If the compiler runs out of memory, limit the number of parallel jobs with `make j=4 px4_sitl_sih sihsim_quadx`.

You can fly other vehicles in the same way: see [SIH > Supported Vehicle Types](../sim_sih/index.md#supported-vehicle-types).

### Multiple Instances

To launch multiple instances (e.g. for multi-vehicle testing), start each additional one in its own window, with its own instance number:

```powershell
cd C:\px4
$env:PX4_SIM_MODEL = "sihsim_quadx"
.\build\px4_sitl_sih\bin\px4.exe -i 1
```

## Run Gazebo Harmonic {#gazebo}

PX4 also flies in [Gazebo Harmonic](../sim_gazebo_gz/index.md), which has a PX4 environment of its own.

1. Install _Visual Studio 2022_ or _2026_, or their _Build Tools_, with the workload **Desktop development with C++** (this needs administrator rights).
2. Start _QGroundControl_.
   Without a ground station the x500 does not take off.
3. Open a new _PowerShell_ window, and enter the Gazebo environment:

   ```powershell
   cd C:\px4
   pixi run -e gazebo -m Tools\setup\windows powershell
   ```

   The first time, this downloads 1.1 GB.
   If the download breaks off, enter the command again.

4. Build PX4, and start it with the x500 quadcopter:

   ```powershell
   make px4_sitl gz_x500
   ```

   The first build takes about 5 to 15 minutes.
   PX4 and Gazebo then start.

   ::: info
   At the first start, Windows may ask whether `px4`, `gz-transport-topic`, `gz-transport-service` and a _Ruby interpreter_, which runs Gazebo, can use your networks.
   You can select **Cancel** for each of them.

   Gazebo also prints messages that you can ignore: an error about its log file `server_console.log`, warnings about `gz_frame_id`, and two errors in red about `libOpticalFlowSystem.so` and `libGstCameraSystem.so`, which this environment does not have.
   :::

5. Take off and land with the [same commands](#first_flight) as in SIH.
   `shutdown` stops PX4 and Gazebo.

To start Gazebo without its window, enter `$env:HEADLESS = "1"` before the `make` command.

## Enter Commands for Linux and macOS {#bash}

The other pages of this guide show commands for Linux and macOS.
In the [PX4 environment](#environment), the `make` commands for SIH are the same, and in the [Gazebo environment](#gazebo) those for Gazebo.
To enter other commands as they are printed, start _bash_ instead of _PowerShell_ (for Gazebo with `pixi run -e gazebo`):

```powershell
cd C:\px4
pixi run -m Tools\setup\windows bash
```

For example:

```sh
PX4_SIM_SPEED_FACTOR=5 make px4_sitl_sih sihsim_quadx
```

In _bash_ and at the `pxh>` prompt, write paths with `/` instead of `\`.

## Limitations

- The Windows Gazebo environment omits the GStreamer camera and OpenCV optical flow plugins.
- [Standalone mode](../sim_gazebo_gz/index.md#standalone-mode) of Gazebo does not work, because the script `simulation-gazebo` needs a Linux shell.
  A Gazebo server that you start by hand can crash when PX4 adds its vehicle, unless its world sets the policy [parallel_postupdates](https://gazebosim.org/api/sim/8/server_config.html) to `false`.
- [Zenoh](../middleware/zenoh.md) and [SIH terrain](../sim_sih/index.md#terrain) are not included.
- Only one program at a time can use a serial port, such as `COM3`.

## Next Steps

Once you have finished setting up the command-line toolchain:

- Install [VSCode](../dev_setup/vscode.md) (if you prefer using an IDE to the command line).
- Install the [QGroundControl Daily Build](../dev_setup/qgc_daily_build.md).
- Continue to [Building PX4 Software](../dev_setup/building_px4.md).

## Use Another Compiler (Optional) {#compilers}

PX4 is built with GCC by default, and most developers do not need another compiler.
Use Visual C++ (`msvc`) or Clang (`clang`) if you want to [debug PX4](../debug/simulation_debugging.md#windows) with _Visual Studio_.

1. Install _Visual Studio 2022_ or _2026_, or their _Build Tools_, with the workload **Desktop development with C++** (this needs administrator rights).
2. Enter the PX4 environment with the name of the compiler, and then build PX4 as before:

   ```powershell
   cd C:\px4
   pixi run -e msvc -m Tools\setup\windows powershell
   ```

Each compiler has its own build directory, such as `build\px4_sitl_sih_msvc`.
