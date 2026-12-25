# Ubuntu Development Environment

The following instructions use a bash script to set up the PX4 development environment on the [Ubuntu Linux LTS](https://ubuntu.com/about/release-cycle) versions supported by PX4: Ubuntu 24.04 (Nimble Numbat) and Ubuntu 22.04 (Jammy Jellyfish).

The environment includes:

- [Gazebo Simulator](../sim_gazebo_gz/index.md) (Gazebo Harmonic)
- [Build toolchain for Pixhawk (and other NuttX-based hardware)](../dev_setup/building_px4.md#nuttx-pixhawk-based-boards) using the `gcc-arm-none-eabi` compiler from the Ubuntu package manager.

The build toolchain for other flight controllers, simulators, and working with ROS are discussed in the [Other Targets](#other-targets) section below.

::: info
The current CI and release target is **Ubuntu 24.04**, with build tests also run on **Ubuntu 22.04**.
Ubuntu 26.04 is not yet supported.

More generally, PX4 supports all currently active Ubuntu LTS releases, dropping versions when they reach end-of-life.
Support for a new LTS release is added once it provides the toolchain packages required by CI — including the ability to build for hardware targets and run SIH-based integration tests.
:::

## Simulation and NuttX (Pixhawk) Targets

Use the [ubuntu.sh](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/setup/ubuntu.sh) script to set up a development environment that allows you to build for simulators and/or the [NuttX/Pixhawk](../dev_setup/building_px4.md#nuttx-pixhawk-based-boards) toolchain.

:::tip
The script is intended to be run on _clean_ Ubuntu LTS installations, and may not work if run "on top" of an existing system, or on a different Ubuntu release.
:::

To install the toolchain:

1. [Download PX4 Source Code](../dev_setup/building_px4.md):

   ```sh
   git clone https://github.com/PX4/PX4-Autopilot.git --recursive
   ```

   ::: info
   The environment setup scripts in the source usually work for recent PX4 releases.
   If working with an older version of PX4 you may need to [get the source code specific to your release](../contribute/git_examples.md#get-a-specific-release).
   :::

2. Run the **ubuntu.sh** with no arguments (in a bash shell) to install everything:

   ```sh
   bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
   ```

   - Acknowledge any prompts as the script progress.
   - You can use the `--no-nuttx` and `--no-sim-tools` options to omit the NuttX and/or simulation tools.

3. Restart the computer on completion.

:::details Additional notes
These notes are provided "for information only":

- This setup is supported by the PX4 Dev Team.
  The instructions may also work on other Debian Linux based systems.
- You can verify the NuttX installation by confirming `gcc` is available.
  The version depends on your Ubuntu release (e.g. GCC 13.2.1 on Ubuntu 24.04):

  ```sh
  $ arm-none-eabi-gcc --version

  arm-none-eabi-gcc (15:13.2.rel1-2) 13.2.1 20231009
  Copyright (C) 2023 Free Software Foundation, Inc.
  This is free software; see the source for copying conditions.  There is NO
  warranty; not even for MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  ```

- You're going to need the PX4 source code anyway.
  But if you just wanted to set up the development environment without getting all the source code you could instead just download [ubuntu.sh](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/setup/ubuntu.sh) and [requirements.txt](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/setup/requirements.txt) and then run **ubuntu.sh**:

  ```sh
  wget https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/Tools/setup/ubuntu.sh
  wget https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/Tools/setup/requirements.txt
  bash ubuntu.sh
  ```

  :::

## Virtual Machine {#virtual_machine}

You can also install Ubuntu in a virtual machine and follow the instructions above there, for example if you are not able to use [WSL2](../dev_setup/dev_env_windows_wsl.md) on your Windows computer.

::: info
This setup is [community supported](../advanced/community_supported_dev_env.md).
:::

When you create the virtual machine (for example with _VMware Workstation_ or _VirtualBox_):

- Install one of the Ubuntu versions listed at the top of this page, which you can download from [releases.ubuntu.com](https://releases.ubuntu.com/).
  The default Ubuntu download page may only offer newer versions, which PX4 does not support yet.
- Allocate as many CPU cores and as much memory as possible, and at least 40 GB of disk space.
- Enable 3D acceleration if you want to use the GUI of [Gazebo](../sim_gazebo_gz/index.md), which may still be slow or not display correctly.
  [SIH](../sim_sih/index.md) and Gazebo in [headless mode](../sim_gazebo_gz/index.md#headless-mode) do not need it.

To [upload firmware](../dev_setup/building_px4.md#uploading-firmware-flashing-the-board) from the virtual machine, you need to pass the flight controller's USB connection through to it.
The flight controller appears as two USB devices: the bootloader, for a few seconds after you plug in the cable, and then the autopilot.
The virtual machine needs both of them, or the upload does not get past `Waiting for bootloader...`.
For example, in _VirtualBox_ you can add a USB filter for each of them (**Settings > USB**).
Alternatively, copy the `.px4` file to your host computer and [install it with QGroundControl](../config/firmware.md#installing-px4-main-beta-or-custom-firmware).

If you use _QGroundControl_ in the virtual machine to connect to a vehicle over WiFi, set the network adapter of the virtual machine to _bridged_ mode.
In the default mode (NAT) it may not receive the messages from the vehicle.

## Other Targets

The Ubuntu development environment for ROS, other simulators, and other hardware targets, is covered in their respective documentation.
A subset of the relevant topics are linked below.

Raspberry Pi

- [Raspberry Pi 2/3 Navio2 Autopilot > PX4 Development Environment](../flight_controller/raspberry_pi_navio2.md#px4-development-environment)
- [Raspberry Pi 2/3/4 PilotPi Shield](../flight_controller/raspberry_pi_pilotpi.md).

ROS

- ROS 2: [ROS 2 User Guide > Installation & Setup](../ros2/user_guide.md#installation-setup).
- ROS (1): [ROS (1) Installation Guide](../ros/mavros_installation.md)

## Next Steps

Once you have finished setting up the command-line toolchain:

- Install [VSCode](../dev_setup/vscode.md) (if you prefer using an IDE to the command line).
- Install the [QGroundControl Daily Build](../dev_setup/qgc_daily_build.md)

  :::tip
  The _daily build_ includes development tools that hidden in release builds.
  It may also provide access to new PX4 features that are not yet supported in release builds.
  :::

- Continue to the [build instructions](../dev_setup/building_px4.md).
