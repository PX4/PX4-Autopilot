# Shipping PX4 with Your Simulator

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

This page is for products that contain a simulator of their own and fly PX4 in it, as described in [PX4 in Your Own Simulator](custom_simulator.md).
They can have closed source.

## Files

From the build directory, such as `build/px4_sitl_sih`, your product needs:

| File               | What it is                                      | Size (Linux)                    |
| ------------------ | ----------------------------------------------- | ------------------------------- |
| `bin/px4`          | PX4. On Windows it is `bin\px4.exe`.            | 5 to 7 MB without debug symbols |
| `bin/px4-alias.sh` | The names of PX4's commands for startup scripts | 6 kB                            |
| `etc/`             | Startup scripts and airframes                   | 0.5 MB                          |

If PX4 runs [inside of your program](custom_simulator_inside.md), you need `bin/libpx4.so` instead of `bin/px4`.
On iOS, `bin/px4.framework` contains all of these files.

You can put `bin` and `etc` into any directory, also into one that is read-only, because PX4 writes only into `Options::folder`.
If they are not next to each other, set `Options::etc`.

To remove the debug symbols, use `strip px4`, on Windows `strip px4.exe` in the [PX4 environment](../dev_setup/dev_env_windows_native.md#environment), which makes 7 MB of 107.
Also without them, `px4` contains the path of the directory in which it was built.

Keep the build of each version that you ship.
If `px4.exe` crashes, `px4.log` only has an address, and you need the same build to [find the line](../dev_setup/dev_env_windows_native_maintenance.md#crash).

### Libraries of the Build Computer

PX4 has to find the same libraries on the computers of your customers.
If one is missing, `start()` returns `Ended`, and on Linux and macOS `problem()` names it.

On Linux and macOS, this command builds a `px4` that only needs the libraries of the system:

```sh
make px4_sitl_sih CMAKE_ARGS="-DCMAKE_DISABLE_FIND_PACKAGE_TIFF=ON \
  -DCMAKE_SKIP_RPATH=ON"
```

- `px4_sitl_sih`: The other build, `px4_sitl_default`, links to the libraries of Gazebo if they are installed.
- `-DCMAKE_DISABLE_FIND_PACKAGE_TIFF=ON`: Without it, PX4 links to _libgeotiff_, _libtiff_ and _PROJ_ if CMake finds them, and the setup scripts of PX4 install them.
  They are only for the [terrain](../sim_sih/index.md#terrain) of SIH.
  With it, CMake prints `SIH terrain (DEM) support disabled`.
- `-DCMAKE_SKIP_RPATH=ON`: Without it, `px4` on Linux also looks for libraries in its build directory, and in the directory from which your product is started.
  With it, `readelf -d px4 | grep -E 'RPATH|RUNPATH'` prints nothing.

For each system:

- On Linux, build on the oldest distribution that you support.
  PX4 does not start with an older C library than the one it was built with.
- On Windows, `px4.exe` from GCC needs nothing else, and from Visual C++ or Clang it needs the [Visual C++ Redistributable](https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist).
  Sign it, because some companies only allow signed programs.
- On macOS, add `-DCMAKE_OSX_DEPLOYMENT_TARGET=15.0` to `CMAKE_ARGS`, with the oldest version that you support.
  Without it, PX4 does not start on a version that is older than the one it was built on.
  Sign `px4` together with your app.
  If the app uses the App Sandbox, follow [Embedding a helper tool in a sandboxed app](https://developer.apple.com/documentation/xcode/embedding-a-helper-tool-in-a-sandboxed-app).

`ldd px4` on Linux and `otool -L px4` on macOS show which libraries PX4 needs.

### Without Building PX4

For Ubuntu 24.04 (amd64 and arm64), the [container image](px4_sitl_prebuilt_packages.md#container-images) of each release since PX4 v2.0 has these files in `/opt/px4`:

```sh
docker create --name px4 px4io/px4-sitl:<tag>
docker cp px4:/opt/px4 .
docker rm px4
```

## Your Own Airframe and Modules

- An [airframe](custom_simulator.md#airframes) is one more file in `etc/init.d-posix/airframes`, and needs no build.
- Modules of your own can stay outside of PX4's source code, see [External Modules](../advanced/out_of_tree_modules.md).
  To start one, add a file with the name of your airframe and the ending `.post`, for example `22222_my_quadcopter.post` with the line `my_module start`.

## Your Own Program

- Compile the source files in [Tools/simulation/px4_sitl](https://github.com/PX4/PX4-Autopilot/tree/main/Tools/simulation/px4_sitl) together with your program, with the same compiler and the same settings.
  If you copy the directory, also copy [link_protocol.hpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/simulation/simulator_link/link_protocol.hpp) into its `src`.
- If they are part of a plugin, destroy every `Vehicle` before your program unloads it.
- For a program in another language, such as C#, Java or Python, write C functions around `px4_sitl::Vehicle`, and build them as a library.
  See [vehicle.h](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/test/vehicle.h) for an example.
- PX4 writes a flight log of more than 10 MB for each simulated minute, and keeps those of the last seven days on which it has flown.
  `PX4_PARAM_SDLOG_DIRS_MAX` in `Options::environment` changes this number, and `PX4_PARAM_SDLOG_BACKEND=0` switches the logs off.
- Your product may run twice on one computer, also for two users.
  When `start()` returns `InUse`, another copy has the ports or the directory, so try the next `Options::instance` with a directory of its own.

## Network

Leave [`Options::ports`](custom_simulator.md#ports) at its default, `Ports::Localhost`, so that only programs on the computer of your customer can connect to PX4.
If your product does not need a ground control station, set it to `Ports::Closed`.
PX4 then opens no network ports, and a firewall has nothing to ask your customers.

::: warning
With `Ports::Network`, every computer that reaches the ports can control PX4, and read and write its files, because MAVLink checks nobody by default.
See [MAVLink Security Hardening](../mavlink/security_hardening.md) before you use it in a product.
:::

## Licences

PX4 and the source files in `px4_sitl` have the [BSD 3-clause licence](https://github.com/PX4/PX4-Autopilot/blob/main/LICENSE), so you can ship them with closed source.
`px4` also contains parts with other licences, which allow this too.
Your product has to contain their notices or licence texts, for example in its documentation:

| Part                             | Licence                                        | Contained in  |
| -------------------------------- | ---------------------------------------------- | ------------- |
| PX4                              | BSD-3-Clause                                   | All           |
| MAVLink (generated headers)      | MIT                                            | All           |
| CMSIS-DSP                        | Apache-2.0                                     | All           |
| Micro XRCE-DDS Client, Micro CDR | Apache-2.0                                     | All           |
| heatshrink                       | ISC                                            | All           |
| zenoh-pico                       | Apache-2.0 or EPL-2.0                          | Linux, macOS  |
| Cyclone DDS (the part for Zenoh) | BSD-3-Clause or EPL-2.0                        | Linux, macOS  |
| Runtime libraries of GCC         | GPL-3.0 with the GCC Runtime Library Exception | Windows (GCC) |
| MinGW-w64                        | ZPL-2.1 and other permissive licences          | Windows (GCC) |

PX4 inside of an app for iOS or Android contains the parts that are marked with "All".
On Android it also contains the runtime libraries of LLVM (Apache-2.0 with the LLVM exception), which do not ask for a notice.

This is a technical list and no legal advice.

Every build also writes a [software bill of materials](../contribute/sbom.md) to `build/px4_sitl_sih/px4_sitl_sih.sbom.spdx.json`.
It names one licence for each directory of the source code, so it does not replace this list.
The LGPL-3.0 in it belongs to the code generator of MAVLink, which is not part of `px4`.

## App Store

Nobody has brought an app with PX4 into the App Store yet.
These rules of Apple concern it:

- The framework needs a [privacy manifest](https://developer.apple.com/documentation/bundleresources/describing-use-of-required-reason-api) that gives the reasons for `stat()` (`C617.1`) and `statfs()` (`E174.1`).
- If a ground control station on another computer has to connect, the app needs `NSLocalNetworkUsageDescription`, see [Understanding local network privacy](https://developer.apple.com/documentation/technotes/tn3179-understanding-local-network-privacy).

## Versions

Take `px4` and the source files for your program from the same version of PX4.
Build it from a clone that has the tags of PX4: without them, `px4_version()` and all messages say `v0.0.0`.

If you update only one of them, `start()` checks these things, and returns `Refused` if one does not fit:

- The connection.
  It has a version number, and both sides have to use the same one:

  ```txt
  PX4 v2.1.0 speaks version 2 of the link, and this program version 1: ...
  ```

- Every topic and every field that your program uses, by name and type:

  ```txt
  sensor_gnss: PX4 v2.1.0 has no such topic
  ```

The topics in [messages.hpp](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/simulation/px4_sitl/include/px4_sitl/messages.hpp) are tested with PX4.
If somebody renames or removes one of their fields, the tests of PX4 fail until `messages.hpp` is adapted as well.
Other topics can change with any version of PX4.

`start()` does not notice when a field keeps its name and gets another meaning.
After an update, read the [release notes](../releases/index.md), and repeat your own test flights.

The [security policy](https://github.com/PX4/PX4-Autopilot/blob/main/SECURITY.md) says which versions of PX4 get security fixes, and how they are published.

As long as this feature is marked as experimental, the connection and the source files can change with every version of PX4.
