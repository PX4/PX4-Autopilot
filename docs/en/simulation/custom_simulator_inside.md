# PX4 Inside of Your Program

<Badge type="tip" text="main (PX4 v2.0)" /> <Badge type="warning" text="Experimental" />

[PX4 in Your Own Simulator](custom_simulator.md) starts a `px4` process for each vehicle.
Some systems do not let a program start another one, such as iOS.
There PX4 can run inside of your program, as a library with the same modules and startup scripts.

Everywhere else a process of its own is the better way.
It is as fast, you can fly more than one vehicle, and a crash of PX4 does not end your program.

::: info
PX4 has flown in an app in the iOS simulator and in the Android emulator.
Nobody has tried it on a phone yet.
:::

## Build and Use the Library

To build the library, add this command after the build of PX4:

```sh
cmake --build build/px4_sitl_sih --target px4_library
```

Then set `Options::place` to `px4_sitl::Place::ThisProcess`, and `Options::px4` to the library, for example `build/px4_sitl_sih/bin/libpx4.so`.
The rest of your program stays the same, with these limits:

- There is one vehicle, and PX4 starts once in a process.
  After `stop()`, it has closed its ports and finished its flight log, and does almost nothing until your program ends.
  To start PX4 again, start your program again.
  For another flight, do not call `stop()`, see [Another Flight in the Same Process](#another-flight-in-the-same-process).
- If PX4 crashes, so does your program, and no time limit ends a call.
- From `start()` to `stop()`, `Options::folder` is the working directory of your whole program.
  Use absolute paths, or open your files before.
- PX4 writes its messages to the standard output of your program, and not to `px4.log`.
  Nobody sees them there on a phone: to have them in a file, call `freopen(path, "a", stdout)` before `start()`.
- If PX4 makes sensors itself ([SIH](../sim_sih/index.md), or `sensors_from_ground_truth`), `start()` seeds `rand()` for your whole program.
  Use `<random>` in your program instead.
- The [px4-&lt;command&gt; programs](../concept/system_startup.md#posix-linux-macos) cannot reach PX4.
  Use the [MAVLink shell](../debug/mavlink_shell.md) instead.
- On a phone, [other apps](https://developer.android.com/privacy-and-security/security-tips) can connect to PX4 as well, even with `Ports::Localhost`.
  Set `Ports::Closed` if your app does not need a ground control station.

## Another Flight in the Same Process

To begin again, put the vehicle back at rest, with the heading that it had.
If it has to point in another direction, turn it there, and let the gyroscope measure the turn.
PX4 trusts the gyroscope more than the magnetometer, so it does not believe a heading that suddenly changes.

Go on with `step()` until PX4's position, height and heading agree with yours.
This mostly takes 10 seconds of simulated time, and sometimes 40.
Do not rely on `pre_flight_checks_pass` in `VehicleStatus`, because PX4 sets it with a wrong heading too.

## iOS

This builds `px4.framework` for the iOS simulator and for phones, and puts both into one package for Xcode:

```sh
for sdk in iphonesimulator iphoneos; do
  cmake -S . -B build/px4_sitl_$sdk -G Ninja -DCONFIG=px4_sitl_ios \
    -DCMAKE_SYSTEM_NAME=iOS -DCMAKE_OSX_SYSROOT=$sdk \
    -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=17.0 \
    -DCMAKE_MACOSX_BUNDLE=OFF
  cmake --build build/px4_sitl_$sdk --target px4_library
done
xcodebuild -create-xcframework \
  -framework build/px4_sitl_iphonesimulator/bin/px4.framework \
  -framework build/px4_sitl_iphoneos/bin/px4.framework \
  -output build/px4.xcframework
```

Link `build/px4.xcframework` to your app, and embed it.
PX4's startup scripts and airframes are inside of it.
Leave `Options::px4` empty, and set `Options::etc` to the full path of `Frameworks/px4.framework/etc` in the bundle of your app.

`Options::folder` has to be an absolute path in the container of your app, for example in its `Documents` directory.
Do not use the container of an app group: iOS ends a suspended app that holds a file lock there, and PX4 holds one.

When your app goes to the background, iOS stops it and PX4 with it, and both go on when it comes back.
iOS may [close the ports](https://developer.apple.com/library/archive/technotes/tn2277/_index.html) of PX4 meanwhile, and PX4 does not open them again.
A ground control station can then only connect after a restart of the app.
Nobody has tried this on a phone yet.

## Android

An Android app can run PX4 in a [service](https://developer.android.com/guide/topics/manifest/service-element) with a process of its own, so that the app goes on if PX4 crashes.
First build PX4 as a library:

```sh
cmake -S . -B build/px4_sitl_android -G Ninja -DCONFIG=px4_sitl_android \
  -DCMAKE_TOOLCHAIN_FILE=$ANDROID_NDK_HOME/build/cmake/android.toolchain.cmake \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-28 \
  -DANDROID_STL=c++_static
cmake --build build/px4_sitl_android --target px4_library
```

This needs the NDK r28 or later, and an app for Android 9 (API 28) or later.
For the emulator on a PC, set `ANDROID_ABI` to `x86_64`.

Put `etc` and `bin/px4-alias.sh` from the build directory into the assets of your app.
PX4 needs them as files, so your app has to copy them to `getFilesDir()` before the first flight.

The manifest gives the service its own process, and PX4 the permission to open its ports:

```xml
<!-- In the element manifest. Without it nobody can connect to PX4 -->
<uses-permission android:name="android.permission.INTERNET"/>

<!-- In the element application -->
<service android:name=".Px4Service" android:process=":px4"
    android:exported="false"/>
```

The service gets one end of a connection from your activity, and runs PX4 with it:

```java
public class Px4Service extends Service {
    static { System.loadLibrary("px4_service"); }

    private static native void run(int connection, String files);

    private final Messenger messenger = new Messenger(
            new Handler(Looper.getMainLooper(), message -> {
        int connection = ((ParcelFileDescriptor) message.obj).detachFd();
        // It does not return while PX4 runs, so it gets its own thread
        new Thread(() -> run(connection, getFilesDir().getPath())).start();
        return true;
    }));

    @Override public IBinder onBind(Intent intent) {
        return messenger.getBinder();
    }
}
```

Its native part is a library of your app, `libpx4_service.so`, which links to `libpx4.so`.
It calls `px4_sitl_run()` from [px4_library.h](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/posix/src/px4/common/px4_library.h):

```cpp
#include <px4_library.h>

#include <cstdio>
#include <jni.h>
#include <string>
#include <unistd.h>
#include <vector>

static std::vector<char *> pointers_to(std::vector<std::string> &texts)
{
    std::vector<char *> pointers;

    for (std::string &text : texts) { pointers.push_back(text.data()); }

    pointers.push_back(nullptr);
    return pointers;
}

extern "C" JNIEXPORT void JNICALL
Java_org_example_simulator_Px4Service_run(JNIEnv *env, jclass,
        jint connection, jstring files)
{
    const std::string folder = env->GetStringUTFChars(files, nullptr);
    freopen((folder + "/px4.log").c_str(), "w", stdout);

    std::vector<std::string> arguments{
        folder + "/bin/px4", "-d", "-w", folder + "/vehicle", folder + "/etc"
    };
    std::vector<std::string> variables{
        "PX4_SIM_FD=" + std::to_string(connection),
        "PX4_SIM_MODEL=none_iris",
        "PX4_RUNTIME_DIR=.",
        "PX4_SIM_NETWORK=localhost"
    };

    // It returns only if PX4 cannot start
    _exit(px4_sitl_run(arguments.size(), pointers_to(arguments).data(),
                       pointers_to(variables).data()));
}
```

PX4 only sees the entries in `variables`, and not the environment variables of your app.
They take the place of `Options`, of which only the connection and the time limits have an effect here:

| Option                      | Entry                                                                                 |
| --------------------------- | ------------------------------------------------------------------------------------- |
| `airframe`                  | `PX4_SIM_MODEL=none_iris`                                                             |
| `ports`                     | `PX4_SIM_NETWORK=localhost`, or `PX4_SIM_NETWORK=none` and `PX4_ROS2_MIDDLEWARE=none` |
| `speed_factor`              | `PX4_SIM_SPEED_FACTOR=5`                                                              |
| `sensors_from_ground_truth` | `PX4_SIM_SENSORS=baro gps mag`                                                        |
| `repeatable`                | `PX4_SIM_REPEAT=1`                                                                    |
| `environment`               | The same entries, for example `PX4_PARAM_MPC_XY_CRUISE=10`                            |

PX4 always needs the first three entries of the example.
Keep `PX4_SIM_NETWORK` in a product: without it, every computer that reaches the phone can [connect to PX4](custom_simulator.md#ports).
With `localhost` only the apps on the phone can, and with `none` nobody.

Your activity binds the service for each flight:

```java
private final ServiceConnection px4 = new ServiceConnection() {
    @Override public void onServiceConnected(ComponentName name,
                                             IBinder service) {
        try {
            ParcelFileDescriptor[] ends =
                    ParcelFileDescriptor.createSocketPair();
            Message message = Message.obtain();
            message.obj = ends[1];
            new Messenger(service).send(message);
            ends[1].close();
            new Thread(() -> simulate(ends[0].detachFd())).start();

        } catch (IOException | RemoteException error) {
            Log.e("simulator", "PX4 has not started", error);
        }
    }

    @Override public void onServiceDisconnected(ComponentName name) {
        unbindService(this); // or Android starts the service again
    }
};

private void startPx4() {
    bindService(new Intent(this, Px4Service.class), px4, BIND_AUTO_CREATE);
}
```

`simulate()` is a native function of your own.
It calls `start()` with `px4_sitl::Place::Connection` and with its argument as `Options::connection`, and steps PX4 until the flight is over.
PX4 ends its process when the connection closes.
After `onServiceDisconnected()` you can call `startPx4()` again.
