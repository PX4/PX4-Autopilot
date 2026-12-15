# Повідомлення MAVLink

[MAVLink](https://mavlink.io/en/) is a very lightweight messaging protocol that has been designed for the drone ecosystem.

PX4 uses _MAVLink_ to communicate with ground stations and MAVLink SDKs, such as _QGroundControl_ and [MAVSDK](https://mavsdk.mavlink.io/), and as the integration mechanism for connecting to drone components outside of the flight controller: companion computers, MAVLink enabled cameras, and so on.

Ця тема надає короткий огляд основних концепцій MAVLink, таких як повідомлення, команди та мікросервіси.
It also links instructions for how you can add PX4 support for:

- [Adding Standard Messages](../mavlink/adding_messages.md)
- [Streaming MAVLink messages](../mavlink/streaming_messages.md)
- [Configuring/Using MAVLink Profiles](../mavlink/mavlink_profiles.md)
- [Handling incoming MAVLink messages (and writing to a uORB topic)](../mavlink/receiving_messages.md)
- [Custom MAVLink Messages](../mavlink/custom_messages.md)
- [Message Signing](../mavlink/message_signing.md)
- [Protocols/Microservices](../mavlink/protocols.md)

:::warning
MAVLink messages are unauthenticated by default. Without [message signing](../mavlink/message_signing.md) enabled, any device that can send MAVLink messages to the vehicle can execute commands including shell access, file operations, and flight termination. Production deployments must enable signing and follow the [Security Hardening](../mavlink/security_hardening.md) guide.
:::

:::info
We do not yet cover _command_ handling and sending, or how to implement your own microservices.
:::

## Огляд MAVLink

MAVLink - це легкий протокол, який був розроблений для ефективної відправки повідомлень по ненадійним радіоканалах з низькою пропускною здатністю.

_Messages_ are simplest and most "fundamental" definition in MAVLink, consisting of a name (e.g. [ATTITUDE](https://mavlink.io/en/messages/common.html#ATTITUDE)), id, and fields containing relevant data.
Вони навмисно легкі, мають обмежений розмір і не мають семантики для повторного надсилання та підтвердження.
Окремі повідомлення зазвичай використовуються для потокової передачі телеметрії або інформації про стан, а також для надсилання команд, які не потребують підтвердження - наприклад, команд уставки, що надсилаються з високою швидкістю.

[Microservices](../mavlink/protocols.md) are "meta protocols" built on top of MAVLink messages.
They are used to communicate information that cannot be sent in a single message.

For example, the [Command Protocol](https://mavlink.io/en/services/command.html) is a service for sending commands that may need acknowledgement and retransmission (quality of service).
Specific commands are defined as values of the [MAV_CMD](https://mavlink.io/en/messages/common.html#mav_commands) enumeration, such as the takeoff command [MAV_CMD_NAV_TAKEOFF](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_TAKEOFF), and include up to 7 numeric "param" values.
The protocol sends a command by packaging the parameter values in a `COMMAND_INT` or `COMMAND_LONG` message, and waits for an acknowledgement with a result in a `COMMAND_ACK`.
The command is automatically resent a number of times if no acknowledgment is received.
Note that [MAV_CMD](https://mavlink.io/en/messages/common.html#mav_commands) definitions are also used to define mission actions, and that not all definitions are supported for use in commands/missions on PX4.

Others services include the [File Transfer Protocol](https://mavlink.io/en/services/ftp.html), [Camera Protocol](https://mavlink.io/en/services/camera.html), [Parameter Protocol](https://mavlink.io/en/services/parameter.html), and [Mission Protocol](https://mavlink.io/en/services/mission.html).
For more information on what PX4 supports see [Microservices](../mavlink/protocols.md).

MAVLink messages, commands and enumerations are defined in [XML definition files](https://mavlink.io/en/guide/define_xml_element.html).
Інструментарій MAVLink включає в себе генератори коду, які створюють з цих визначень специфічні для мови програмування бібліотеки для надсилання та отримання повідомлень.
Зверніть увагу, що більшість згенерованих бібліотек не створюють код для реалізації мікросервісів.

The MAVLink project standardizes a number of messages, commands, enumerations, and microservices, for exchanging data using the following definition files (note that higher level files _include_ the definitions of the files below them):

- [development.xml](https://mavlink.io/en/messages/development.html) — Definitions that are proposed to be part of the standard.
  The definitions move to `common.xml` if accepted following testing.
- [common.xml](https://mavlink.io/en/messages/common.html) — A "library" of definitions meeting many common UAV use cases.
  Вони підтримуються багатьма польотними стеками, наземними станціями та периферійними пристроями MAVLink.
  Польотні стеки, які використовують ці визначення, з більшою ймовірністю будуть взаємодіяти.
- [standard.xml](https://mavlink.io/en/messages/standard.html) — Definitions that are actually standard.
  Вони присутні на переважній більшості польотних стеків і реалізовані однаково.
- [minimal.xml](https://mavlink.io/en/messages/minimal.html) — Definitions required by a minimal MAVLink implementation.

The project also hosts [dialect XML definitions](https://mavlink.io/en/messages/#dialects), which contain MAVLink definitions that are specific to a flight stack or other stakeholder.

Протокол покладається на те, що кожна сторона комунікації має спільне визначення того, які повідомлення надсилаються.
Це означає, що для того, щоб взаємодіяти, обидва кінці комунікації повинні використовувати бібліотеки, створені на основі одного і того ж визначення XML.

<!--
The messages are sent over-the-wire in the "payload" of a [MAVLink packet](https://mavlink.io/en/guide/serialization.html#mavlink2_packet_format).
In order to reduce the amount of information that must be sent, the packet does not include the message metadata, such as what fields are in the message and so on.
Instead, the fields are serialized in a predefined order based on data size and XML definition order, and MAVLink relies on each end of the communication having a shared definition of what messages are being sent.
The shared identity of the message is conveyed by the message id, along with a CRC ("`CRC_EXTRA`") that uniquely identifies the message based on its name and id, and the field names and types.
The receiving end of the communication will discard any packet for which the message id and the `CRC_EXTRA` do not match.
-->

## PX4 та MAVLink

PX4 releases build `common.xml` MAVLink definitions by default, for the greatest compatibility with MAVLink ground stations, libraries, and external components such as MAVLink cameras.
The `mavlink-dev` build variants, such as `px4_sitl_mavlink-dev` and `px4_fmu-v6x_mavlink-dev`, build `development.xml` instead.

:::info
To be part of a PX4 release, any MAVLink definitions that you use must be in `common.xml` (or included files such as `standard.xml` and `minimal.xml`).
During development you can use definitions in `development.xml`.
You will need to work with the [MAVLink team](https://mavlink.io/en/contributing/contributing.html) to define and contribute these definitions.
:::

PX4 includes the [mavlink/mavlink](https://github.com/mavlink/mavlink) repo as a submodule under [/src/modules/mavlink](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/mavlink).
This contains XML definition files in [/mavlink/messages/1.0/](https://github.com/mavlink/mavlink/tree/master/message_definitions/v1.0).

Інструментарій збірки генерує заголовні файли MAVLink 2 C під час збірки.
The XML file for which headers files are generated may be defined in the [PX4 kconfig board configuration](../hardware/porting_guide_config.md#px4-board-configuration-kconfig) on a per-board basis, using the variable `CONFIG_MAVLINK_DIALECT`:

- By default `CONFIG_MAVLINK_DIALECT` is not set, and PX4 builds the definitions in `common.xml` (these are build into the [mavlink module](../modules/modules_communication.md#mavlink) by default — search for `menuconfig MAVLINK_DIALECT` in [src/modules/mavlink/Kconfig](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mavlink/Kconfig#L10)).
- The `mavlink-dev` build variants set `CONFIG_MAVLINK_DIALECT` to `development`, for example in [boards/px4/sitl/mavlink-dev.px4board](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/sitl/mavlink-dev.px4board).
  Other variants that need definitions from `development.xml`, such as the [vision target estimator](../advanced_features/vision_target_estimator.md) builds, set it too.
  Default variants must not use `development`; CI checks this.

You can set `CONFIG_MAVLINK_DIALECT` to any other definition file, but the file must include `common.xml`.

The files are generated into the build directory: `/build/<build target>/mavlink/`.

### Work-in-Progress Definitions

MAVLink marks definitions that are still being designed as work in progress (WIP): everything in `development.xml`, and some definitions in `common.xml`.
Only builds that use the `development` dialect may contain them, so code that uses a WIP definition must be guarded.

#### Guarding WIP Code

Definitions in `development.xml` only exist in `development` dialect builds.
Guard code that uses them with the ID of the message:

```cpp
#if defined(MAVLINK_MSG_ID_ESC_EEPROM)
	case MAVLINK_MSG_ID_ESC_EEPROM:
		handle_message_esc_eeprom(msg);
		break;
#endif
```

WIP definitions in `common.xml` exist in every build, so `defined()` can't guard them.
Guard them with `PX4_MAVLINK_DEV`, which is `1` in `development` dialect builds and `0` in all others:

```cpp
#if PX4_MAVLINK_DEV
#include "streams/TIME_ESTIMATE_TO_TARGET.hpp"
#endif
```

PX4 handles commands by number, using `VEHICLE_CMD_*` constants, so guard the handling of a WIP command with `PX4_MAVLINK_DEV` too:

```cpp
#if PX4_MAVLINK_DEV
	case vehicle_command_s::VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE:
		...
		break;
#endif
```

#### Existing Exceptions

Some WIP definitions were in use before this rule, and are allowed in all builds until MAVLink releases them:

- The `BATTERY_INFO` and `TIME_ESTIMATE_TO_TARGET` streams.
  Their includes in `mavlink_messages.cpp` suppress the error:

  ```cpp
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  #include "streams/TIME_ESTIMATE_TO_TARGET.hpp"
  #pragma GCC diagnostic pop
  ```

- The commands `MAV_CMD_ACTUATOR_GROUP_TEST`, `MAV_CMD_EXTERNAL_ATTITUDE_ESTIMATE` and `MAV_CMD_ESTIMATOR_SENSOR_ENABLE`, which are listed in `LEGACY` in `Tools/ci/check_mavlink_wip_commands.py`.

Don't add new exceptions: guard new code instead.

#### Unguarded Uses

Outside `development` dialect builds, an unguarded use of a WIP message or enum entry fails to build.
A `development.xml` definition doesn't exist:

```txt
error: 'MAVLINK_MSG_ID_ESC_EEPROM' was not declared in this scope
```

A WIP definition in `common.xml` is marked as deprecated, which PX4 builds treat as an error:

```txt
error: 'void mavlink_msg_time_estimate_to_target_send_struct(mavlink_channel_t, const mavlink_time_estimate_to_target_t*)' is deprecated: MAVLink WIP message: only for the mavlink-dev variant, guard it with PX4_MAVLINK_DEV [-Werror=deprecated-declarations]
```

The compiler can't check commands, so `make check_mavlink_wip_commands` (run in CI) reports any unguarded use of a WIP command constant, in all code:

```txt
src/modules/commander/Commander.cpp:1807: VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE is WIP (MAV_CMD_ESTIMATOR_SENSOR_ENABLE) and used outside '#if PX4_MAVLINK_DEV': handle it only in the mavlink-dev variant
```

#### Testing WIP Code

These builds use the `development` dialect, so they include guarded WIP code:

- `px4_sitl_mavlink-dev`
- `px4_fmu-v6x_mavlink-dev`
- `ark_fmu-v6x_mavlink-dev`, `ark_fmu-v6xrt_mavlink-dev`, `ark_fpv_mavlink-dev`, `ark_pi6x_mavlink-dev`
- `px4_fmu-v6c_visionTargetEstStatic`, `px4_fmu-v6c_visionTargetEstMoving`, `px4_sitl_vtest-moving` (vision target estimator)

For example, to run WIP code in simulation: `make px4_sitl_mavlink-dev`.
