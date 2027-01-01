# Zenoh (PX4 ROS 2 rmw_zenoh)

<Badge type="tip" text="PX4 v1.17" /> <Badge type="warning" text="Experimental" />

:::warning Experimental
At the time of writing, PX4 Zenoh-pico is experimental, and hence subject to change.
:::

PX4 supports Zenoh as an alternative mechanism (to DDS) for bridging uORB topics to [ROS 2](../ros2/user_guide.md) (via the ROS 2 [`rmw_zenoh`](https://github.com/ros2/rmw_zenoh) middleware).
This allows uORB messages to be published and subscribed on a companion computer as though they were ROS 2 topics.
It provides a fast and lightweight way to connect PX4 to ROS 2, making it easier for applications to access vehicle telemetry and send control commands.

The following guide describes the architecture and various options for setting up the Zenoh client and router.
In particular, it covers the options that are most important to PX4 users exploring Zenoh as an alternative communication layer for ROS 2.

## Architecture

The Zenoh-based middleware consists of a client running on PX4 and a Zenoh router running on the companion computer, with bi-directional data exchange between them over a UART, TCP, UDP, or multicast-UDP link.
The router acts as a broker and discovery service, enabling PX4 to publish and subscribe to topics in the global Zenoh data space.
This allows seamless integration with ROS 2 nodes using [`rmw_zenoh`](https://github.com/ros2/rmw_zenoh), and supports flexible deployment across distributed systems.

::: warning
The Zenoh transport is unauthenticated and reaches uORB directly, so the Zenoh network must be kept isolated.
Connect the flight controller to the companion over a dedicated Ethernet cable or a [serial link](#serial-link), not over a shared or wireless network.
A direct cable is not enough on its own: the router republishes into the Zenoh network, so the router must also not be reachable from other networks.
If the data has to leave the companion, securing it is up to the integrator.
See [Security](../security/index.md) for more.
:::

![Architecture PX4 Zenoh-Pico with ROS 2](../../assets/middleware/zenoh/architecture-px4-zenoh.svg)

The client is the _PX4 Zenoh-Pico Node_ referred to above, which is implemented in the [PX4 `zenoh` module](../modules/modules_driver.md#zenoh).
This is based on Zenoh-Pico, a minimalistic version of [Eclipse Zenoh](https://zenoh.io/) (a data-centric protocol designed for real-time, distributed, and resource-constrained environments).

The router suggested above is [zenohd](https://github.com/eclipse-zenoh/zenoh/tree/main/zenohd).

## ROS 2 Zenoh Bring-up on Linux Companion

In order for PX4 uORB topics to be shared with ROS 2 applications, you will need the PX4 Zenoh-Pico Node client running on your FMU, connected to a Zenoh router running on the companion computer (or elsewhere in the network).

First select Zenoh as the ROS 2 transport by setting the `RMW_IMPLEMENTATION` environment variable as shown:

```sh
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

Then start the Zenoh router using the command:

```sh
ros2 run rmw_zenoh_cpp rmw_zenohd
```

For more information about the Zenoh Router see the [rmw_zenoh](https://github.com/ros2/rmw_zenoh?tab=readme-ov-file#start-the-zenoh-router) documentation.

::: note
From ROS 2 Jazzy onward, `rmw_zenoh` topic key expressions include the message type hash (RIHS01, as defined in REP-2016). This prevents interoperability with ROS 2 Humble and earlier.
For more information about key expressions, refer to the [rmw_zenoh design documentation](https://github.com/ros2/rmw_zenoh/blob/jazzy/docs/design.md#topic-and-service-name-mapping-to-zenoh-key-expressions).
:::

## PX4 Zenoh-Pico Node Setup

### PX4 Firmware

Before setting up the Zenoh communication, first make sure that your firmware contains the driver that implements the [`zenoh` driver](../modules/modules_driver.md#zenoh), which provides the implementation of the _PX4 Zenoh-Pico Node_.

You can check if the module is present on your board by searching for the key `CONFIG_MODULES_ZENOH=y` in your board's `default.px4board` [KConfig file](../hardware/porting_guide_config.md).
For example, you can see that the module is present in `px4_fmu-v6xrt` build targets from [/boards/px4/fmu-v6xrt/default.px4board](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v6xrt/default.px4board#L91).

If `CONFIG_MODULES_ZENOH=y` is not preset you can add this key to your board configuration and rebuild.
Note that due to flash constraints you may need to remove other components in order to include the module (such as the [`uxrce_dds_client` module](../modules/modules_system.md#uxrce-dds-client), which you will not need if you are using Zenoh).

The table below shows some of the PX4 targets that include Zenoh by default.

| PX4 Target             | Notes                                                                                       |
| ---------------------- | ------------------------------------------------------------------------------------------- |
| `px4_fmu-v6xrt`        | For [FMUv6X-RT](../flight_controller/nxp_mr_vmu_rt1176.md) (reference platform for testing) |
| `nxp_tropic-community` |                                                                                             |
| `nxp_mr-tropic`        |                                                                                             |
| `nxp_mr-canhubk344`    |                                                                                             |
| `px4_sitl_default`     | Simulation build, also includes uXRCE-DDS (see below)                                       |
| `px4_sitl_sih`         | SIH simulation build, also includes uXRCE-DDS (see below)                                   |
| `px4_sitl_zenoh`       | Zenoh-only simulation build                                                                 |
| `px4_fmu-v6x_zenoh`    | Zenoh-enabled firmware for FMUv6X                                                           |

Zenoh is not included in the default `px4_fmu-` targets for any firmware other than `px4_fmu-v6xrt` (`px4_sitl_zenoh` and `px4_fmu-v6x_zenoh` [are build variants](../dev_setup/building_px4.md#px4-make-build-targets)).

The SITL builds, including the [prebuilt SITL packages and containers](../simulation/px4_sitl_prebuilt_packages.md#ros-2-integration), include both Zenoh and uXRCE-DDS and run one of them.
Select Zenoh at startup with the `PX4_ROS2_MIDDLEWARE=zenoh` environment variable, or by setting `ZENOH_ENABLE` as described below.

::: tip
You can check if Zenoh is present at runtime by using QGroundControl to [find the parameter](../advanced_config/parameters.md#finding-a-parameter) [ZENOH_ENABLE](../advanced_config/parameter_reference.md#ZENOH_ENABLE).
If present, the module is installed.
:::

::: warning
Interoperability with ROS 2 Humble and earlier requires setting `CONFIG_ZENOH_KEY_TYPE_HASH=n` to disable the
inclusion of the message type hash (RIHS01, as defined in REP-2016) in the Zenoh key expression.
Note that this will break compatibility with ROS 2 Jazzy and later.
:::

::: tip
Per-publisher option overrides can be enabled or disabled at compile time using the `CONFIG_ZENOH_PUB_OPTION_OVERRIDE` KConfig key.
When this is disabled, PX4 uses only global publisher option parameters, and per-publisher CLI/config overrides are not available.
:::

### Enable Zenoh on PX4 Startup

Set the [ZENOH_ENABLE](../advanced_config/parameter_reference.md#ZENOH_ENABLE) parameter to `1` to enable Zenoh on PX4 startup.
In simulation, this also stops the uXRCE-DDS client from starting.

### Configure Zenoh Network

Set up PX4 to connect to the companion computer running `zenohd`.

PX4's default IP address of the Zenoh daemon host is `10.41.10.1`.
If you're using a different IP for the Zenoh daemon, run the following command (replacing the address) in a PX4 shell and then reboot:

```sh
zenoh config net client tcp/10.41.10.1:7447#iface=eth0
```

Note that for the simulation targets you won't need to make any changes because the default IP address of the Zenoh daemon is set to `localhost`.
In simulation, you can also set the `PX4_ZENOH_LOCATOR` environment variable (for example `PX4_ZENOH_LOCATOR=tcp/192.168.1.5:7447`), which applies this command at startup.

:::warning
Any changes to the network configuration require a PX4 system reboot to take effect.
:::

:::tip
See [PX4 Ethernet Setup](../advanced_config/ethernet_setup.md) for more information about Ethernet configuration.
:::

### Serial Link

<Badge type="tip" text="main (PX4 v2.0)" />

PX4 can also connect to the router over a UART or over USB (CDC-ACM) instead of Ethernet.
The locator selects the link, so no other configuration is needed:

```sh
zenoh config net client serial//dev/ttyACM0#baudrate=921600
```

Use the device of the port the companion is connected to, for example `/dev/ttyACM0` for USB or `/dev/ttyS2` for `TELEM1` on [FMUv6X-RT](../flight_controller/nxp_mr_vmu_rt1176.md).
The port must not be used by anything else, such as a MAVLink instance.
Only client mode is supported.

On the companion, `rmw_zenohd` of ROS 2 Jazzy (`rmw_zenoh_cpp` 0.2.13 or later) can listen on the serial port directly:

```sh
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["serial//dev/ttyACM0#baudrate=921600","tcp/[::]:7447"]' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

The TCP endpoint is for the ROS 2 nodes on the companion.
Start the router before PX4 connects: PX4 retries every few seconds if the router is not running.

#### Firmware

The serial link is enabled with the `CONFIG_ZENOH_SERIAL` KConfig key, which is on by default.
It uses about 5 KB of flash, about 6 KB of RAM once a serial link is opened, and about 2.5 KB more RAM per session for the larger 1500 byte batch that the router's serial link requires.

`CONFIG_ZENOH_SERIAL_CRC_TABLE` computes the checksum of each serial frame with a 1 KB table instead of bit by bit, which uses about 8 times less CPU.
It is on by default, except on boards with `CONFIG_BOARD_CONSTRAINED_FLASH`.

#### Flow Control

[ZENOH_SER_FLOW](../advanced_config/parameter_reference.md#ZENOH_SER_FLOW) selects hardware flow control (RTS/CTS) for UART links:

- `Auto-detected` (default): enabled if the port supports it, and disabled when no data can be sent for 500 ms (for example if CTS is not connected).
- `Force on` and `Force off`.

Flow control is recommended on UARTs, as otherwise frames are lost when the receiver falls behind.
The router cannot enable flow control on the companion's port, so enable it there with `stty` (for example `stty -F /dev/ttyUSB0 crtscts`).
It is not needed on USB.

#### Bandwidth

A UART limits how much data can be sent, which a USB or Ethernet link does not:

| Link             | Usable throughput | Default topics (about 110 kB/s) |
| ---------------- | ----------------- | ------------------------------- |
| USB (CDC-ACM)    | about 2 MB/s      | All topics at full rate         |
| UART 921600 baud | about 92 kB/s     | Topics are dropped              |
| UART 57600 baud  | about 5.7 kB/s    | Only a few slow topics          |

PX4 only sends the topics that have a subscriber, so the load depends on what ROS 2 subscribes to.
When the link is full, samples are dropped (with the default [ZENOH_PUB_CC](../advanced_config/parameter_reference.md#ZENOH_PUB_CC) `Drop`).

On a UART, set [rate limits](#rate-limits) so that the subscribed topics fit the link.
Rate limits drop samples evenly, while a full link drops whichever samples arrive when it is busy.
The default limit is 250 Hz, so the high-rate topics `sensor_combined`, `vehicle_attitude` and `vehicle_odometry` use most of the bandwidth.
As a rule of thumb, keep the total below about 70% of the link, where each sample costs its message size plus about 80 bytes of Zenoh and serial framing.
For example, `vehicle_attitude` (56 bytes) at 250 Hz needs about 34 kB/s, but only about 7 kB/s at 50 Hz.

A publisher with a new rate limit replaces the existing mapping, for example to send `vehicle_attitude` at 50 Hz:

```sh
zenoh config delete publisher /fmu/out/vehicle_attitude
zenoh config add publisher /fmu/out/vehicle_attitude vehicle_attitude 0 50
```

Remove the publishers that are not needed, and reboot to apply the changes.

#### Reconnecting

A serial link cannot tell when the router has stopped.
PX4 only notices when the session lease expires, so after the router is restarted it can take up to about 2 minutes before data flows again.

### PX4 Zenoh-pico Node configuration

The **default configuration** is auto-generated from the [dds_topics.yaml](../middleware/dds_topics.md) file in the PX4 repository.
This file specifies which uORB message definitions are to be published/subscribed by ROS 2 applications, and hence (indirectly) which topics are compiled into the zenoh module.

To inspect the current Zenoh configuration:

```sh
zenoh config
```

The PX4 Zenoh-pico node stores its configuration on the **SD card** under the `zenoh` folder.
This folder contains three key files:

- **`net.txt`** – Defines the **Zenoh network configuration**.
- **`pub.csv`** – Maps **uORB topics to ROS 2 topics** (used for publishing).
- **`sub.csv`** – Maps **ROS 2 topics to uORB topics** (used for subscribing).

#### Out-of-Tree Messages

[Out-of-tree uORB messages](../advanced/out_of_tree_modules.md#out-of-tree-uorb-message-definitions) listed in `$EXTERNAL_MODULES_LOCATION/msg/dds_topics.yaml` are added to the default configuration too, with the same file format as for [uXRCE-DDS](../middleware/uxrce_dds.md#out-of-tree-messages).
The file feeds both bridges, so it should only list out-of-tree topics: a topic that a bridge already has in the same list stops that bridge's build.
The build also adds a `CONFIG_ZENOH_PUBSUB_<MESSAGE>` KConfig key for each out-of-tree message, named after the message file in upper snake case.
It is enabled with the other topics when `CONFIG_ZENOH_PUBSUB_ALL` is selected (the default).
With the Minimal or Custom selection, enable it in the board's KConfig file, for example for `MyMessage.msg`:

```txt
CONFIG_ZENOH_PUBSUB_MY_MESSAGE=y
```

Every capital letter in the file name starts a new word, so `MyGPSData.msg` gives `CONFIG_ZENOH_PUBSUB_MY_G_P_S_DATA`.

On the ROS 2 side, the messages must be part of `px4_msgs`, since the Zenoh key expression always uses the `px4_msgs` type namespace.
`Tools/copy_to_ros_ws.sh <ros_ws_dir> <external_modules_location>` copies them there.

#### Publisher Options

Zenoh publisher behaviour can be controlled through global PX4 parameters:

- [ZENOH_PUB_CC](../advanced_config/parameter_reference.md#ZENOH_PUB_CC): congestion control (`Drop` or `Block`) - controls what happens when the transport path is congested. `Drop` prefers freshness/latency and may drop messages, while `Block` preserves delivery by applying backpressure to the publisher.
- [ZENOH_PUB_REL](../advanced_config/parameter_reference.md#ZENOH_PUB_REL): reliability (`Reliable` or `BestEffort`) - selects the Zenoh reliability mode used by the router path and seen by the underlying ROS 2 `rmw_zenoh` transport.
- [ZENOH_PUB_EXPR](../advanced_config/parameter_reference.md#ZENOH_PUB_EXPR): express mode (`Disabled` or `Enabled`) - when enabled, Zenoh does not wait to batch this operation with others. This usually reduces latency at the cost of higher bandwidth/overhead.
- [ZENOH_PUB_PRIO](../advanced_config/parameter_reference.md#ZENOH_PUB_PRIO): priority (`RealTime`, `InteractiveHigh`, `InteractiveLow`, `DataHigh`, `Data`, `DataLow`, `Background`) - sets relative message priority for routing/scheduling under load.

These are applied to all Zenoh publishers.

If `CONFIG_ZENOH_PUB_OPTION_OVERRIDE=y`, individual publishers can override one or more global publisher options.
Default configuration [dds_topics.yaml](../middleware/dds_topics.md) already provides overrides for several publishers.
Individual publisher options can be overridden through the mapping configuration shown in the next section

### 4. Modifying Topic Mappings

Zenoh topic mappings define how data flows between PX4's internal uORB topics and external ROS 2 topics via Zenoh.
These mappings are stored in `pub.csv` and `sub.csv` on the SD card, and can be modified at runtime using the `zenoh config` CLI tool.

:::warning
Any changes to the topic mappings require a PX4 system reboot to take effect.
:::

There are two types of mappings you can modify:

- **Publisher mappings**: Forward data from a uORB topic to a Zenoh topic.
- **Subscriber mappings**: Receive data from a Zenoh topic and publish it to a uORB topic.

The main operations and their commands are:

- Publish a uORB topic to a Zenoh topic:

  ```sh
  zenoh config add publisher <zenoh_topic> <uorb_topic> [uorb_instance] [rate_limit]
  ```

  `rate_limit` is the maximum publication rate in Hz, or `0` for an unlimited rate.
  If omitted, the rate is limited to 250 Hz, as for the [uXRCE-DDS client](uxrce_dds.md).

  When `CONFIG_ZENOH_PUB_OPTION_OVERRIDE=y`, publisher options can also be passed:

  ```sh
  zenoh config add publisher <zenoh_topic> <uorb_topic> [uorb_instance] [options]
  ```

  Options are comma-separated `key=value` pairs:
  - `cc=drop|block` (congestion control)
  - `express=true|false` (batching behaviour)
  - `prio=real_time|interactive_high|interactive_low|data_high|data|data_low|background` (priority)
  - `rel=reliable|best_effort` (reliability)

  Example:

  ```sh
  zenoh config add publisher /fmu/out/vehicle_status vehicle_status 0 "cc=block,express=true,rel=best_effort"
  ```

- Subscribe to a Zenoh topic and forward it to a uORB topic:

  ```sh
  zenoh config add subscriber <zenoh_topic> <uorb_topic> [uorb_instance]
  ```

- Remove existing mappings:

  ```sh
  zenoh config delete publisher <zenoh_topic>
  zenoh config delete subscriber <zenoh_topic>
  ```

After modifying the mappings, reboot PX4 to apply the changes.
The updated configuration will be loaded from the SD card during startup.

### Rate Limits

PX4 publishes each uORB topic on Zenoh at most at its rate limit: updates that come sooner are skipped.
The default rate limits are taken from the `rate_limit` (Hz) property of the publications in the
[dds_topics.yaml](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/zenoh/dds_topics.yaml)
of the zenoh module, with the same meaning as for the [uXRCE-DDS client](uxrce_dds.md):
a publication without `rate_limit` is limited to 250 Hz, and `rate_limit: 0` (or `unlimited`) disables rate limiting.
`zenoh config` and `zenoh status` show the rate limit of each publisher.

:::note
The default configuration is only written when there is none on the SD card.
Publishers of an existing `pub.csv` without rate limits are limited to 250 Hz: delete `pub.csv` and reboot to use the default rate limits.
:::

### Customizing the Namespace {#namespace}

<Badge type="tip" text="main (PX4 v2.0)" />

A namespace is a prefix that is added to all topic names of a vehicle.
For example, with the namespace `uav_1` the topic `/fmu/out/vehicle_status` becomes `/uav_1/fmu/out/vehicle_status`.

Namespaces are needed when several vehicles are on the same network.
Without one, all vehicles use the same `/fmu/` topics, so their data is mixed.

Set the namespace in one of these ways:

- Start the client with the `-n` option, on real vehicles and in simulation:

  ```sh
  zenoh start -n uav_1
  ```

- Set [ZENOH_NS_IDX](../advanced_config/parameter_reference.md#ZENOH_NS_IDX) to a value between 0 and 9999 to use the namespace `uav_<index>` when the client is started without `-n`.
- In simulation, instances above 0 get `uav_<instance>` automatically.
  The environment variable `PX4_ZENOH_NS` sets another namespace, or none if it is empty.

The namespace is added to every topic of `pub.csv` and `sub.csv` when the client starts, so all vehicles can use the same mapping.
It is not checked: use a ROS 2 name (letters, digits and `_`, not starting with a digit) of at most 30 characters, without a leading or trailing `/`.

## Communicating with PX4 from ROS 2 via Zenoh

Once your PX4 FMU is publishing data into ROS 2, you can inspect the available topics and their contents using standard ROS 2 CLI tools:

```sh
ros2 topic list
```

Check topic type and publishers/subscribers:

```sh
ros2 topic info -v /fmu/out/vehicle_status
Type: px4_msgs/msg/VehicleStatus

Publisher count: 1

Node name: px4_aabbcc00000000000000000000000000
Node namespace: /
Topic type: px4_msgs/msg/VehicleStatus
Topic type hash: RIHS01_828bddbb7d4c2aa6ad93757955f6893be1ec5d8f11885ec7715bcdd76b5226c9
Endpoint type: PUBLISHER
GID: 82.99.74.2c.b6.7d.93.44.91.4d.fe.14.93.58.40.16
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (7)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 0
```

### PX4 ROS 2 Interface with Zenoh

The [PX4 ROS 2 Interface Library](../ros2/px4_ros2_interface_lib.md) works out of the box with Zenoh as a transport backend.
This means you can publish and subscribe to PX4 topics over Zenoh without changing your ROS 2 nodes or dealing with DDS configuration.
For setup details and supported message types, refer to the [PX4 ROS 2 Interface Library](../ros2/px4_ros2_interface_lib.md).

::: info
The PX4 ROS 2 Interface Library is not compatible with ROS 2 Humble and earlier, as it requires the message type hash (RIHS01, as defined in REP-2016) to be included in the Zenoh key expression.
:::

### Troubleshooting

1. When starting the client you might see

   ```
   ERROR [zenoh] Could not create a subscriber for type ***
   ```

   This usually means the firmware was built with a different set of uORB topics than the peer expects.
   The Zenoh topic catalog (`Kconfig.topics`) is generated automatically at configure time into the build directory, so performing a clean build picks up any newly added or changed topics.
