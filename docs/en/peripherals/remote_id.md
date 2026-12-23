# Remote ID (Open Drone ID)

<Badge type="warning" text="Experimental" />

:::warning Experimental
Remote ID support is experimental.
:::

Remote ID is a government mandated technology for UAVs in Japan, the United States of America and the European Union, designed to enable safe sharing of airspace between UAVs and other aircraft.
The specification requires that UAVs broadcast data such as: real-time location/altitude, serial number, operator ID/location, status, etc.

PX4 works with Remote ID modules that target the FAA [standard Remote ID rules](https://www.faa.gov/uas/getting_started/remote_id).
These are designed to be integrated into the vehicle, and broadcast Open Drone ID messages (Open Drone ID is an open source implementation of Remote ID) using ID, position, and other information that is supplied by an autopilot.
The "standard rules" modules enable less restrictive operation than "broadcast rules" modules, which are standalone modules with an integrated GPS that do not have any communication with the autopilot.

## Supported Hardware

PX4 integrates with Remote ID hardware that supports:

- [Open Drone ID](https://mavlink.io/en/services/opendroneid.html) MAVLink protocol
- Remote ID over CAN ([DroneCAN](../dronecan/index.md)) <Badge type="tip" text="PX4 v1.16" />

It has been tested with the following devices:

- [Cube ID](https://docs.cubepilot.org/cube-id/cube-id) (CubePilot)
- [Db201](https://dronescout.co/dronebeacon-mavlink-remote-id-transponder/) (BlueMark) - Tested via serial port. Not tested via CAN port.
- [Db202mav](https://dronescout.co/dronebeacon-mavlink-remote-id-transponder/) (BlueMark) - Less expensive variant without CAN port.
- [Holybro Remote ID Module](https://holybro.com/products/remote-id) (Holybro)

Other devices that support the Open Drone ID protocol and DroneCAN should also work (but have not been tested).

## Hardware Setup

Remote ID devices can be connected to any free/unused serial port on the flight controller, or CAN.
Most commonly they are connected directly to the `TELEM2` port (if it is not being used for some other purpose) as this is already configured for MAVLink "by default".

### Cube ID

[Cube ID](https://docs.cubepilot.org/cube-id/cube-id) can be connected using a serial or CAN port.

It comes with 6-pin and 4-pin JST-GH 1.25mm cables that can be connected directly to the `TELEM` serial port and `CAN` ports, respectively, on most recent Pixhawk flight controllers.

#### Cube ID Serial Port

If using a different port, or a flight controller that has a different connector, you may need to modify the cable.
The pinout of the serial port is shown below.
The TX and RX on the flight controller must be connected to the RX and TX on the Remote ID, respectively.

![Cube ID serial port](../../assets/hardware/remote_id/cube_id/serial_port_connector.jpg)

| Pin     | Signal   | Volt |
| ------- | -------- | ---- |
| 1 (red) | VCC_5V   | 5V   |
| 2 (blk) | TX (OUT) |      |
| 3 (blk) | RX (IN)  |      |
| 4 (blk) | GND      | 0    |

#### Cube ID CAN Port

![Cube ID CAN port](../../assets/hardware/remote_id/cube_id/can_connector.png)

| Pin     | Signal | Volt |
| ------- | ------ | ---- |
| 1 (red) | VCC_5V | 5V   |
| 2 (red) | CAN_H  |      |
| 3 (blk) | CAN_L  |      |
| 4 (blk) | GND    | 0    |

#### Cube ID Firmware

The Cube ID uses proprietary firmware (not [ArduRemoteID](https://github.com/ArduPilot/ArduRemoteID) like some other Remote ID beacons).

For firmware update instructions see [Cube ID > Updating](https://docs.cubepilot.org/cube-id/cube-id#updating).

### BlueMark Db201/Db202mav

[Db201](https://dronescout.co/dronebeacon-mavlink-remote-id-transponder/) or [Db202mav](https://dronescout.co/dronebeacon-mavlink-remote-id-transponder/) can be connected using their serial port.

::: info
The `Db201` also has a CAN port that should work with PX4.
However this has not yet been tested.
:::

They come with a 6-pin JST-GH 1.25mm cable that can be connected directly to the `TELEM` ports on most recent Pixhawk flight controllers.

If using a different serial port (i.e. with fewer pins), or a flight controller that has a different connector, you may need to modify the cable.
Information on the port pinout can be found in the [User Guide](https://download.bluemark.io/db200.pdf).

The beacons come preinstalled with recent [ArduRemoteID](https://github.com/ArduPilot/ArduRemoteID) firmware.
The [User Guide](https://download.bluemark.io/db200.pdf) explains how you can update firmware via the web interface, if needed.

More general setup, including how to mount the beacon, is also covered in the [User Guide](https://download.bluemark.io/db200.pdf).

### Holybro Remote ID Module

The [Holybro Remote ID Module](https://holybro.com/products/remote-id) can be connected using a serial or CAN port.

It comes with a 6-pin JST-GH 1.25mm cable that can be connected directly to the `TELEM` ports on most recent Pixhawk flight controllers such as the Pixhawk 6C/6X or Cube Orange.

The module comes preinstalled with recent [ArduRemoteID](https://github.com/ArduPilot/ArduRemoteID) firmware.

The [User Guide](https://docs.holybro.com/radio/remote-id) explains how you can configure and update firmware via the web interface, if needed.

#### Holybro Pinouts

![Holybro Remote ID Pinouts](../../assets/peripherals/remoteid_holybro/holybro_remote_id_pinout.jpg)

## PX4 Configuration

### MAVLink Port Configuration

Remote ID hardware connected to a serial port is configured in the same way as any other [MAVLink Peripheral](../peripherals/mavlink_peripherals.md).

Assuming you have connected the device to the `TELEM2` port, [set the parameters](../advanced_config/parameters.md) as shown:

- [MAV_1_CONFIG](../advanced_config/parameter_reference.md#MAV_1_CONFIG) = `TELEM 2`
- [MAV_1_MODE](../advanced_config/parameter_reference.md#MAV_1_MODE) = Normal
- [MAV_1_RATE](../advanced_config/parameter_reference.md#MAV_1_RATE) = 0 (default sending rate for port).
- [MAV_1_FORWARD](../advanced_config/parameter_reference.md#MAV_1_FORWARD) = Enabled

Then reboot the vehicle.

You will now find a new parameter called [SER_TEL2_BAUD](../advanced_config/parameter_reference.md#SER_TEL2_BAUD).
The required baud rate depends on the Remote ID used (for Cube ID it must be set to 57600).

<!-- In theory, a Remote ID (or other MAVLink peripheral) that supports WiFi or wired Ethernet network could also be connected over those links. -->

### DroneCAN Configuration

Remote ID hardware connected to a CAN port is configured in the same way as any other [DroneCAN Hardware](../dronecan/index.md#px4-configuration).

Specifically, you will have to [enable DroneCAN](../dronecan/index.md#enabling-dronecan) by setting the value of [`UAVCAN_ENABLE`](../advanced_config/parameter_reference.md#UAVCAN_ENABLE) to a non-zero value.

::: tip
The [CAN Remote ID Not Working](../peripherals/remote_id.md#can-remote-id-not-working) section explains how you can test the setup, and adjust Remote ID settings if necessary.
:::

### Enable Remote ID

There is no need to explicitly enable Remote ID.
PX4 sends the Remote ID messages described in [Implementation](#implementation) whether or not a Remote ID module is connected.

### Remote ID Failsafe and Arming Check

The [COM_ARM_ODID](../advanced_config/parameter_reference.md#COM_ARM_ODID) parameter configures both the arming check and the in-flight failsafe action (from <Badge type="tip" text="PX4 v1.18" />) when the Remote ID system is missing or unhealthy.
For more information see [Remote ID Failsafe](../config/safety.md#remote-id-failsafe) in _Safety Configuration_.

::: warning
The check relies on MAVLink `HEARTBEAT` messages from the Remote ID module.
A module that is connected only via DroneCAN is reported as missing (see [Arming Check and Failsafe](#arming-check-and-failsafe)).
:::

## Module Broadcast Testing

Integrators should test that the Remote ID module is broadcasting the correct information, such as UAV location, ID, operator ID and so on.
This is most easily done using a 3rd party application on your mobile device:

- [Drone Scanner](https://help.dronetag.com/drone-scanner/) (Google Play or Apple App Store)
- [OpenDroneID OSM](https://play.google.com/store/apps/details?id=org.opendroneid.android_osm&hl=en&gl=US) (Google Play)

## Implementation

PX4 supplies Remote ID data as [Open Drone ID](https://mavlink.io/en/services/opendroneid.html) MAVLink messages to modules connected to a serial port, and as the equivalent `dronecan.remoteid` messages to modules connected to CAN.

### MAVLink Messages Sent by PX4

The following messages are streamed by default in the _Normal_, _Onboard_, _Config_ (USB) and _Onboard Low Bandwidth_ [MAVLink profiles](../mavlink/mavlink_profiles.md):

- [OPEN_DRONE_ID_LOCATION](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_LOCATION) (1Hz) - UAV status, location, altitude, course, speed, and height above the take-off position.
  - The status is "ground" or "airborne" (from the [land detector](../advanced_config/land_detector.md)), or "emergency" if a failsafe is active while the vehicle is armed.
  - Location, course, speed and time come from the GNSS receiver.
    The height is relative to the home position.
  - Fields for which there is no current data are set to their "unknown" value.
- [OPEN_DRONE_ID_SYSTEM](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_SYSTEM) (1Hz) - Operator location and altitude.
  - PX4 assumes that the operator is located at the vehicle home position, and reports the operator location type as "take-off".
    The message is sent once the home position is valid.
  - The operator [geodetic altitude](../concept/navigation_terminology_advanced.md#global-frame-ecef-wgs-84) and the timestamp need GNSS data.
    They are set to their "unknown" value (`-1000`m and `0`, respectively) until the receiver has a 3D fix and UTC time.
  - The classification type and the EU category and class are reported as "undeclared".
    Area (group/swarm) information is not provided.
- [OPEN_DRONE_ID_ARM_STATUS](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_ARM_STATUS) (1Hz) - Status of the Remote ID hardware, for display by a ground station.
  - This is only streamed if a DroneCAN Remote ID module is reporting its arm status.
    The arm status of a MAVLink Remote ID module is not handled by PX4, and only reaches the ground station if it is [forwarded](#mavlink-port-configuration).

The following message can be streamed on request (using [MAV_CMD_SET_MESSAGE_INTERVAL](https://mavlink.io/en/messages/common.html#MAV_CMD_SET_MESSAGE_INTERVAL)):

- [OPEN_DRONE_ID_BASIC_ID](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_BASIC_ID) - UAV identity information (see [Basic ID](#basic-id)).

### MAVLink Messages Handled by PX4

PX4 stores the latest value of the following messages (normally sent by a ground station) and passes them on to a DroneCAN Remote ID module:

- [OPEN_DRONE_ID_BASIC_ID](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_BASIC_ID) <Badge type="tip" text="PX4 v1.18" /> - UAV identity information.
- [OPEN_DRONE_ID_SELF_ID](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_SELF_ID) - Operator identity (plain text).
- [OPEN_DRONE_ID_OPERATOR_ID](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_OPERATOR_ID) - Operator identity.
- [OPEN_DRONE_ID_SYSTEM](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_SYSTEM) - Operator location/altitude, multiple aircraft information (group/swarm, if applicable), full timestamp and possible category/class information.

PX4 does not stream these messages itself (other than `OPEN_DRONE_ID_BASIC_ID`, on request).
A MAVLink Remote ID module only receives them from the ground station if they are [forwarded](#mavlink-port-configuration), which requires MAVLink forwarding to be enabled on both the ground station port and the Remote ID port.

PX4 also uses the `HEARTBEAT` of a MAVLink Remote ID module for the [arming check and failsafe](#arming-check-and-failsafe).

The following Open Drone ID MAVLink messages are not supported:

- [OPEN_DRONE_ID_AUTHENTICATION](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_AUTHENTICATION) - Provides authentication data for the UAV.
- [OPEN_DRONE_ID_SYSTEM_UPDATE](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_SYSTEM_UPDATE) - Subset of `OPEN_DRONE_ID_SYSTEM` that can be sent with information at higher rate.
- [OPEN_DRONE_ID_MESSAGE_PACK](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_MESSAGE_PACK) - Several encoded Open Drone ID messages in a single message.

### DroneCAN

The DroneCAN Remote ID interface is included in the DroneCAN driver by default (`CONFIG_UAVCAN_REMOTEID_CONTROLLER` in the [board configuration](../hardware/porting_guide_config.md)).
It sends the following `dronecan.remoteid` messages at 1Hz:

- `Location` - Same content as `OPEN_DRONE_ID_LOCATION`.
- `System` - The `OPEN_DRONE_ID_SYSTEM` received from a ground station, if there is one.
  Otherwise the same content as the `OPEN_DRONE_ID_SYSTEM` streamed by PX4 (operator at the home position).
- `BasicID` - UAV identity information (see [Basic ID](#basic-id)).
- `SelfID` and `OperatorID` - The `OPEN_DRONE_ID_SELF_ID` and `OPEN_DRONE_ID_OPERATOR_ID` received from a ground station.
  These are only sent after the corresponding MAVLink message has been received.

The `ArmStatus` reported by the module is streamed to the ground station as `OPEN_DRONE_ID_ARM_STATUS`.

### Basic ID

PX4 sends the last `OPEN_DRONE_ID_BASIC_ID` that it received from a ground station.
If none has been received, PX4 sends a serial number ([MAV_ODID_ID_TYPE_SERIAL_NUMBER](https://mavlink.io/en/messages/common.html#MAV_ODID_ID_TYPE_SERIAL_NUMBER)) generated from the flight controller's unique ID.
This fallback is not in the required ANSI/CTA-2063 format.

Boards that have dedicated Remote ID storage also have the [ODID_BID_SRC](../advanced_config/parameter_reference.md#ODID_BID_SRC) <Badge type="tip" text="main (PX4 v2.0)" /> parameter.
Setting this to `1` (Lock first received Basic ID) makes the UAV identity tamper resistant:

- The first serial number Basic ID that is received is written to write-once storage.
- The stored ID is then used in place of any Basic ID that is received later, including after a reboot.
- A DroneCAN module is not sent a Basic ID until one has been stored.

### Arming Check and Failsafe

PX4 can prevent arming and/or trigger an in-flight failsafe based on Remote ID health, using the [COM_ARM_ODID](../advanced_config/parameter_reference.md#COM_ARM_ODID) parameter (see [Remote ID Failsafe](../config/safety.md#remote-id-failsafe)).

The Remote ID is detected from the MAVLink `HEARTBEAT` messages of a component with type [MAV_TYPE_ODID](https://mavlink.io/en/messages/minimal.html#MAV_TYPE_ODID):

- The Remote ID is _missing_ if no heartbeat has been received for a few seconds.
- The Remote ID is _unhealthy_ if the heartbeat `system_status` is anything other than `MAV_STATE_STANDBY` or `MAV_STATE_ACTIVE`.

`OPEN_DRONE_ID_ARM_STATUS` and the DroneCAN `ArmStatus` are not used by the check.
This means that a module connected only via DroneCAN is reported as missing.

## Compliance

PX4 may not be compliant with the relevant specifications (which is why this feature is currently experimental).

Some known issues are:

- Vehicles must arm conditional on receiving the Remote ID [OPEN_DRONE_ID_ARM_STATUS](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_ARM_STATUS) message, with a status that indicates the Remote ID hardware is ready to broadcast.
  - PX4 does not use the arm status: arming is only conditional on the Remote ID device `HEARTBEAT`.
- Health of the Remote ID depends on both receiving a `HEARTBEAT` and the `OPEN_DRONE_ID_ARM_STATUS`.
  When flying, a non-armed status for the Remote ID must be published in [OPEN_DRONE_ID_LOCATION.status](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_LOCATION) as a Remote ID malfunction.
  - PX4 does not report a Remote ID malfunction in the location status.
- The serial number that PX4 sends when it has not received an [OPEN_DRONE_ID_BASIC_ID](https://mavlink.io/en/messages/common.html#OPEN_DRONE_ID_BASIC_ID) is in an invalid format (not ANSI/CTA-2063 format).
- The vehicle ID is expected to be tamper resistant.
  - This is only supported on boards that have the [ODID_BID_SRC](../advanced_config/parameter_reference.md#ODID_BID_SRC) parameter.
- The operator location is the vehicle home position, unless a DroneCAN module is used and the ground station supplies `OPEN_DRONE_ID_SYSTEM`.

## Troubleshooting

### CAN Remote ID Not Working

::: info
This information was tested with the CAN Cube ID from CubePilot.
It _should_ also apply to CAN Remote ID modules from other vendors.
:::

To confirm that the Remote ID is working:

- Check that the `OPEN_DRONE_ID_ARM_STATUS` message appears in the _QGroundControl_ [MAVLink Inspector](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/analyze_view/mavlink_inspector.html) (QGC **Analyze Tools > MAVLink Inspector**).
  PX4 only streams this message when a CAN Remote ID module is reporting its status.

  ::: info
  `OPEN_DRONE_ID_LOCATION` and `OPEN_DRONE_ID_SYSTEM` are streamed whether or not a Remote ID module is connected, so they do not show that the module is working.
  :::

- If the message is not present, check that the Remote ID node appears on the DroneCAN node list.

  Run the following command in the [_QGroundControl_ MAVLink Console](../debug/mavlink_shell.md#qgroundcontrol-mavlink-console):

  ```sh
  uavcan status
  ```

  The connected CAN nodes should appear in the list.
  If you only have one CAN component on your system (the Remote ID) the list might look like this:

  ```plain
  Online nodes (Node ID, Health, Mode):
     125 OK         OPERAT
  ```

  The nodes aren't "named" so if you have more than one CAN node you can compare the number of nodes shown with the number expected on your system to see if they match.
  Alternatively you can run `uavcan status` with the Remote ID connected and disconnected and compare the results (which has the benefit that you will then know the Remote ID module's node ID).

If the Remote ID CAN node is present and `OPEN_DRONE_ID_ARM_STATUS` is missing or reports an error, then the Remote ID itself may need to be configured:

1. Open _QGroundControl_.
2. Navigate to the [Application settings](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/general.html): **Application Settings > General > Miscellaneous**.
3. Select `Enable Remote ID`.
   The Remote ID tab should appear.

   ::: info
   If this option is not present you may be in a very recent version of QGC.
   In that case, open the view at: **Application Settings > Remote ID**.
   :::

4. Enter the information for Basic, Operator, and Self ID.

Once configured, check the MAVLink Inspector again.
The `OPEN_DRONE_ID_ARM_STATUS` message should now be present with a `status` of `0` ([MAV_ODID_ARM_STATUS_GOOD_TO_ARM](https://mavlink.io/en/messages/common.html#MAV_ODID_ARM_STATUS_GOOD_TO_ARM)).
If not, the `error` field explains what is missing.

## See Also

- [Remote Identification of Drones](https://www.faa.gov/uas/getting_started/remote_id) (FAA)
