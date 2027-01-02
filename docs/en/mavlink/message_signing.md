# MAVLink Message Signing

[MAVLink 2 message signing](https://mavlink.io/en/guide/message_signing.html) allows PX4 to cryptographically verify that incoming MAVLink messages originate from a trusted source (authentication).

::: info
This mechanism does not _encrypt_ the message payload.
:::

## Overview

When signing is enabled, PX4 appends a 13-byte [signature](https://mavlink.io/en/guide/message_signing.html#signature) to every outgoing MAVLink 2 message.

Signing uses a single secret key, shared by all MAVLink systems and components that communicate with each other: the ground station, PX4, and any companion computer, camera, or gimbal connected to it.

Incoming messages are checked against this key, and unsigned or incorrectly signed messages are rejected (with [exceptions for safety-critical messages](#unsigned-message-allowlist)).
Rejected messages are not forwarded to other links either.
This includes messages that PX4 does not know (for example custom messages), which are only forwarded if they are signed with the shared key.
Components that communicate through PX4 therefore need to use the same key as PX4.

The signing implementation is built into the MAVLink module and is always available, with no special build flags required.
The key is stored in an SD card:

- **No key on SD card**:
  Signing is disabled.
  All messages are sent unsigned and all incoming messages are accepted.
- **Valid key on SD card**:
  Signing is active on **all links** (including USB).
  Outgoing messages are signed.
  Incoming messages must be signed (with [exceptions](#unsigned-message-allowlist)).

## Enable/Disable Signing

Signing is controlled using the standard MAVLink [SETUP_SIGNING](https://mavlink.io/en/messages/common.html#SETUP_SIGNING) message (as per the [MAVLink signing specification](https://mavlink.io/en/guide/message_signing.html)):

- To **enable** signing, send a `SETUP_SIGNING` message with a valid key on any link when no key is currently provisioned (see [Key Provisioning](#key-provisioning)).
- To **disable** signing via MAVLink, send a `SETUP_SIGNING` message with an all-zero key and timestamp.
  This message **must be signed with the current active key**.
  An unsigned blank-key message is rejected.
- To **change** the signing key, send a `SETUP_SIGNING` message with the new key on any link.
  When signing is already active, the message must be signed with the current key.

::: warning
Signing key changes (enable, disable, or rotate) are **rejected while the vehicle is armed**.
The vehicle must be disarmed before signing configuration can be changed.
:::

::: tip
If the signing key is lost, you can still disable signing if you have physical access to the vehicle.
Either delete the key file (`/mavlink/mavlink-signing-key.bin`) from the SD card and reboot, or remove the SD card entirely.
:::

## Key Provisioning

The signing key is set by sending the MAVLink [SETUP_SIGNING](https://mavlink.io/en/messages/common.html#SETUP_SIGNING) message (ID 256) to PX4.
This message contains:

- A 32-byte secret key
- A 64-bit initial timestamp

PX4 accepts `SETUP_SIGNING` on **any link** (USB, telemetry radio, network, and so on).

When signing is **not active** (no key provisioned), the first `SETUP_SIGNING` with a valid key enables signing.
When signing is **already active**, key changes (including disabling) require that the `SETUP_SIGNING` message is signed with the current key.

Note that `SETUP_SIGNING` is rejected while the vehicle is armed (disarm before provisioning or changing keys).
`SETUP_SIGNING` is only applied if it is broadcast or addressed to PX4 (its target system and component).
As per the MAVLink specification, `SETUP_SIGNING` is never forwarded to other links.

## Key Storage

The secret key and timestamp are stored on the SD card at:

```txt
/mavlink/mavlink-signing-key.bin
```

This is the path on the card, which the vehicle mounts at `/fs/microsd`.
Boards without an SD card keep the file in the `mavlink` folder of their storage path, for example `/data/px4/mavlink/mavlink-signing-key.bin` on VOXL 2.

The file is a 40-byte binary file:

| Offset | Size     | Content                               |
| ------ | -------- | ------------------------------------- |
| 0      | 32 bytes | Secret key                            |
| 32     | 8 bytes  | Timestamp (`uint64_t`, little-endian) |

The file is created with mode `0600` (owner read/write only), and the containing `/mavlink/` directory is created with mode `0700` (owner only).

On startup, PX4 reads the key from this file.
If the file exists and contains a key that is not all zero, signing is activated automatically.
A file with an all-zero key is ignored, whatever its timestamp, because such a key authenticates nothing.

::: info
The timestamp in the file is set when `SETUP_SIGNING` is received.
After that, PX4 replaces it with the time of the latest signed message, as soon as that is more than 10 seconds newer (see [Replay protection](#replay-protection)).
Without a key, PX4 does not write the file.
:::

::: info
Storage of the key on the SD card means that signing can be disabled by removing the card.
Note that this requires physical access to the vehicle.
:::

## How It Works

### Initialization

1. The MAVLink module calls `MavlinkSignControl::start()` during startup.
2. The `/mavlink/` directory is created if it doesn't exist.
3. The `mavlink-signing-key.bin` file is opened if it exists.
4. If a valid key is found (a key that is not all zero), signing is activated: the signing struct is wired into the MAVLink library and outgoing messages are signed.
   PX4 adds the 10-second restart margin to the stored timestamp.
   If the [signing clock](#signing-clock) is later, PX4 uses that time instead.
5. If no valid key is found, the signing struct is left disconnected, and the MAVLink library does not sign messages.

### Outgoing Messages

When signing is active (valid key present), the `MAVLINK_SIGNING_FLAG_SIGN_OUTGOING` flag is set, which causes the MAVLink library to automatically append a [SHA-256 based signature](https://mavlink.io/en/guide/message_signing.html#signature) to every outgoing MAVLink 2 message.

When no key is present, outgoing messages have no signature.

### Incoming Messages

For each incoming message, the MAVLink library checks whether a valid signature is present.
If the message is unsigned or has an invalid signature, the library calls the `accept_unsigned` callback, which decides whether to accept or reject the message based on:

1. **Signing not active**: If no key has been loaded, all messages are accepted.
2. **Allowlisted message**: Certain [safety-critical messages](#unsigned-message-allowlist) are accepted, some of them only on links configured for a traffic receiver.

## Unsigned Message Allowlist

The following messages are accepted unsigned when signing is active.
They are safety-critical messages that may originate from systems that don't support signing:

| Message                                                                 | ID  | Accepted unsigned on                     | Reason                                                   |
| ----------------------------------------------------------------------- | --- | ---------------------------------------- | -------------------------------------------------------- |
| [HEARTBEAT](https://mavlink.io/en/messages/common.html#HEARTBEAT)       | 0   | All links                                | System discovery and liveness detection                  |
| [RADIO_STATUS](https://mavlink.io/en/messages/common.html#RADIO_STATUS) | 109 | All links                                | Radio link status from SiK radios and other radio modems |
| [ADSB_VEHICLE](https://mavlink.io/en/messages/common.html#ADSB_VEHICLE) | 246 | Links in `ADS-B/Traffic (uAvionix)` mode | ADS-B traffic information for collision avoidance        |
| [COLLISION](https://mavlink.io/en/messages/common.html#COLLISION)       | 247 | Links in `ADS-B/Traffic (uAvionix)` mode | Collision threat warnings                                |

Traffic receivers generally can't sign, but unsigned traffic accepted on any link would let anyone on a telemetry or network link inject phantom aircraft into [traffic avoidance](../peripherals/adsb_flarm.md).
Unsigned `ADSB_VEHICLE` and `COLLISION` are therefore only accepted on a link whose [MAV_X_MODE](../advanced_config/parameter_reference.md#MAV_0_MODE) is set to `ADS-B/Traffic (uAvionix)`, which is how a traffic receiver on a serial port should be configured.
On all other links they must be signed like any other message.

## Security Considerations

### Signing is enforced on all links

When signing is active, **all links require signed messages**.
This means:

- An attacker cannot send unsigned commands on any link.
- Unsigned or incorrectly signed messages are not forwarded, so they don't reach components connected through PX4 (for example a companion computer), even if those don't check signatures themselves.
- Changing or disabling the key requires sending a `SETUP_SIGNING` message **signed with the current key**.
- Signing can be disabled via MAVLink by sending a signed `SETUP_SIGNING` with an all-zero key.

### One shared key

The key is symmetric: every device that holds it can both verify and sign messages, as any system and component ID.
Signing therefore authenticates that a message comes from a device holding the key, not which device sent it.
Only provision the key on devices you trust.

### Armed guard

`SETUP_SIGNING` is rejected while the vehicle is armed.
This prevents the signing configuration from being changed during flight, whether by accident or by an attacker who has obtained the key.

### Lost key recovery

A ground station that does not have the key can still show the vehicle and its telemetry.
_QGroundControl_, for example, accepts signed messages without checking them when it has no key.
Other ground stations may drop the signed messages and show no vehicle at all.
In both cases PX4 rejects everything that ground station sends apart from the [allowlisted messages](#unsigned-message-allowlist), so its requests get no answer and, for example, the parameter download never completes.
To connect, give the ground station the key, or delete the key file as described below.

If the signing key is lost on the GCS side and no device has the current key:

- **Remove the SD card** and delete `/mavlink/mavlink-signing-key.bin`, then reboot.
- **Reflash via SWD/JTAG** if the SD card is not accessible.

::: warning
There is no software-only recovery path for a lost key.
This is intentional: any MAVLink-based recovery mechanism would also be available to an attacker.
Physical access to the SD card or debug port is required.
:::

### Signing clock

PX4 samples the system clock once before the first MAVLink receiver starts.
It uses that UTC time if it can be represented in [MAVLink signing timestamps](https://mavlink.io/en/guide/message_signing.html#timestamp).
Later `SYSTEM_TIME` messages do not set the signing clock.

If [SYS_TIME_SRC](../advanced_config/parameter_reference.md#SYS_TIME_SRC) allows GPS time, PX4 also checks UTC from a recent, usable 3D or better fix on the selected GNSS receiver.
A new fix can advance the clock but cannot move it backwards.
All links share this clock, including USB links opened after a fix is lost.
Without a valid time source, PX4 still uses the saved timestamp and its 10-second restart margin.

A ground station that uses its own clock should have the correct UTC time.
The MAVLink library checks that the first signed message from each sender on a link is no more than one minute behind PX4.
The [restart check](#replay-protection) still applies even if the clock is behind the stored timestamp.

### Replay protection

Every signed message contains the time when it was signed.
PX4 rejects a message that is not newer than the last one from the same sender.

To keep this protection after a reboot or power loss, PX4 stores the time of the latest signed message in the [key file](#key-storage), as soon as that is more than 10 seconds newer than the stored time.
After a restart, signed messages must be more than 10 seconds newer than the stored time and pass the signing clock check.

A recorded message can still be accepted in these cases:

- **PX4 never received it**, for example because PX4 was off or out of range.
  It can be replayed until PX4 receives a newer message from the same sender on the same link.
- **PX4 could not write the key file.**
  PX4 reports `MAVLink signing: key file not saved, check SD card` and keeps trying.
  Until that works, messages since the last successful write can be replayed after a reboot.
- **It is from before an update** from a PX4 version that does not store the time.
  Reboot once after a ground station with the key has been connected, or provision a new key.
- **Its key is used again**, after another key or after signing was disabled.
  Always provision a new key.

A ground station has to sign with a time that PX4 accepts:

- _QGroundControl_ and MAVSDK use the time of PX4 if it is later than their own clock, as the [MAVLink signing specification](https://mavlink.io/en/guide/message_signing.html#timestamp) asks.
  PX4 accepts their commands right after a reboot.
- If a ground station only uses its own clock, PX4 ignores its commands until this clock is more than 10 seconds past the stored time.
  After a quick reboot this can take a few seconds even if the clock is correct.

Give each ground station its own system ID, because PX4 compares the times of all messages with the same IDs.

If PX4 reports `MAVLink signing: change not saved, try again`, the new key is lost at the next reboot, and the old one is back.

If a sender had a wrong clock, the stored time can be far ahead of the real time, and PX4 then rejects senders with the right time.
To go back, correct that clock, [delete the key file and reboot](#lost-key-recovery), and provision a new key.

### Other considerations

- **Initial key provisioning**: When no key is provisioned, `SETUP_SIGNING` is accepted unsigned on any link.
  Once a key is active, subsequent changes require a signed message.
  Provision the initial key over a trusted connection, such as USB.
- **Key not exposed via parameters**: The secret key is stored in a separate file on the SD card, not as a MAVLink parameter, so it cannot be read back through the parameter protocol.
- **SD card access**: Anyone with physical access to the SD card can read or modify the `mavlink-signing-key.bin` file, or remove the card entirely to disable signing.
  Ensure physical security of the vehicle if signing is used as a security control.
- **No encryption**: Message signing provides **authentication and integrity only**.
  Messages are still sent in plaintext.
  An eavesdropper can read all message contents (telemetry, commands, parameters, missions) but cannot forge or modify them without the key.
- **Allowlisted messages bypass signing**: A small set of [safety-critical messages](#unsigned-message-allowlist) are accepted unsigned.
  An attacker can spoof `HEARTBEAT` and `RADIO_STATUS` on any link, and `ADSB_VEHICLE` and `COLLISION` on a link configured for a traffic receiver, even when signing is active.

### What signing does NOT protect against

| Attack                                                | Why                                                                     |
| ----------------------------------------------------- | ----------------------------------------------------------------------- |
| Eavesdropping                                         | Messages are not encrypted                                              |
| SD card extraction                                    | Key file is readable by anyone with physical access                     |
| Spoofed `HEARTBEAT`/`RADIO_STATUS`/`ADSB`/`COLLISION` | These are allowlisted unsigned (traffic only on traffic receiver links) |
| Replay of messages that PX4 never received            | For example sent while PX4 was off or out of range                      |
| Lost key without SD card access                       | Requires SWD reflash                                                    |
| Key rotation                                          | No automatic mechanism; manual re-provisioning required                 |
| In-flight key changes                                 | `SETUP_SIGNING` rejected while armed                                    |
