#!/usr/bin/env python3
############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

"""Flash DroneCAN nodes through a PX4 flight controller.

Connect the flight controller over USB and the node to one of its CAN ports,
then pass the node's firmware (a .uavcan.bin). The script uploads it to the
SD card over MAVLink FTP, lets PX4 flash every node on the bus with the
file's board ID, and checks that each node comes back with the file's image
CRC. It then offers to flash another unit. On exit it removes the file from
the SD card, so the flight controller doesn't flash nodes it meets later.

The flight controller needs PX4 v1.18 or later, an SD card and UAVCAN_ENABLE
2 or 3 (the script offers to set it). Downgrades work like upgrades.

Requires pymavlink.

Examples:
    Tools/dronecan_fw_update.py build/ark_can-gps_default/ark_can-gps_default.uavcan.bin
    Tools/dronecan_fw_update.py --port /dev/ttyACM0 cuav_can-gps-v1_default.uavcan.bin
"""

import argparse
import fnmatch
import os
import random
import re
import struct
import sys
import time
import zlib

os.environ.setdefault("MAVLINK20", "1")

try:
    from pymavlink import mavutil
except ImportError as e:
    print("Failed to import pymavlink: " + str(e))
    print("")
    print("You may need to install it with:")
    print("    pip3 install --user pymavlink")
    print("")
    sys.exit(2)

# pymavlink: add_message() can TypeError on instanced telemetry (BATTERY_STATUS, ...).
_orig_add_message = mavutil.add_message


def _safe_add_message(messages, mtype, msg):
    try:
        _orig_add_message(messages, mtype, msg)
    except TypeError:
        messages[mtype] = msg


mavutil.add_message = _safe_add_message

UFW_DIR = "/fs/microsd/ufw"
ROMFS_FW_DIR = "/etc/uavcan/fw"
APP_DESCRIPTOR_SIGNATURE = bytes([0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06])

NODE_WAIT_TIMEOUT = 60  # s, for a node with the file's board ID to appear
UPDATE_TIMEOUT = 300  # s, per round of units
OFFLINE_TIMEOUT = 30  # s, a flashing node can drop off the bus while it reboots
SETTLE_TIME = 10  # s, with no new flash after PX4 rereads the node's info, so its image CRC matches the file
MAX_FLASHES = 3  # per unit and round; more means PX4 keeps finding a CRC mismatch
NODE_OFFLINE_DETECT = 4  # s, PX4 lists a node for 3 s after its last NodeStatus

ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


class ToolError(Exception):
    pass


def ask(question, default=False):
    hint = "[Y/n]" if default else "[y/N]"

    try:
        answer = input(f"{question} {hint} ").strip().lower()

    except EOFError:
        return default

    return default if not answer else answer in ("y", "yes")


def format_version(major, minor, vcs_commit):
    return f"{major}.{minor} ({vcs_commit:08x})"


class Firmware:
    """A node image and the app descriptor PX4 matches it by."""

    def __init__(self, path):
        with open(path, "rb") as f:
            self.data = f.read()

        self.name = os.path.basename(path)

        # PX4 looks for the descriptor on 8-byte boundaries
        offset = self.data.find(APP_DESCRIPTOR_SIGNATURE)

        while offset >= 0 and offset % 8:
            offset = self.data.find(APP_DESCRIPTOR_SIGNATURE, offset + 1)

        if offset < 0 or offset + 32 > len(self.data):
            raise ToolError(f"{self.name} has no app descriptor: use the node's .uavcan.bin")

        (self.image_crc, self.image_size, self.vcs_commit, self.major, self.minor,
         self.board_id) = struct.unpack_from("<QIIBBH", self.data, offset + 8)

        if self.image_crc == 0:
            raise ToolError(f"{self.name} has an empty image CRC: use the node's .uavcan.bin, not the .bin")

        self.version = format_version(self.major, self.minor, self.vcs_commit)


def version_from_device_information(version_string):
    try:
        major, minor, vcs = (int(x) for x in version_string.split("."))
        return format_version(major, minor, vcs)

    except ValueError:
        return version_string


def nuttx_crc32(data):
    # PX4 answers CalcFileCRC32 with NuttX crc32part(): the CRC-32 table, seed 0, no final inversion
    return zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF


class FtpError(ToolError):
    NAMES = {1: "failed", 2: "failed (errno {errno})", 3: "invalid data size", 4: "invalid session",
             5: "no sessions available", 6: "end of file", 7: "unknown command", 8: "file exists",
             9: "file protected", 10: "file not found"}

    def __init__(self, what, data):
        self.code = data[0] if data else 1
        errno = data[1] if len(data) > 1 else 0
        super().__init__(f"{what}: " + self.NAMES.get(self.code, f"error {self.code}").format(errno=errno))


class Ftp:
    """Minimal synchronous MAVLink FTP client for the operations this tool needs."""

    TERMINATE_SESSION, RESET_SESSIONS, LIST_DIRECTORY = 1, 2, 3
    CREATE_FILE, WRITE_FILE, REMOVE_FILE, RENAME, CALC_FILE_CRC32 = 6, 7, 8, 13, 14
    ACK, NAK = 128, 129
    ERR_EOF, ERR_FILE_NOT_FOUND = 6, 10
    HEADER = struct.Struct("<HBBBBBxI")
    MAX_DATA = 239

    def __init__(self, link):
        self._link = link
        # PX4 repeats its last reply to a request whose sequence number follows it, so a fixed start could
        # collect a reply left over from an earlier run
        self._seq = random.randint(0, 0xFFFF)

    def _request(self, opcode, data=b"", offset=0, session=0, what="", timeout=1.0, retries=5):
        mav = self._link.mav
        self._seq = (self._seq + 1) & 0xFFFF
        payload = self.HEADER.pack(self._seq, session, opcode, len(data), 0, 0, offset) + data
        payload += bytes(251 - len(payload))
        expected_seq = (self._seq + 1) & 0xFFFF

        for _ in range(retries):
            mav.mav.file_transfer_protocol_send(0, mav.target_system, mav.target_component, payload)
            deadline = time.monotonic() + timeout

            while (remaining := deadline - time.monotonic()) > 0:
                msg = mav.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=remaining)

                if msg is None:
                    break

                reply = bytes(msg.payload)
                seq, _, reply_opcode, size, req_opcode, _, _ = self.HEADER.unpack_from(reply)

                if seq != expected_seq or req_opcode != opcode:
                    continue

                reply_data = reply[self.HEADER.size:self.HEADER.size + size]

                if reply_opcode == self.NAK:
                    raise FtpError(what, reply_data)

                return reply_data

        raise ToolError(f"{what}: no FTP reply from the flight controller")

    def reset_sessions(self):
        self._request(self.RESET_SESSIONS, what="reset FTP sessions")

    def list_dir(self, path):
        """Returns {name: size} for files and {name: None} for directories, or None if path doesn't exist.

        Names are lower case: the SD card is FAT, which lists a short name like 89.bin as 89.BIN.
        """
        entries = {}
        index = 0

        while True:
            try:
                data = self._request(self.LIST_DIRECTORY, path.encode(), offset=index, what=f"list {path}")

            except FtpError as e:
                if e.code == self.ERR_EOF:
                    return entries

                if e.code == self.ERR_FILE_NOT_FOUND:
                    return None

                raise

            batch = [entry for entry in data.split(b"\0") if entry]

            if not batch:
                return entries

            for entry in batch:
                index += 1
                kind, text = entry[:1], entry[1:].decode(errors="replace").lower()

                if kind == b"F":
                    name, _, size = text.partition("\t")
                    entries[name] = int(size or 0)

                elif kind == b"D":
                    entries[text] = None

    def upload(self, data, path, progress=None):
        self.reset_sessions()
        self._request(self.CREATE_FILE, path.encode(), what=f"create {path}")

        try:
            for offset in range(0, len(data), self.MAX_DATA):
                self._request(self.WRITE_FILE, data[offset:offset + self.MAX_DATA], offset=offset,
                              what=f"write {path}")

                if progress:
                    progress(min(offset + self.MAX_DATA, len(data)), len(data))

        finally:
            self._request(self.TERMINATE_SESSION, what="close FTP session")

    def crc32(self, path):
        return struct.unpack("<I", self._request(self.CALC_FILE_CRC32, path.encode(), what=f"CRC of {path}",
                                                 timeout=5.0)[:4])[0]

    def remove(self, path):
        self._request(self.REMOVE_FILE, path.encode(), what=f"remove {path}")

    def rename(self, old, new):
        self._request(self.RENAME, old.encode() + b"\0" + new.encode(), what=f"rename {old}")


class Shell:
    """NSH over MAVLink SERIAL_CONTROL."""

    PROMPT = "nsh> "

    def __init__(self, link):
        self._link = link
        self.run("", timeout=5)

    def _write(self, text, flags):
        data = text.encode()

        for i in range(0, max(len(data), 1), 70):
            chunk = list(data[i:i + 70])
            self._link.mav.mav.serial_control_send(mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL, flags, 0, 0, len(chunk),
                                                   chunk + [0] * (70 - len(chunk)))

    def run(self, command, timeout=10):
        """Runs command and returns its output, without the echo and prompt."""
        mav = self._link.mav

        while mav.recv_match(type="SERIAL_CONTROL", blocking=False):
            pass

        self._write(command + "\n", mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE |
                    mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND)
        raw = b""
        deadline = time.monotonic() + timeout

        while (remaining := deadline - time.monotonic()) > 0:
            msg = mav.recv_match(type="SERIAL_CONTROL", blocking=True, timeout=min(remaining, 0.5))

            if msg is not None and msg.count:
                raw += bytes(msg.data[:msg.count])
                text = ANSI_ESCAPE.sub("", raw.decode(errors="replace")).replace("\r", "")

                if text.endswith(self.PROMPT):
                    output = text[:-len(self.PROMPT)]
                    # drop the echoed command line
                    return output.split("\n", 1)[1] if command and "\n" in output else output

        raise ToolError(f"no reply from the flight controller's shell to '{command}'")

    def close(self):
        self._write("", 0)


class Link:
    """The MAVLink connection to the flight controller's autopilot."""

    def __init__(self, port, baudrate):
        self.port = port
        self.baudrate = baudrate
        self.mav = None
        self.connect()

    def connect(self, timeout=10):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            try:
                self.mav = mavutil.mavlink_connection(self.port, baud=self.baudrate, autoreconnect=True)
                break

            except OSError:
                time.sleep(0.5)

        else:
            raise ToolError(f"can't open {self.port}")

        while (remaining := deadline - time.monotonic()) > 0:
            hb = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)

            if hb is not None and hb.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1 \
               and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                self.mav.target_system = hb.get_srcSystem()
                self.mav.target_component = hb.get_srcComponent()
                self.heartbeat = hb
                return

        raise ToolError(f"no heartbeat from a flight controller on {self.port}")

    def close(self):
        if self.mav is not None:
            self.mav.close()
            self.mav = None

    def armed(self):
        hb = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=2) or self.heartbeat
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def px4_version(self):
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                       mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                       mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
        msg = self.mav.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=5)

        if msg is None:
            raise ToolError("the flight controller didn't send AUTOPILOT_VERSION")

        v = msg.flight_sw_version
        return (v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF

    def param_int(self, name):
        self.mav.mav.param_request_read_send(self.mav.target_system, self.mav.target_component, name.encode(), -1)
        deadline = time.monotonic() + 5

        while (remaining := deadline - time.monotonic()) > 0:
            msg = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=remaining)

            if msg is not None and msg.param_id == name:
                # PX4 sends integer parameters bit-cast into the float field
                return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]

        raise ToolError(f"the flight controller didn't send {name}")

    def reboot(self):
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                       mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(1)
        self.close()
        # the USB port goes away while the bootloader runs
        time.sleep(5)
        self.connect(timeout=30)


def find_port():
    patterns = ["*PX4*", "*FMU*", "*Pixhawk*", "*Cube*", "*usbmodem*"]
    ports = [p.device for p in mavutil.auto_detect_serial(preferred_list=patterns)
             if any(fnmatch.fnmatch(p.device, pat) or fnmatch.fnmatch(p.description or "", pat) for pat in patterns)]
    ports = [p for p in ports if not re.search(r"BL[_ ]|bootloader", p, re.IGNORECASE)]

    # the same device appears as /dev/ttyACMx and under /dev/serial/by-id, which survives a reboot
    by_id = {}

    for p in ports:
        by_id.setdefault(os.path.realpath(p), p)

        if "/by-id/" in p:
            by_id[os.path.realpath(p)] = p

    ports = sorted(set(by_id.values()))

    if len(ports) == 1:
        return ports[0]

    if not ports:
        raise ToolError("no flight controller found on USB: connect it or pass --port")

    raise ToolError("several serial ports found, pass one with --port:\n  " + "\n  ".join(ports))


def parse_online_nodes(status_output):
    """{node_id: mode} from the 'Online nodes' table of 'uavcan status'."""
    nodes = {}
    table = status_output.split("Online nodes", 1)

    if len(table) < 2:
        return nodes

    for line in table[1].splitlines()[1:]:
        match = re.match(r"\s+(\d+)\s+(OK|WARN|ERR|CRIT)\s+(\S+)", line)

        if match:
            nodes[int(match.group(1))] = match.group(3)

        elif line.strip():
            break

    return nodes


def parse_device_information(listener_output):
    """{node_id: fields} for the DroneCAN nodes in 'listener device_information' output."""
    nodes = {}

    for block in listener_output.split("TOPIC: device_information")[1:]:
        fields = dict(re.findall(r'^\s+(\w+): "?(.*?)"?\s*$', block, re.MULTILINE))
        match = re.search(r"UAVCAN:\d+ \(0x([0-9A-Fa-f]+)\)", fields.get("device_id", ""))

        if not match:
            continue

        try:
            hw_major, hw_minor = (int(x) for x in fields.get("hardware_version", "").split("."))

        except ValueError:
            continue

        nodes[int(match.group(1), 16)] = {
            "name": fields.get("name", ""),
            "firmware_version": fields.get("firmware_version", ""),
            "board_id": (hw_major << 8) | hw_minor,
            "serial": fields.get("serial_number", ""),
        }

    return nodes


class Unit:
    def __init__(self, node_id, now):
        self.node_id = node_id
        self.serial = ""
        self.name = ""
        self.start = now
        self.flashes = 0
        self.mode = None
        self.offline_since = None
        self.checked_at = None
        self.result = None
        self.ok = False

    def label(self):
        return f"node {self.node_id}" + (f" ({self.name} {self.serial})" if self.serial else "")


class Updater:
    def __init__(self, link, shell, firmware):
        self._link = link
        self._shell = shell
        self._fw = firmware
        self._info = {}
        self.units = []
        self.verified = set()  # serials

    def flashing(self):
        return [unit for unit in self.units if unit.result is None and unit.flashes]

    def _poll(self):
        modes = parse_online_nodes(self._shell.run("uavcan status"))
        # PX4 publishes one entry a second, round-robin over every node's sensors
        self._info.update(parse_device_information(self._shell.run("listener device_information -n 2")))
        return modes

    def _unit_for(self, node_id, serial, modes, now):
        """The unit a node belongs to, or None while the unit is still listed under its previous node ID.

        A unit can change node ID mid-update: a bootloader that took a dynamic node ID hands over to an
        application with a static one. So a unit whose node went offline is matched by serial number.
        """
        pending = [unit for unit in self.units if unit.result is None]

        def online(unit):
            return modes.get(unit.node_id, "OFFLN") != "OFFLN"

        for unit in pending:
            if unit.node_id == node_id and (not serial or not unit.serial or unit.serial == serial):
                return unit

        # a unit this round already finished
        for unit in self.units:
            if unit.result is not None and unit.node_id == node_id and (not serial or unit.serial == serial):
                return None

        for unit in pending:
            if serial and unit.serial == serial:
                return None if online(unit) else unit

        # a bootloader has no device_information, so a unit flashed straight after it joined has no serial yet
        for unit in pending:
            if serial and not unit.serial and unit.flashes and not online(unit):
                return unit

        unit = Unit(node_id, now)
        self.units.append(unit)
        return unit

    def update_round(self):
        """Waits for the nodes with the firmware's board ID and sees each through its update."""
        self.units = []
        # a node that replaced another can carry its node ID, and the old node's entry with it
        self._info = {}
        start = time.monotonic()

        while True:
            now = time.monotonic()
            modes = self._poll()

            for node_id, mode in modes.items():
                info = self._info.get(node_id)

                if mode == "OFFLN" or (info is None and mode != "SW_UPD"):
                    continue

                if info is not None and info["board_id"] != self._fw.board_id:
                    # flashed from another file in the SD card's firmware directory
                    for unit in self.units:
                        if unit.node_id == node_id and not unit.serial and unit.result is None:
                            unit.result = "other board"
                            unit.ok = True

                    continue

                unit = self._unit_for(node_id, info["serial"] if info else "", modes, now)

                if unit is None:
                    continue

                if unit.node_id != node_id:
                    print(f"{unit.label()}: moved to node {node_id}")
                    unit.node_id = node_id
                    unit.checked_at = None

                if info is not None and not unit.serial:
                    self._identify(unit, info)

            if not self.units:
                if now - start > NODE_WAIT_TIMEOUT:
                    self._explain_no_node(modes)
                    return []

                continue

            for unit in self.units:
                if unit.result is None:
                    self._step(unit, modes.get(unit.node_id, "OFFLN"), now)

            if all(unit.result is not None for unit in self.units):
                return self.units

            if now - start > UPDATE_TIMEOUT:
                for unit in self.units:
                    if unit.result is None:
                        self._finish(unit, False, f"timed out in mode {unit.mode}")

                return self.units

    def _identify(self, unit, info):
        unit.serial, unit.name = info["serial"], info["name"]

        # PX4 v1.18.0 keeps the first GetNodeInfo a node answers, so the version of a unit flashed in this
        # session is out of date
        if unit.serial in self.verified:
            print(f"{unit.label()}: found")

        else:
            print(f"{unit.label()}: found, reports {version_from_device_information(info['firmware_version'])}")

    def _step(self, unit, mode, now):
        if mode == "OFFLN":
            unit.offline_since = unit.offline_since or now

            if not unit.flashes:
                print(f"{unit.label()}: left the bus")
                unit.result = "left"
                unit.ok = True

            elif now - unit.offline_since > OFFLINE_TIMEOUT:
                self._finish(unit, False, "left the bus during the update")

            return

        unit.offline_since = None

        if mode == "SW_UPD" and unit.mode != "SW_UPD":
            unit.flashes += 1

            if unit.flashes > MAX_FLASHES:
                self._finish(unit, False, f"flashed {MAX_FLASHES} times and PX4 still finds a different image CRC")
                return

            print(f"{unit.label()}: flashing {self._fw.version}")

        unit.mode = mode

        if mode != "OPERAT":
            unit.checked_at = None
            return

        if not unit.serial:
            return

        # PX4 flashes a node as soon as it reads an image CRC in the node's info that differs from the file's.
        # Have it reread the info: if no flash follows, the node runs this image.
        if unit.checked_at is None:
            self._shell.run("uavcan update")
            unit.checked_at = now

        elif now - unit.checked_at >= SETTLE_TIME:
            if unit.flashes:
                self._finish(unit, True,
                             f"updated to {self._fw.version} in {now - unit.start:.0f} s, image CRC matches")

            else:
                self._finish(unit, True, f"already runs {self._fw.version}, image CRC matches")

    def _finish(self, unit, ok, result):
        unit.ok = ok
        unit.result = result

        if ok:
            self.verified.add(unit.serial)

        print(f"{unit.label()}: {'OK' if ok else 'FAILED'}, {result}")

    def _explain_no_node(self, modes):
        print(f"No node with board ID {self._fw.board_id} appeared within {NODE_WAIT_TIMEOUT} s.")

        others = [f"  node {nid}: {self._info[nid]['name']}, board ID {self._info[nid]['board_id']}"
                  for nid, mode in modes.items() if mode != "OFFLN" and nid in self._info]

        if others:
            print("Nodes on the bus:\n" + "\n".join(others))

        print("Check the node's CAN cable and power. If this flight controller has given node IDs to more than "
              "about 100 nodes, its node ID table is full and new nodes get no ID: delete /fs/microsd/uavcan.db "
              "and reboot it.")


def show_progress(done, total):
    if sys.stdout.isatty():
        print(f"\rUploading {done * 100 // total:3d}%", end="" if done < total else "\n", flush=True)


def ensure_uavcan_servers(link):
    value = link.param_int("UAVCAN_ENABLE")

    if value >= 2:
        return

    print(f"UAVCAN_ENABLE is {value}: PX4 only flashes nodes with 2 or 3.")

    if not ask("Set UAVCAN_ENABLE to 2 and reboot the flight controller?", default=True):
        raise ToolError("UAVCAN_ENABLE must be 2 or 3")

    link.mav.mav.param_set_send(link.mav.target_system, link.mav.target_component, b"UAVCAN_ENABLE",
                                struct.unpack("<f", struct.pack("<i", 2))[0],
                                mavutil.mavlink.MAV_PARAM_TYPE_INT32)

    if link.param_int("UAVCAN_ENABLE") != 2:
        raise ToolError("couldn't set UAVCAN_ENABLE")

    print("Rebooting the flight controller")
    link.reboot()


def stage_firmware(ftp, fw, target):
    """Uploads the image next to target and renames it into place, so PX4 never reads a partial file."""
    if ftp.list_dir(UFW_DIR) is None:
        raise ToolError(f"{UFW_DIR} doesn't exist: check the flight controller's SD card")

    romfs = ftp.list_dir(ROMFS_FW_DIR) or {}

    if f"{fw.board_id}.bin" in romfs:
        print(f"Note: the flight controller's ROMFS has {ROMFS_FW_DIR}/{fw.board_id}.bin. Once this script removes "
              f"its file from the SD card, PX4 flashes that image into board ID {fw.board_id} nodes again.")

    staging = target + ".part"
    t0 = time.monotonic()
    ftp.upload(fw.data, staging, progress=show_progress)

    if ftp.crc32(staging) != nuttx_crc32(fw.data):
        raise ToolError("the file on the SD card doesn't match the local file")

    if os.path.basename(target) in (ftp.list_dir(UFW_DIR) or {}):
        ftp.remove(target)

    ftp.rename(staging, target)
    print(f"Uploaded {len(fw.data)} bytes to {target} in {time.monotonic() - t0:.0f} s, CRC verified")


def remove_firmware(ftp, target):
    name = os.path.basename(target)

    # PX4 logs an error for each file it fails to unlink, so only remove what's there
    for path in (target + ".part", target):
        if os.path.basename(path) in (ftp.list_dir(UFW_DIR) or {}):
            ftp.remove(path)

    left = ftp.list_dir(UFW_DIR) or {}

    if name in left or name + ".part" in left:
        raise ToolError(f"{target} is still on the SD card")

    print(f"Removed {target} from the SD card")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("firmware", help="node firmware with a PX4 app descriptor (.uavcan.bin)")
    parser.add_argument("--port", "-p", help="MAVLink connection: serial device, udp:IP:PORT or tcp:IP:PORT "
                        "(default: the flight controller found on USB)")
    parser.add_argument("--baudrate", "-b", type=int, default=57600, help="serial baud rate (default: %(default)s)")
    args = parser.parse_args()

    try:
        fw = Firmware(args.firmware)

    except (OSError, ToolError) as e:
        print(f"Error: {e}")
        return 1

    print(f"{fw.name}: board ID {fw.board_id}, version {fw.version}, image CRC {fw.image_crc:016x}")

    link = None
    shell = None
    ftp = None
    target = f"{UFW_DIR}/{fw.board_id}.bin"
    staged = False
    failed = False
    updater = None

    try:
        port = args.port or find_port()
        print(f"Connecting to {port}")
        link = Link(port, args.baudrate)

        if link.heartbeat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4:
            raise ToolError("the flight controller doesn't run PX4")

        version = link.px4_version()

        # device_information, the only place a node's board ID shows up over MAVLink, arrived in PX4 v1.18
        if version[:2] < (1, 18):
            raise ToolError("the flight controller runs PX4 v%d.%d.%d: this script needs v1.18 or later" % version)

        if link.armed():
            raise ToolError("the flight controller is armed: PX4 doesn't flash nodes while armed")

        ensure_uavcan_servers(link)
        shell = Shell(link)
        ftp = Ftp(link)

        existing = (ftp.list_dir(UFW_DIR) or {}).get(f"{fw.board_id}.bin")

        if existing is not None and ftp.crc32(target) != nuttx_crc32(fw.data):
            print(f"{target} already holds a different image ({existing} bytes). This script replaces it and "
                  f"removes it when done.")

            if not ask("Continue?"):
                return 1

        staged = True
        stage_firmware(ftp, fw, target)
        # PX4 rereads every node's info and flashes those whose image CRC differs
        shell.run("uavcan update")
        updater = Updater(link, shell, fw)

        while True:
            units = updater.update_round()
            failed |= not units or not all(unit.ok for unit in units)

            if not ask("Update another unit?") or not ask("Connect the next unit. Ready?", default=True):
                break

            shell.run("uavcan update")
            # let PX4 drop the unit that was just disconnected
            time.sleep(NODE_OFFLINE_DETECT)

        print(f"{len(updater.verified)} unit(s) verified on {fw.version}" + (", some failed" if failed else ""))

    except KeyboardInterrupt:
        print("\nAborted")
        failed = True

        for unit in updater.flashing() if updater else []:
            print(f"{unit.label()} was interrupted mid-flash and stays in its bootloader until it's flashed again")

    except ToolError as e:
        print(f"Error: {e}")
        failed = True

    except OSError as e:
        print(f"Error: lost the flight controller: {e}")
        failed = True

    finally:
        if staged:
            try:
                remove_firmware(ftp, target)

            except (ToolError, OSError) as e:
                print(f"Error: {e}")
                print(f"Delete {target} from the SD card, or the flight controller flashes it into every board ID "
                      f"{fw.board_id} node it meets.")
                failed = True

        try:
            if shell is not None:
                shell.close()

            if link is not None:
                link.close()

        except OSError:
            pass

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
