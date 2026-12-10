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
With --keep it leaves the file, and the flight controller flashes it into
every node with the file's board ID it meets.

It replaces or removes the file only while no node is flashing, since that
breaks the node's transfer.

The flight controller needs PX4 v1.18 or later, an SD card and UAVCAN_ENABLE
2 or 3 (the script offers to set it). Downgrades work like upgrades.

Requires MAVSDK 4 or later, the Python package without mavsdk_server.

Examples:
    Tools/dronecan_fw_update.py build/ark_can-gps_default/81-1.18.*.uavcan.bin
    Tools/dronecan_fw_update.py --port /dev/ttyACM0 cuav_can-gps-v1_default.uavcan.bin
"""

import argparse
import glob
import os
import queue
import re
import struct
import sys
import tempfile
import threading
import time

try:
    from mavsdk import Autopilot, ComponentType, Configuration, ConnectionResult, LogLevel, Mavsdk, MavsdkError, \
        log_subscribe
    from mavsdk.plugins.action import Action, ActionError, ActionResult
    from mavsdk.plugins.ftp import FilesystemEntry, Ftp, FtpError, FtpResult
    from mavsdk.plugins.info import Info, InfoError, InfoResult
    from mavsdk.plugins.param import Param
    from mavsdk.plugins.shell import Device, Shell
    from mavsdk.plugins.telemetry import Telemetry
except ImportError as e:
    print("Failed to import MAVSDK: " + str(e))
    print("")
    print("This script needs MAVSDK 4 or later. You may need to install it with:")
    print('    pip3 install --user --upgrade "mavsdk>=4"')
    print("")
    sys.exit(2)

UFW_DIR = "/fs/microsd/ufw"
ROMFS_FW_DIR = "/etc/uavcan/fw"
APP_DESCRIPTOR_SIGNATURE = bytes([0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06])

NODE_WAIT_TIMEOUT = 60  # s, for a node with the file's board ID to appear
UPDATE_TIMEOUT = 300  # s, per round of units
OFFLINE_TIMEOUT = 30  # s, a flashing node can drop off the bus while it reboots
SETTLE_TIME = 10  # s, with no new flash after PX4 rereads the node's info, so its image CRC matches the file
MAX_FLASHES = 3  # per unit and round; more means PX4 keeps finding a CRC mismatch
NODE_OFFLINE_DETECT = 4  # s, PX4 lists a node for 3 s after its last NodeStatus
FLASH_WAIT_TIMEOUT = 120  # s, for flashing nodes to finish before the file changes; a flash takes under a minute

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


def describe(error):
    """MAVSDK's result code, as words."""
    return error.result.name.lower().replace("_", " ")


class FtpClient:
    """MAVLink FTP for the operations this tool needs."""

    def __init__(self, system):
        self._ftp = Ftp(system)

    def list_dir(self, path):
        """Returns {name: size} for files and {name: None} for directories, or None if path doesn't exist.

        Names are lower case: the SD card is FAT, which lists a short name like 89.bin as 89.BIN.
        """
        try:
            entries = self._ftp.list_directory(path).entries

        except FtpError as e:
            if e.result == FtpResult.FILE_DOES_NOT_EXIST:
                return None

            raise ToolError(f"list {path}: {describe(e)}") from None

        return {entry.name.lower(): entry.size_bytes if entry.entry_type == FilesystemEntry.EntryType.FILE else None
                for entry in entries}

    def upload(self, local_path, remote_dir, progress=None):
        """Uploads local_path into remote_dir, under the same name."""
        done = threading.Event()
        state = {"result": None, "interrupted": None}

        def on_progress(result, data, _):
            if result != FtpResult.NEXT:
                state["result"] = result
                done.set()

            elif progress and not state["interrupted"]:
                progress(data.bytes_transferred, data.total_bytes)

        self._ftp.upload_async(local_path, remote_dir, on_progress)

        # MAVSDK can't cancel an upload, and closes the file on the flight controller only once it's done
        while True:
            try:
                while not done.wait(0.2):
                    pass

                break

            except KeyboardInterrupt as e:
                if not state["interrupted"]:
                    print("\nFinishing the upload, so the flight controller closes the file")

                state["interrupted"] = e

        if state["interrupted"]:
            raise state["interrupted"]

        if state["result"] != FtpResult.SUCCESS:
            raise ToolError(f"upload {os.path.basename(local_path)}: {state['result'].name.lower().replace('_', ' ')}")

    def identical(self, local_path, remote_path):
        """Whether the remote file has the local file's CRC."""
        try:
            return self._ftp.are_files_identical(local_path, remote_path)

        except FtpError as e:
            raise ToolError(f"CRC of {remote_path}: {describe(e)}") from None

    def remove(self, path):
        try:
            self._ftp.remove_file(path)

        except FtpError as e:
            raise ToolError(f"remove {path}: {describe(e)}") from None

    def rename(self, old, new):
        try:
            self._ftp.rename(old, new)

        except FtpError as e:
            raise ToolError(f"rename {old}: {describe(e)}") from None


class Nsh:
    """NSH over MAVLink SERIAL_CONTROL."""

    PROMPT = "nsh>"

    def __init__(self, system):
        self._system = system
        self._shell = Shell(system)
        self._output = queue.Queue()
        # MAVSDK asks PX4 for the shell's output only while something subscribes to it
        self._handle = self._shell.subscribe_receive(lambda receive, _: self._output.put(receive.data))

        # MAVSDK 4.4 applies the subscription a moment later, so the first request can go out without asking for a
        # reply. PX4 then closes the shell and the request is lost.
        # TODO: drop the retry once the script requires a MAVSDK release that applies subscriptions right away.
        try:
            self.run("", timeout=3)

        except ToolError:
            self.run("", timeout=3)

    def run(self, command, timeout=10):
        """Runs command and returns its output, without the echo and prompt."""
        while not self._output.empty():
            self._output.get_nowait()

        self._shell.send(command + "\n", Device.SHELL)
        raw = ""
        deadline = time.monotonic() + timeout

        while (remaining := deadline - time.monotonic()) > 0:
            try:
                raw += self._output.get(timeout=min(remaining, 0.5))

            except queue.Empty:
                continue

            # MAVSDK drops a " \x1b[K" from each message, which can take the space after the prompt with it
            text = ANSI_ESCAPE.sub("", raw).replace("\r", "").rstrip(" ")

            if text.endswith(self.PROMPT):
                output = text[:-len(self.PROMPT)]
                # drop the echoed command line
                return output.split("\n", 1)[1] if command and "\n" in output else output

        if not self._system.is_connected():
            raise ToolError("lost the flight controller")

        raise ToolError(f"no reply from the flight controller's shell to '{command}'")

    def close(self):
        self._shell.unsubscribe_receive(self._handle)
        # PX4 closes the shell on a message that asks for no response
        self._shell.send("", Device.SHELL)


class Link:
    """The MAVLink connection to the flight controller's autopilot."""

    def __init__(self, url):
        self.url = url
        self._mavsdk = None
        self.connect()

    def connect(self, timeout=10):
        deadline = time.monotonic() + timeout
        self._mavsdk = Mavsdk(Configuration.create_with_component_type(ComponentType.GROUND_STATION))
        device = self.url[len("serial://"):].rpartition(":")[0] if self.url.startswith("serial://") else ""

        # the USB port is gone while the flight controller reboots, and MAVSDK logs each failed open
        while device.startswith("/") and not os.path.exists(device) and time.monotonic() < deadline:
            time.sleep(0.5)

        while (result := self._mavsdk.add_any_connection(self.url)) != ConnectionResult.SUCCESS:
            if time.monotonic() > deadline:
                raise ToolError(f"can't open {self.url}: {result.name.lower().replace('_', ' ')}")

            time.sleep(0.5)

        self.system = self._mavsdk.first_autopilot(max(deadline - time.monotonic(), 1.0))

        if self.system is None:
            raise ToolError(f"no heartbeat from a flight controller on {self.url}")

        self.param = Param(self.system)
        self.telemetry = Telemetry(self.system)

    def close(self):
        if self._mavsdk is not None:
            self._mavsdk.destroy()
            self._mavsdk = None

    def armed(self):
        states = queue.Queue()
        handle = self.telemetry.subscribe_armed(lambda armed, _: states.put(armed))

        try:
            # Telemetry reports disarmed until its first heartbeat
            return states.get(timeout=3)

        except queue.Empty:
            raise ToolError("no heartbeat from the flight controller") from None

        finally:
            self.telemetry.unsubscribe_armed(handle)

    def px4_version(self):
        info = Info(self.system)
        deadline = time.monotonic() + 5

        while True:
            try:
                version = info.get_version()
                return version.flight_sw_major, version.flight_sw_minor, version.flight_sw_patch

            except InfoError as e:
                if e.result != InfoResult.INFORMATION_NOT_RECEIVED_YET or time.monotonic() > deadline:
                    raise ToolError("the flight controller didn't send AUTOPILOT_VERSION") from None

                time.sleep(0.2)

    def param_int(self, name):
        try:
            return self.param.get_param_int(name)

        except MavsdkError as e:
            raise ToolError(f"read {name}: {describe(e)}") from None

    def set_param_int(self, name, value):
        try:
            self.param.set_param_int(name, value)

        except MavsdkError as e:
            raise ToolError(f"set {name}: {describe(e)}") from None

    def reboot(self):
        try:
            Action(self.system).reboot()

        except ActionError as e:
            # the USB port can go away before the acknowledgement arrives
            if e.result == ActionResult.COMMAND_DENIED:
                raise ToolError("the flight controller refused to reboot") from None

        self.close()
        # the USB port goes away while the bootloader runs
        time.sleep(5)
        self.connect(timeout=30)


def connection_url(port, baudrate):
    """The MAVSDK connection URL for --port: a serial device, or a URL as it is."""
    return port if "://" in port else f"serial://{port}:{baudrate}"


def find_port():
    """The flight controller's USB serial port."""
    if sys.platform.startswith("linux"):
        # PX4 is a USB CDC ACM device. The /dev/serial/by-id name carries the USB product string and survives a reboot.
        ports = [p for p in glob.glob("/dev/serial/by-id/*") if "ttyACM" in os.path.realpath(p)]

    elif sys.platform == "darwin":
        ports = glob.glob("/dev/cu.usbmodem*")

    else:
        raise ToolError("pass the flight controller's serial port with --port")

    # a flight controller's bootloader, and debug probes, are USB serial ports too
    ports = sorted(p for p in ports if not re.search(r"BL[_ ]|bootloader|ST-?LINK|J-?Link|Black_?Magic",
                                                     os.path.basename(p), re.IGNORECASE))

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


def node_list(node_ids):
    return ("node " if len(node_ids) == 1 else "nodes ") + ", ".join(str(node_id) for node_id in node_ids)


def node_modes(shell):
    """{node_id: mode} for the nodes PX4 lists."""
    for _ in range(3):
        output = shell.run("uavcan status")

        # A command still running from before Ctrl-C can swallow this one's input, or answer in its place
        if "Online nodes" in output:
            return parse_online_nodes(output)

    raise ToolError("'uavcan status' didn't list the nodes")


def flashing_nodes(shell):
    """The nodes reading a firmware file: PX4's bootloader reports software update mode only while it does."""
    return sorted(node_id for node_id, mode in node_modes(shell).items() if mode == "SW_UPD")


def wait_for_flashes(shell, action, hint=""):
    """Waits until no node is flashing, before the script replaces or removes the firmware file.

    PX4 keeps the file open while a node reads it, and NuttX's FAT driver frees an open file's clusters when the
    file is removed, which breaks the transfer. A bootloader reports no board ID, so every flashing node counts.
    """
    deadline = time.monotonic() + FLASH_WAIT_TIMEOUT
    announced = False

    while nodes := flashing_nodes(shell):
        if time.monotonic() > deadline:
            raise ToolError(f"{node_list(nodes)} still flashing after {FLASH_WAIT_TIMEOUT} s")

        if not announced:
            print(f"Waiting for {node_list(nodes)} to finish flashing before {action}" + (f". {hint}" if hint else ""))
            announced = True

        time.sleep(1)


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

    def _poll(self):
        modes = node_modes(self._shell)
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

    link.set_param_int("UAVCAN_ENABLE", 2)

    if link.param_int("UAVCAN_ENABLE") != 2:
        raise ToolError("couldn't set UAVCAN_ENABLE")

    print("Rebooting the flight controller")
    link.reboot()


def stage_firmware(ftp, shell, fw, local_staging, target):
    """Uploads the image next to target and renames it into place, so PX4 never reads a partial file."""
    staging = f"{UFW_DIR}/{os.path.basename(local_staging)}"
    t0 = time.monotonic()
    ftp.upload(local_staging, UFW_DIR, progress=show_progress)

    if not ftp.identical(local_staging, staging):
        raise ToolError("the file on the SD card doesn't match the local file")

    if os.path.basename(target) in (ftp.list_dir(UFW_DIR) or {}):
        wait_for_flashes(shell, f"replacing {target}")
        ftp.remove(target)

    ftp.rename(staging, target)
    print(f"Uploaded {len(fw.data)} bytes to {target} in {time.monotonic() - t0:.0f} s, CRC verified")


def clean_up_sd_card(ftp, shell, target, remove_target, interrupted):
    """Removes the staging file, and target unless it stays on the SD card."""
    name = os.path.basename(target)
    files = ftp.list_dir(UFW_DIR) or {}

    # PX4 logs an error for each file it fails to unlink, so only remove what's there
    if name + ".part" in files:
        ftp.remove(target + ".part")

    if remove_target and name in files:
        try:
            wait_for_flashes(shell, f"removing {target}", f"Press Ctrl-C{' again' if interrupted else ''} to remove it "
                             "now and leave the node in its bootloader until it's flashed again.")

        except KeyboardInterrupt:
            print(f"\nRemoving {target} now")

        ftp.remove(target)

    files = ftp.list_dir(UFW_DIR) or {}

    if name + ".part" in files or (remove_target and name in files):
        raise ToolError(f"{target} is still on the SD card")

    if remove_target:
        print(f"Removed {target} from the SD card")


MAVSDK_ERRORS = set()


def mavsdk_log(level, message, file, line):
    # MAVSDK's errors explain a lost connection, and it repeats them for every message it fails to send. Its other
    # messages are about its internals.
    if level >= LogLevel.ERROR and message not in MAVSDK_ERRORS:
        MAVSDK_ERRORS.add(message)
        print(f"MAVSDK: {message}")

    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("firmware", help="node firmware with a PX4 app descriptor (.uavcan.bin)")
    parser.add_argument("--port", "-p", help="serial device or MAVSDK connection URL, such as udpin://0.0.0.0:14550 "
                        "(default: the flight controller found on USB)")
    parser.add_argument("--baudrate", "-b", type=int, default=57600, help="serial baud rate (default: %(default)s)")
    parser.add_argument("--keep", action="store_true", help="leave the file on the SD card, so the flight controller "
                        "flashes it into every node with its board ID it meets")
    args = parser.parse_args()

    try:
        fw = Firmware(args.firmware)

    except (OSError, ToolError) as e:
        print(f"Error: {e}")
        return 1

    print(f"{fw.name}: board ID {fw.board_id}, version {fw.version}, image CRC {fw.image_crc:016x}")
    log_subscribe(mavsdk_log)

    link = None
    shell = None
    ftp = None
    target = f"{UFW_DIR}/{fw.board_id}.bin"
    uploading = False
    placed = False  # the SD card holds the image as target
    interrupted = False
    failed = False
    # MAVSDK uploads a local file under its own name, and checks a remote file's CRC against a local file
    local_dir = tempfile.TemporaryDirectory(prefix="dronecan_fw_update_")
    local_staging = os.path.join(local_dir.name, os.path.basename(target) + ".part")

    try:
        with open(local_staging, "wb") as f:
            f.write(fw.data)

        port = args.port or find_port()
        print(f"Connecting to {port}")
        link = Link(connection_url(port, args.baudrate))

        if link.system.autopilot_type() != Autopilot.PX4:
            raise ToolError("the flight controller doesn't run PX4")

        version = link.px4_version()

        # device_information, the only place a node's board ID shows up over MAVLink, arrived in PX4 v1.18
        if version[:2] < (1, 18):
            raise ToolError("the flight controller runs PX4 v%d.%d.%d: this script needs v1.18 or later" % version)

        if link.armed():
            raise ToolError("the flight controller is armed: PX4 doesn't flash nodes while armed")

        ensure_uavcan_servers(link)
        shell = Nsh(link.system)
        ftp = FtpClient(link.system)

        files = ftp.list_dir(UFW_DIR)

        if files is None:
            raise ToolError(f"{UFW_DIR} doesn't exist: check the flight controller's SD card")

        existing = files.get(os.path.basename(target))
        identical = existing is not None and ftp.identical(local_staging, target)

        if identical and args.keep:
            print(f"{target} already holds this image")

        elif existing is not None:
            if identical:
                print(f"{target} already holds this image. This script removes it when done (--keep leaves it).")

            elif args.keep:
                print(f"{target} already holds a different image ({existing} bytes). This script replaces it.")

            else:
                print(f"{target} already holds a different image ({existing} bytes). This script replaces it and "
                      f"removes it when done (--keep leaves it).")

            if not ask("Continue?"):
                return 1

        if not args.keep and f"{fw.board_id}.bin" in (ftp.list_dir(ROMFS_FW_DIR) or {}):
            print(f"Note: the flight controller's ROMFS has {ROMFS_FW_DIR}/{fw.board_id}.bin. Once this script removes "
                  f"its file from the SD card, PX4 flashes that image into board ID {fw.board_id} nodes again.")

        if not identical:
            uploading = True
            stage_firmware(ftp, shell, fw, local_staging, target)

        placed = True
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
        interrupted = True
        failed = True

    except (ToolError, MavsdkError, OSError) as e:
        print(f"Error: {e}")
        failed = True

    finally:
        if uploading or placed:
            remove_target = placed and not args.keep
            # without the flight controller, removing the file only runs into MAVSDK's FTP timeouts
            left = not link.system.is_connected()

            try:
                if not left:
                    clean_up_sd_card(ftp, shell, target, remove_target, interrupted)

                if not left and not remove_target and placed:
                    print(f"Left {target} on the SD card: the flight controller flashes it into every board ID "
                          f"{fw.board_id} node it meets")

                    if nodes := flashing_nodes(shell):
                        print(f"{node_list(nodes)} still flashing from it: leave it powered until it's done")

            except (ToolError, MavsdkError) as e:
                print(f"Error: {e}")
                left = True

            except KeyboardInterrupt:
                print("\nAborted")
                left = True

            if left:
                failed = True

                if remove_target:
                    print(f"Delete {target} from the SD card, or the flight controller flashes it into every board ID "
                          f"{fw.board_id} node it meets.")

        try:
            if shell is not None:
                shell.close()

        except MavsdkError:
            pass

        if link is not None:
            link.close()

        local_dir.cleanup()

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
