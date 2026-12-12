#!/usr/bin/env python3
"""Minimal stand-in for a ground station, for px4_windows.ps1 test.

PX4 does not arm without a ground station (GCS) connection. This script binds
UDP 127.0.0.1:14550, where PX4's GCS link sends, sends a GCS HEARTBEAT to that
link once a second, and records what PX4 sends: the number of messages, its
HEARTBEAT (and whether it was ever armed) and the lowest LOCAL_POSITION_NED z
(z points down, so a negative z is above the start).

It prints a progress line every 5 s, and a JSON summary as its last line.
With --summary-file it also writes that summary to a file every second, for a
caller that stops it early. Only the Python standard library is used.

Usage: px4_windows_gcs.py [--instance N] [--seconds S] [--summary-file FILE]
"""

import argparse
import collections
import json
import os
import socket
import struct
import sys
import time

MSG_HEARTBEAT = 0
MSG_LOCAL_POSITION_NED = 32
CRC_EXTRA_HEARTBEAT = 50
MAV_AUTOPILOT_PX4 = 12
MAV_MODE_FLAG_SAFETY_ARMED = 128


def crc_x25(data, crc=0xFFFF):
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def gcs_heartbeat(seq):
    """A MAVLink 2 HEARTBEAT of a ground station (system 255, component 190)."""
    # custom_mode, type GCS (6), autopilot INVALID (8), base_mode, system_status ACTIVE (4), mavlink_version 3
    payload = struct.pack('<IBBBBB', 0, 6, 8, 0, 4, 3)
    header = struct.pack('<BBBBBB', len(payload), 0, 0, seq & 0xFF, 255, 190) + (MSG_HEARTBEAT).to_bytes(3, 'little')
    crc = crc_x25(bytes([CRC_EXTRA_HEARTBEAT]), crc_x25(header + payload))
    return b'\xfd' + header + payload + struct.pack('<H', crc)


def messages(datagram):
    """Yields (system id, component id, message id, payload) of each MAVLink 1 or 2 message."""
    i = 0
    while i < len(datagram):
        if datagram[i] == 0xFD and i + 10 <= len(datagram):
            length, incompat_flags = datagram[i + 1], datagram[i + 2]
            sysid, compid = datagram[i + 5], datagram[i + 6]
            msgid = int.from_bytes(datagram[i + 7:i + 10], 'little')
            payload = datagram[i + 10:i + 10 + length]
            i += 10 + length + 2 + (13 if incompat_flags & 1 else 0)
            yield sysid, compid, msgid, payload
        elif datagram[i] == 0xFE and i + 6 <= len(datagram):
            length = datagram[i + 1]
            sysid, compid, msgid = datagram[i + 3], datagram[i + 4], datagram[i + 5]
            payload = datagram[i + 6:i + 6 + length]
            i += 6 + length + 2
            yield sysid, compid, msgid, payload
        else:
            i += 1


def write_summary(path, summary):
    # Written to a new file and then renamed, so a reader never sees half of one.
    try:
        with open(path + '.tmp', 'w', encoding='utf-8') as file:
            json.dump(summary, file)
        os.replace(path + '.tmp', path)
    except OSError:
        pass  # the next write will do


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--instance', type=int, default=0, help='PX4 instance (its GCS link is UDP 18570 + instance)')
    parser.add_argument('--seconds', type=float, default=60, help='how long to run')
    parser.add_argument('--summary-file', help='also write the JSON summary to this file every second')
    args = parser.parse_args()

    target = ('127.0.0.1', 18570 + args.instance)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('127.0.0.1', 14550))
    except OSError as error:
        print(json.dumps({'error': f'cannot bind UDP 127.0.0.1:14550 ({error}): close QGroundControl and try again'}))
        return 1
    sock.settimeout(0.2)

    counts = collections.Counter()
    datagrams = 0
    heartbeat = None
    armed_seen = False
    min_z = None
    seq = 0
    next_heartbeat = 0.0
    next_report = time.time() + 5
    next_summary = 0.0

    def summary():
        return {
            'datagrams': datagrams,
            'messages': sum(counts.values()),
            'message_ids': len(counts),
            'heartbeat': heartbeat,
            'px4_heartbeat': heartbeat is not None and heartbeat['autopilot'] == MAV_AUTOPILOT_PX4,
            'armed_seen': armed_seen,
            'min_z': min_z,
        }

    end = time.time() + args.seconds
    while time.time() < end:
        now = time.time()
        if now >= next_heartbeat:
            sock.sendto(gcs_heartbeat(seq), target)
            seq += 1
            next_heartbeat = now + 1
        try:
            data, _ = sock.recvfrom(65535)
        except socket.timeout:
            data = None
        except ConnectionResetError:
            # Winsock reports an ICMP port unreachable (PX4 not listening yet) on the next receive
            data = None
        if data:
            datagrams += 1
            for _, compid, msgid, payload in messages(data):
                counts[msgid] += 1
                if msgid == MSG_HEARTBEAT and compid == 1:
                    payload = payload.ljust(9, b'\0')
                    _, mav_type, autopilot, base_mode, status, _ = struct.unpack('<IBBBBB', payload[:9])
                    heartbeat = {'type': mav_type, 'autopilot': autopilot, 'base_mode': base_mode, 'status': status}
                    armed_seen = armed_seen or bool(base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                elif msgid == MSG_LOCAL_POSITION_NED:
                    z = struct.unpack('<Iffffff', payload.ljust(28, b'\0')[:28])[3]
                    min_z = z if min_z is None else min(min_z, z)
        if now >= next_report:
            next_report = now + 5
            print(f'{time.strftime("%H:%M:%S")} messages={sum(counts.values())} '
                  f'armed_seen={armed_seen} min_z={min_z if min_z is None else round(min_z, 2)}', flush=True)
        if args.summary_file and now >= next_summary:
            next_summary = now + 1
            write_summary(args.summary_file, summary())

    if args.summary_file:
        write_summary(args.summary_file, summary())
    print(json.dumps(summary()), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
