#!/usr/bin/env python3
"""
Extract the DroneCAN tunnel streams (dronecan_tunnel_rx) from a ULog.

Writes one file per stream (sender node, protocol, channel) with the bytes in order, named by the content it
detects (.ubx, .sbf, .rtcm3, else .bin), and prints per-stream integrity: transfers lost on the way to the flight
controller (transfer ID gaps), silences long enough that the flight controller stops counting those, messages lost
after it (sequence gaps), and the frames in the stream whose checksum holds (UBX, SBF, RTCM3, NMEA) against the bytes
that belong to none.

    python3 Tools/gnss/dronecan_tunnel_extract.py log.ulg -o out/ [-c]
"""

import argparse
import os
import sys

import numpy as np
from pyulog import ULog

TOPIC = 'dronecan_tunnel_rx'

# The flight controller counts no transfer ID gap across a silence this long (a node reboot looks the same), so
# whatever was lost during one shows only as the silence.
TRANSFER_ID_TIMEOUT_US = 1_000_000
PROTOCOL_NAMES = {0: 'mavlink', 1: 'mavlink2', 2: 'gps', 255: 'undefined'}


def _crc_table(poly, width):
    top = 1 << (width - 1)
    mask = (1 << width) - 1
    table = []

    for i in range(256):
        crc = i << (width - 8)

        for _ in range(8):
            crc = ((crc << 1) ^ poly) if crc & top else (crc << 1)

        table.append(crc & mask)

    return table


CRC16_CCITT = _crc_table(0x1021, 16)  # SBF
CRC24Q = _crc_table(0x864CFB, 24)  # RTCM3


def _crc(table, width, data):
    crc = 0
    shift = width - 8
    mask = (1 << width) - 1

    for b in data:
        crc = ((crc << 8) & mask) ^ table[(crc >> shift) ^ b]

    return crc


def frame_length(data, i):
    """(protocol, length) of a frame with a good checksum starting at i, else (None, 0)."""
    n = len(data)
    b = data[i]

    if b == 0xB5 and i + 8 <= n and data[i + 1] == 0x62:
        end = i + 8 + (data[i + 4] | (data[i + 5] << 8))

        if end <= n:
            ck_a = ck_b = 0

            for x in data[i + 2:end - 2]:
                ck_a = (ck_a + x) & 0xFF
                ck_b = (ck_b + ck_a) & 0xFF

            if ck_a == data[end - 2] and ck_b == data[end - 1]:
                return 'UBX', end - i

    elif b == 0x24 and i + 8 <= n and data[i + 1] == 0x40:
        length = data[i + 6] | (data[i + 7] << 8)

        if length >= 8 and length % 4 == 0 and i + length <= n:
            if _crc(CRC16_CCITT, 16, data[i + 4:i + length]) == (data[i + 2] | (data[i + 3] << 8)):
                return 'SBF', length

    elif b == 0xD3 and i + 6 <= n and (data[i + 1] & 0xFC) == 0:
        end = i + 6 + (((data[i + 1] & 0x03) << 8) | data[i + 2])

        if end <= n and _crc(CRC24Q, 24, data[i:end - 3]) == int.from_bytes(data[end - 3:end], 'big'):
            return 'RTCM3', end - i

    elif b == 0x24 and i + 1 < n and data[i + 1] in b'GPB':
        end = data.find(b'\r\n', i, i + 100)
        star = data.rfind(b'*', i, end) if end > 0 else -1

        if star > i and end - star == 3:
            cs = 0

            for x in data[i + 1:star]:
                cs ^= x

            if data[star + 1:end].upper() == '{:02X}'.format(cs).encode():
                return 'NMEA', end + 2 - i

    return None, 0


def check_frames(data):
    """Count good frames per protocol and the bytes outside them, split into the edges and the middle."""
    counts = {}
    loose = []
    i = 0

    while i < len(data):
        protocol, length = frame_length(data, i)

        if protocol:
            counts[protocol] = counts.get(protocol, 0) + 1
            i += length

        else:
            loose.append(i)
            i += 1

    leading = 0

    for k, p in enumerate(loose):
        if p != k:
            break

        leading += 1

    return counts, leading, len(loose) - leading


class Stream:
    def __init__(self, node_id, protocol, channel_id):
        self.node_id = node_id
        self.protocol = protocol
        self.channel_id = channel_id
        self.timestamps = None
        self.lengths = None
        self.data = b''
        self.transfers_lost = 0  # for the sender node, all its streams
        self.sequence_gaps = 0  # for the sender node, all its streams
        self.silences = 0  # for the sender node: gaps over TRANSFER_ID_TIMEOUT_US
        self.longest_silence = 0.0  # [s]
        self.lost_before = None  # transfers lost before each message
        self.messages = 0

    @property
    def name(self):
        return 'node{}_{}{}'.format(self.node_id, PROTOCOL_NAMES.get(self.protocol, 'p{}'.format(self.protocol)),
                                    self.channel_id)

    def content_type(self):
        """Guess the framing from the first sync words in the stream."""
        head = self.data[:4096]
        counts = {
            'ubx': head.count(b'\xb5\x62'),
            'sbf': head.count(b'$@'),
            'rtcm3': head.count(b'\xd3\x00'),
        }
        kind = max(counts, key=counts.get)
        return kind if counts[kind] > 0 else 'bin'


def read_streams(ulog_file, other_topics=()):
    """Return (ulog, streams); other_topics are loaded into the ULog as well."""
    ulog = ULog(ulog_file, [TOPIC] + list(other_topics))
    datasets = [d for d in ulog.data_list if d.name == TOPIC]

    if not datasets:
        return ulog, []

    d = datasets[0].data

    # The logger writes a queued topic's backlog when the log starts; it can predate the log by any amount
    keep = d['timestamp'] >= ulog.start_timestamp
    d = {k: v[keep] for k, v in d.items()}

    if len(d['timestamp']) == 0:
        return ulog, []

    payload = np.stack([d['data[{}]'.format(i)] for i in range(60)], axis=1).astype(np.uint8)
    keys = np.stack([d['node_id'], d['protocol'], d['channel_id']], axis=1)

    # sequence and transfers_lost are counted per sender node, whatever protocol or channel it uses
    node_gaps = {}

    node_silences = {}

    for node in np.unique(d['node_id']):
        rows = d['node_id'] == node
        seq = d['sequence'][rows].astype(np.int64)
        gaps = (np.diff(seq) - 1) % 65536
        # the sequence starts over at 0 when the flight controller tracks the sender anew
        gaps[seq[1:] == 0] = 0
        node_gaps[int(node)] = (int(gaps.sum()), int(d['transfers_lost'][rows][1:].sum()))
        dt = np.diff(d['timestamp'][rows].astype(np.int64))
        silent = dt[dt > TRANSFER_ID_TIMEOUT_US]
        node_silences[int(node)] = (len(silent), float(silent.max()) / 1e6 if len(silent) else 0.0)

    streams = []

    for key in np.unique(keys, axis=0):
        rows = np.all(keys == key, axis=1)
        s = Stream(int(key[0]), int(key[1]), int(key[2]))
        s.timestamps = d['timestamp'][rows]
        s.lengths = d['len'][rows]
        s.lost_before = d['transfers_lost'][rows]
        s.messages = int(rows.sum())
        chunks = payload[rows]
        s.data = b''.join(bytes(chunk[:length]) for chunk, length in zip(chunks, s.lengths))
        s.sequence_gaps, s.transfers_lost = node_gaps[s.node_id]
        s.silences, s.longest_silence = node_silences[s.node_id]
        streams.append(s)

    return ulog, streams


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('ulog', help='ULog file')
    parser.add_argument('-o', '--output', default='.', help='output directory (default: current)')
    parser.add_argument('-c', '--check', action='store_true', help='check the UBX, SBF, RTCM3 and NMEA framing')
    args = parser.parse_args()

    _, streams = read_streams(args.ulog)

    if not streams:
        print('no {} in {}'.format(TOPIC, args.ulog))
        return 1

    os.makedirs(args.output, exist_ok=True)
    base = os.path.splitext(os.path.basename(args.ulog))[0]

    for s in streams:
        duration = (s.timestamps[-1] - s.timestamps[0]) / 1e6 if s.messages > 1 else 0.0
        rate = len(s.data) / duration if duration > 0 else 0.0
        path = os.path.join(args.output, '{}_{}.{}'.format(base, s.name, s.content_type()))

        with open(path, 'wb') as f:
            f.write(s.data)

        print('{}: {} bytes in {} messages over {:.1f} s ({:.0f} B/s)'.format(s.name, len(s.data), s.messages,
                                                                            duration, rate))
        print('  node {}: {} transfers lost before the flight controller, {} messages lost after it'.format(
            s.node_id, s.transfers_lost, s.sequence_gaps))

        if s.silences:
            print('  node {}: {} silences over {:.0f} s (longest {:.1f} s), transfers lost during them are not '
                  'counted'.format(s.node_id, s.silences, TRANSFER_ID_TIMEOUT_US / 1e6, s.longest_silence))

        if args.check:
            counts, leading, loose = check_frames(s.data)
            print('  frames with a good checksum: {}; {} bytes in none, plus {} before the first'.format(
                ', '.join('{} {}'.format(k, v) for k, v in sorted(counts.items())) or 'none', loose, leading))
        print('  -> {}'.format(path))

    return 0


if __name__ == '__main__':
    sys.exit(main())
