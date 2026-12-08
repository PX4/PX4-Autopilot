#!/usr/bin/env python3
"""
Extract the DroneCAN tunnel streams (dronecan_tunnel_rx) from a ULog.

Writes one file per stream (sender node, protocol, channel) with the bytes in order, named by the content it
detects (.ubx, .sbf, .rtcm3, else .bin), and prints per-stream integrity: transfers lost on the way to the flight
controller (transfer ID gaps) and messages lost after it (sequence gaps).

    python3 Tools/dronecan_tunnel_extract.py log.ulg -o out/
"""

import argparse
import os
import sys

import numpy as np
from pyulog import ULog

TOPIC = 'dronecan_tunnel_rx'
PROTOCOL_NAMES = {0: 'mavlink', 1: 'mavlink2', 2: 'gps', 255: 'undefined'}


class Stream:
    def __init__(self, node_id, protocol, channel_id):
        self.node_id = node_id
        self.protocol = protocol
        self.channel_id = channel_id
        self.timestamps = None
        self.lengths = None
        self.data = b''
        self.transfers_lost = 0
        self.sequence_gaps = 0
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


def read_streams(ulog_file):
    ulog = ULog(ulog_file, [TOPIC])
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

    for node in np.unique(d['node_id']):
        rows = d['node_id'] == node
        seq = d['sequence'][rows].astype(np.int64)
        gaps = (np.diff(seq) - 1) % 65536
        node_gaps[int(node)] = (int(gaps.sum()), int(d['transfers_lost'][rows][1:].sum()))

    streams = []

    for key in np.unique(keys, axis=0):
        rows = np.all(keys == key, axis=1)
        s = Stream(int(key[0]), int(key[1]), int(key[2]))
        s.timestamps = d['timestamp'][rows]
        s.lengths = d['len'][rows]
        s.messages = int(rows.sum())
        chunks = payload[rows]
        s.data = b''.join(bytes(chunk[:length]) for chunk, length in zip(chunks, s.lengths))
        s.sequence_gaps, s.transfers_lost = node_gaps[s.node_id]
        streams.append(s)

    return ulog, streams


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('ulog', help='ULog file')
    parser.add_argument('-o', '--output', default='.', help='output directory (default: current)')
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
        print('  -> {}'.format(path))

    return 0


if __name__ == '__main__':
    sys.exit(main())
