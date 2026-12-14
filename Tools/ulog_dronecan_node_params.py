#!/usr/bin/env python3
"""
Print the DroneCAN node parameters (dronecan_node_parameter) of a ULog file
grouped by node together with the node's name and versions from device_information.

Usage: ulog_dronecan_node_params.py LOG.ulg
"""

import collections
import struct
import sys

TOPICS = ('dronecan_node_parameter', 'device_information')
CODES = {'uint8_t': 'B', 'uint16_t': 'H', 'uint32_t': 'I', 'uint64_t': 'Q', 'int64_t': 'q', 'float': 'f', 'char': 's'}


def decode(fmt, payload):
    code, names = '<', []

    for field in fmt.split(';'):
        if field:
            type_name, name = field.split(' ')
            count = int(type_name.split('[')[1][:-1]) if '[' in type_name else 1
            code += str(count) + CODES[type_name.split('[')[0]]
            names.append(name)

    size = struct.calcsize(code)
    row = dict(zip(names, struct.unpack(code, payload[:size].ljust(size, b'\0'))))  # ULog drops trailing padding
    return {k: v.split(b'\0')[0].decode(errors='replace') if isinstance(v, bytes) else v for k, v in row.items()}


def main(path):
    data = open(path, 'rb').read()
    formats, ids, params, devices = {}, {}, collections.defaultdict(list), {}
    pos = 16

    while pos + 3 <= len(data):
        size, msg_type = struct.unpack_from('<HB', data, pos)
        payload = data[pos + 3:pos + 3 + size]
        pos += 3 + size

        if msg_type == ord('F'):
            name, _, fmt = payload.decode().partition(':')
            formats[name] = fmt

        elif msg_type == ord('A'):
            ids[struct.unpack_from('<H', payload, 1)[0]] = payload[3:].decode()

        elif msg_type == ord('D'):
            topic = ids.get(struct.unpack_from('<H', payload, 0)[0])

            if topic in TOPICS:
                row = decode(formats[topic], payload[2:])

                if topic == TOPICS[0]:
                    params[row['node_id']].append(row)

                else:
                    devices[(row['device_id'] >> 8) & 0xff] = row  # the address byte of device_id is the node ID

    if not params:
        print('no dronecan_node_parameter messages in the log')

    for node_id, rows in sorted(params.items()):
        latest = {row['name']: row for row in rows}  # a node can be dumped more than once: the last value counts
        count = rows[0]['param_count']
        device = devices.get(node_id)
        head = f'node {node_id}' + (f': {device["name"]} fw {device["firmware_version"]} hw {device["hardware_version"]}' if device else '')
        print(f'{head}: {len(latest)}/{count} parameters' + ('' if len(latest) == count else '  INCOMPLETE'))

        for row in latest.values():
            value = {2: row['real_value'], 4: row['string_value']}.get(row['value_type'], row['int_value'])
            print(f'  {row["name"]:24s} {value}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)

    main(sys.argv[1])
