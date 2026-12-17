#!/usr/bin/env python3
"""
Report on a u-blox receiver's raw output logged through the DroneCAN tunnel (dronecan_tunnel_rx in a PX4 ULog).

summary.txt opens with findings: whether the stream arrived whole, how long the receiver took from its start to pass
the flight controller's GNSS checks and which check held it back, how long satellites went without ephemeris,
signal strength per band against elevation (and against a known-good log with --reference), weak directions in the
sky, interference and the antenna supervisor. The figures:

    overview.png     checks, satellites, accuracy, C/N0, jamming, AGC and noise over the whole log
    acquisition.png  each check against its threshold, satellite states (used, no ephemeris, searching), PDOP
    signals.png      C/N0 of every satellite over time, used in the solution or not
    antenna.png      C/N0 against elevation per band, C/N0 by direction in the sky
    spectrum.png     RF spectrum per block over time (MON-SPAN)
    stream.png       the tunnel's own rate and latency against the Fix2 the flight controller used

    python3 Tools/gnss/ubx_analyzer.py log.ulg [-o outdir] [--node 52] [--reference good.ulg]

Also writes the raw .ubx stream (opens in u-center). Needs pyulog, numpy and matplotlib. The receiver needs NAV-SAT
and NAV-SIG (GPS_SAT_INFO) and MON-SPAN (GPS_UBX_SPECTRUM) on for the full picture.
"""

import argparse
import datetime
import os
import struct
import sys
import textwrap
from collections import Counter, defaultdict

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
from matplotlib.ticker import NullFormatter, ScalarFormatter  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dronecan_tunnel_extract import TRANSFER_ID_TIMEOUT_US, read_streams  # noqa: E402

PROTOCOL_GPS_GENERIC = 2

# A DroneCAN GNSS receiver's device ID: bus type UAVCAN in bits 0-2, the node ID in bits 8-15
DEVICE_BUS_TYPE_UAVCAN = 3

# categorical slots in fixed order, a one-hue sequential ramp per context, a diverging pair and status colors
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT = '#191919'
TEXT_2 = '#666666'
GRID = '#e5e5e5'
SEQ = LinearSegmentedColormap.from_list('seq_blue', ['#f4f9ff', '#cce3fd', '#84b9f3', '#338ced', '#1b64be',
                                                     '#0e3d7e'])
DIVERGING = LinearSegmentedColormap.from_list('div', ['#a3201f', '#ec4647', '#efefef', '#257de0', '#0e3d7e'])
ORDINAL = ['#0e3d7e', '#1b64be', '#338ced', '#84b9f3']
GOOD = '#0aac23'
REFERENCE = '#4fd36a'  # the reference log's median, drawn thin over this log's
CRITICAL = '#dc3c3d'
NO_DATA = '#e7e7e7'

GNSS_NAMES = {0: 'GPS', 1: 'SBAS', 2: 'Galileo', 3: 'BeiDou', 4: 'IMES', 5: 'QZSS', 6: 'GLONASS', 7: 'NavIC'}
GNSS_LETTER = {0: 'G', 1: 'S', 2: 'E', 3: 'C', 4: 'I', 5: 'J', 6: 'R', 7: 'I'}
# color follows the constellation, whichever are present
GNSS_COLOR = {0: SERIES[0], 2: SERIES[1], 3: SERIES[2], 6: SERIES[3], 5: SERIES[4], 1: SERIES[5], 7: SERIES[6]}

# (gnssId, sigId) -> band, from the X20 HPG 2.10 interface description, signal identifiers
BANDS = ['L1', 'L2', 'L5', 'E5b/B2I', 'E6/B3I']
SIGNAL_BAND = {
    (0, 0): 'L1', (0, 3): 'L2', (0, 4): 'L2', (0, 6): 'L5', (0, 7): 'L5',
    (1, 0): 'L1',
    (2, 0): 'L1', (2, 1): 'L1', (2, 3): 'L5', (2, 4): 'L5', (2, 5): 'E5b/B2I', (2, 6): 'E5b/B2I',
    (2, 8): 'E6/B3I', (2, 9): 'E6/B3I', (2, 10): 'E6/B3I',
    (3, 0): 'L1', (3, 1): 'L1', (3, 2): 'E5b/B2I', (3, 3): 'E5b/B2I', (3, 4): 'E6/B3I', (3, 10): 'E6/B3I',
    (3, 5): 'L1', (3, 6): 'L1', (3, 7): 'L5', (3, 8): 'L5',
    (5, 0): 'L1', (5, 1): 'L1', (5, 12): 'L1', (5, 4): 'L2', (5, 5): 'L2', (5, 8): 'L5', (5, 9): 'L5',
    (6, 0): 'L1', (6, 2): 'L2',
    (7, 0): 'L5',
}

# Carrier frequencies [MHz] marked on the spectrum
CARRIERS = {
    'GPS L1': 1575.42, 'GLO G1': 1602.0, 'BDS B1I': 1561.098,
    'GPS L2': 1227.60, 'GLO G2': 1246.0, 'GAL E6': 1278.75, 'BDS B3I': 1268.52,
    'L5/E5a': 1176.45, 'E5b/B2I': 1207.14,
}

UBX_NAMES = {
    (0x01, 0x07): 'NAV-PVT', (0x01, 0x04): 'NAV-DOP', (0x01, 0x03): 'NAV-STATUS', (0x01, 0x14): 'NAV-HPPOSLLH',
    (0x01, 0x35): 'NAV-SAT', (0x01, 0x43): 'NAV-SIG', (0x01, 0x3c): 'NAV-RELPOSNED', (0x01, 0x20): 'NAV-TIMEGPS',
    (0x0a, 0x31): 'MON-SPAN', (0x0a, 0x38): 'MON-RF', (0x0a, 0x09): 'MON-HW', (0x27, 0x09): 'SEC-SIG',
    (0x02, 0x15): 'RXM-RAWX', (0x02, 0x13): 'RXM-SFRBX', (0x02, 0x34): 'RXM-COR', (0x02, 0x32): 'RXM-RTCM',
    (0x05, 0x01): 'ACK-ACK', (0x05, 0x00): 'ACK-NAK', (0x01, 0x16): 'NAV-DAHEADING', (0x0a, 0x04): 'MON-VER',
}

ANTENNA_STATUS = {0: 'INIT', 1: 'DONTKNOW', 2: 'OK', 3: 'SHORT', 4: 'OPEN'}
ANTENNA_POWER = {0: 'OFF', 1: 'ON', 2: 'DONTKNOW'}
JAMMING_STATE = {0: 'unknown', 1: 'ok', 2: 'warning', 3: 'critical'}
SPOOFING_STATE = {0: 'unknown', 1: 'none', 2: 'indicated', 3: 'affirmed'}

# u-blox asks for signal levels above 40 dB-Hz on average for optimal RTK (ZED-F9P integration manual, design)
CNO_RTK = 40

# The flight controller's GNSS checks: PX4 v1.17+ names them GNSS_*, earlier versions EKF2_*. The check mask's low bits
# (satellites, PDOP, EPH, EPV, speed accuracy) are the same in both; the fix type is always checked.
CHECK_PARAMS = {
    'nsats': (('GNSS_REQ_NSATS', 'EKF2_REQ_NSATS'), 6),
    'pdop': (('GNSS_REQ_PDOP', 'EKF2_REQ_PDOP'), 2.5),
    'eph': (('GNSS_REQ_EPH', 'EKF2_REQ_EPH'), 3.0),
    'epv': (('GNSS_REQ_EPV', 'EKF2_REQ_EPV'), 5.0),
    'sacc': (('GNSS_REQ_SACC', 'EKF2_REQ_SACC'), 0.5),
    'hold': (('GNSS_REQ_TIME', 'EKF2_REQ_GPS_H'), 10.0),
    'mask': (('GNSS_CHECK', 'EKF2_GPS_CHECK'), 0x1f),
}
CHECK_MASK_BIT = {'nsats': 0, 'pdop': 1, 'eph': 2, 'epv': 3, 'sacc': 4}

# vehicle_gnss.failed_strict_checks (v1.17+) and estimator_status.gps_check_fail_flags bit names
VEHICLE_GNSS_CHECKS = ['satellites', 'PDOP', 'EPH', 'EPV', 'speed accuracy', 'horizontal drift', 'vertical drift',
                       'horizontal speed', 'vertical speed', 'spoofed', 'fix', 'jammed', 'kinematic consistency']
ESTIMATOR_CHECKS = ['fix', 'satellites', 'PDOP', 'EPH', 'EPV', 'speed accuracy', 'horizontal drift', 'vertical drift',
                    'horizontal speed', 'vertical speed', 'spoofed', 'jammed', 'kinematic consistency']
CS_GNSS_POS = 2


# ----------------------------------------------------------------------------------------------------------------------
# ULog
# ----------------------------------------------------------------------------------------------------------------------

FC_TOPICS = ['sensor_gnss', 'vehicle_gnss', 'sensor_gps', 'vehicle_gps_position', 'estimator_status',
             'estimator_selector_status']


def read_tunnel(ulog_file, node=None, channel=None):
    """The GNSS stream of one node and channel (the first of each, by default) and the ULog it came from."""
    ulog, streams = read_streams(ulog_file, FC_TOPICS)
    streams = [s for s in streams if s.protocol == PROTOCOL_GPS_GENERIC]

    if not streams:
        raise SystemExit('no GNSS tunnel data in {}'.format(ulog_file))

    nodes = sorted(set(s.node_id for s in streams))

    if node is None:
        if len(nodes) > 1:
            print('several nodes stream GNSS data: {}, using {} (--node to pick)'.format(nodes, nodes[0]))

        node = nodes[0]

    streams = [s for s in streams if s.node_id == node]

    if not streams:
        raise SystemExit('node {} sends no GNSS tunnel data, nodes that do: {}'.format(node, nodes))

    channels = sorted(set(s.channel_id for s in streams))

    if channel is None:
        if len(channels) > 1:
            print('node {} streams several receivers: channels {}, using {} (--channel to pick)'.format(
                node, channels, channels[0]))

        channel = channels[0]

    streams = [s for s in streams if s.channel_id == channel]

    if not streams:
        raise SystemExit('node {} sends nothing on channel {}, channels it uses: {}'.format(node, channel, channels))

    s = streams[0]
    lengths = s.lengths.astype(np.int64)
    return ulog, {
        'node': node,
        'channel': channel,
        'timestamps': s.timestamps.astype(np.int64),
        'lengths': lengths,
        'end_offsets': np.cumsum(lengths),
        'stream': s.data,
        'transfers_lost': s.lost_before,
        'sequence_gaps': s.sequence_gaps,
        'silences': s.silences,
        'longest_silence': s.longest_silence,
    }


def from_node(device_id, node):
    """Which samples, by device ID, come from the DroneCAN node."""
    d = np.asarray(device_id).astype(np.int64)
    return ((d & 0x7) == DEVICE_BUS_TYPE_UAVCAN) & (((d >> 8) & 0xFF) == node)


def topic(ulog, name, multi_id=None):
    for d in ulog.data_list:
        if d.name == name and (multi_id is None or d.multi_id == multi_id):
            return d.data

    return None


def fix2_arrivals(ulog, node):
    """The node's Fix2 arrival time and receiver UTC per logged sample, from whichever receiver topic logs it at the
    highest rate (sensor_gnss and vehicle_gnss from v1.17, sensor_gps and vehicle_gps_position before).

    A 1 Hz log of an 8 Hz receiver can lock onto the epochs that also carry the 1 Hz messages, whose Fix2 arrives
    later than the rest, so a decimated topic can misplace the receiver clock by tens of milliseconds.
    """
    candidates = []

    for d in ulog.data_list:
        if d.name in ('sensor_gnss', 'sensor_gps', 'vehicle_gps_position'):
            device_id, utc = d.data['device_id'], d.data['time_utc_usec']

        elif d.name == 'vehicle_gnss' and 'receiver.device_id' in d.data:
            device_id, utc = d.data['receiver.device_id'], d.data['receiver.time_utc_usec']

        else:
            continue

        rows = from_node(device_id, node)

        if rows.any():
            candidates.append({'timestamp': d.data['timestamp'][rows], 'time_utc_usec': utc[rows]})

    return max(candidates, key=lambda c: len(c['timestamp'])) if candidates else None


def check_params(ulog):
    """The flight controller's GNSS check thresholds from the log's parameters, PX4 defaults where it has none."""
    params = ulog.initial_parameters
    out = {}

    for key, (names, default) in CHECK_PARAMS.items():
        out[key] = next((params[n] for n in names if n in params), default)

    out['source'] = next((n.split('_')[0] for n in CHECK_PARAMS['eph'][0] if n in params), 'default')
    return out


def fc_gnss_decision(ulog, node):
    """What the flight controller decided about GNSS while it used this node: (timestamps, checks passed, failing
    check names per sample, GNSS fusion or None, share of samples from this node, topic used)."""
    vg = topic(ulog, 'vehicle_gnss')

    if vg is not None and 'usable' in vg:
        ours = from_node(vg['receiver.device_id'], node)

        if not ours.any():
            return {'never': sorted(set(int(d) >> 8 & 0xFF for d in vg['receiver.device_id'])), 'topic': 'vehicle_gnss'}

        t = vg['timestamp'][ours]
        flags = vg['failed_strict_checks'][ours].astype(np.int64)
        names = [[VEHICLE_GNSS_CHECKS[b] for b in range(len(VEHICLE_GNSS_CHECKS)) if f >> b & 1] for f in flags]
        return {'t': t, 'passed': vg['usable'][ours].astype(bool), 'failing': names, 'fusing': fusion(ulog),
                'share': ours.mean(), 'topic': 'vehicle_gnss'}

    est = estimator(ulog)
    selected = topic(ulog, 'vehicle_gps_position')

    if est is None:
        return None

    share = None
    keep = np.ones(len(est['timestamp']), bool)

    if selected is not None:
        ours = from_node(selected['device_id'], node)
        share = ours.mean()

        if not ours.any():
            return {'never': sorted(set(int(d) >> 8 & 0xFF for d in selected['device_id'])),
                    'topic': 'vehicle_gps_position'}

        k = np.clip(np.searchsorted(selected['timestamp'], est['timestamp'], side='right') - 1, 0, len(ours) - 1)
        keep = ours[k]

    flags = est['gps_check_fail_flags'][keep].astype(np.int64)
    names = [[ESTIMATOR_CHECKS[b] for b in range(len(ESTIMATOR_CHECKS)) if f >> b & 1] for f in flags]
    return {'t': est['timestamp'][keep], 'passed': flags == 0, 'failing': names, 'fusing': fusion(ulog),
            'share': share, 'topic': 'estimator_status'}


def estimator(ulog):
    """estimator_status of the primary EKF instance."""
    instance = 0
    sel = topic(ulog, 'estimator_selector_status')

    if sel is not None and len(sel['primary_instance']):
        instance = Counter(sel['primary_instance'].tolist()).most_common(1)[0][0]

    return topic(ulog, 'estimator_status', instance) or topic(ulog, 'estimator_status')


def fusion(ulog):
    est = estimator(ulog)

    if est is None or 'control_mode_flags' not in est:
        return None

    return est['timestamp'], (est['control_mode_flags'].astype(np.int64) >> CS_GNSS_POS & 1).astype(bool)


# ----------------------------------------------------------------------------------------------------------------------
# UBX
# ----------------------------------------------------------------------------------------------------------------------

def _crc24q_table():
    table = []

    for i in range(256):
        crc = i << 16

        for _ in range(8):
            crc <<= 1

            if crc & 0x1000000:
                crc ^= 0x1864CFB

        table.append(crc & 0xFFFFFF)

    return table


CRC24Q = _crc24q_table()


def rtcm3_frame_at(stream, j):
    """Length of a valid RTCM3 frame starting at j, else 0."""
    if j + 6 > len(stream) or stream[j] != 0xD3 or (stream[j + 1] & 0xFC):
        return 0

    length = ((stream[j + 1] & 0x03) << 8) | stream[j + 2]
    end = j + 3 + length + 3

    if end > len(stream):
        return 0

    crc = 0

    for b in stream[j:end - 3]:
        crc = ((crc << 8) & 0xFFFFFF) ^ CRC24Q[(crc >> 16) ^ b]

    return end - j if crc == int.from_bytes(stream[end - 3:end], 'big') else 0


def parse_ubx(stream):
    """Return (frames, stats). A frame is (start, end, cls, id, payload); end is the offset past the checksum.

    Valid RTCM3 frames between UBX frames (PPK output) are counted, not reported as junk.
    """
    buf = np.frombuffer(stream, dtype=np.uint8)
    frames = []
    bad_checksum = 0
    skipped = 0
    skipped_leading = 0
    truncated = 0
    rtcm_frames = 0
    rtcm_bytes = 0
    junk = []  # offsets of the bytes in neither a UBX nor an RTCM3 frame, after the first frame
    bad = []  # offsets of the frames with a bad checksum
    i = 0
    n = len(stream)

    while True:
        j = stream.find(b'\xb5\x62', i)

        if j < 0:
            j = n

        # RTCM3 frames in the gap
        k = i

        while k < j:
            r = rtcm3_frame_at(stream, k) if stream[k] == 0xD3 else 0

            if r:
                rtcm_frames += 1
                rtcm_bytes += r
                k += r

            else:
                if frames:
                    skipped += 1
                    junk.append(k)

                else:
                    skipped_leading += 1

                k += 1

        if k > j:
            # an RTCM3 frame ran over the UBX sync we found, which was inside it
            i = k
            continue

        if j >= n:
            break

        i = j

        if j + 6 > n:
            truncated += n - j
            break

        length = stream[j + 4] | (stream[j + 5] << 8)
        end = j + 8 + length

        if end > n:
            if stream.find(b'\xb5\x62', j + 2) < 0:
                truncated += n - j
                break

            # a sync inside lost data can carry any length; the frames after it still count
            if frames:
                skipped += 2
                junk += [j, j + 1]

            else:
                skipped_leading += 2

            i = j + 2
            continue

        body = buf[j + 2:j + 6 + length].astype(np.uint32)
        ck_a = int(body.sum()) & 0xff
        ck_b = int((np.arange(len(body), 0, -1, dtype=np.uint32) * body).sum()) & 0xff

        if ck_a == stream[end - 2] and ck_b == stream[end - 1]:
            frames.append((j, end, stream[j + 2], stream[j + 3], stream[j + 6:j + 6 + length]))
            i = end

        else:
            if frames:
                bad_checksum += 1
                skipped += 2
                junk += [j, j + 1]
                bad.append(j)

            else:
                skipped_leading += 2

            i = j + 2

    return frames, {'bad_checksum': bad_checksum, 'skipped_bytes': skipped, 'leading_bytes': skipped_leading,
                    'truncated_bytes': truncated, 'rtcm_frames': rtcm_frames, 'rtcm_bytes': rtcm_bytes,
                    'junk_offsets': np.array(junk, dtype=np.int64), 'bad_offsets': np.array(bad, dtype=np.int64)}


def table(rows, names):
    """Rows of numbers as a dict of float columns."""
    a = np.array(rows, dtype=float) if rows else np.zeros((0, len(names)))
    return {name: a[:, i] for i, name in enumerate(names)}


PVT = ['t', 'itow', 'fix', 'fix_ok', 'carr', 'numsv', 'hacc', 'vacc', 'sacc', 'pdop', 'utc', 'lat', 'lon']
DOP = ['itow', 'hdop', 'vdop']
STATUS = ['t', 'itow', 'fix', 'fix_ok', 'ttff', 'msss', 'spoof']
SAT = ['t', 'itow', 'gnss', 'sv', 'cno', 'elev', 'azim', 'used', 'quality', 'health', 'orbit', 'eph', 'alm']
SIG = ['t', 'itow', 'gnss', 'sv', 'sig', 'cno', 'quality', 'used', 'health', 'corr']
RF = ['t', 'block', 'jam_state', 'ant_status', 'ant_power', 'noise', 'agc', 'cw']
SECSIG = ['t', 'jam_state', 'spoof_state']


def decode(frames, arrival):
    rows = defaultdict(list)
    span = []
    jammed = Counter()

    for start, end, cls, mid, p in frames:
        t = arrival(end)

        if (cls, mid) == (0x01, 0x07) and len(p) >= 92:
            itow, year, month, day, hour, minute, sec, valid, tacc, nano, fix, flags, flags2, numsv = \
                struct.unpack_from('<IHBBBBBBIiBBBB', p, 0)
            lon, lat, height, hmsl, hacc, vacc = struct.unpack_from('<iiiiII', p, 24)
            sacc, = struct.unpack_from('<I', p, 68)
            pdop, = struct.unpack_from('<H', p, 76)
            utc = np.nan

            if (valid & 0x03) == 0x03:
                try:
                    utc = (datetime.datetime(year, month, day, hour, minute, sec,
                                             tzinfo=datetime.timezone.utc).timestamp() * 1e6 + nano / 1e3)
                except ValueError:
                    pass

            rows['pvt'].append((t, itow, fix, flags & 1, flags >> 6 & 3, numsv, hacc / 1e3, vacc / 1e3, sacc / 1e3,
                                pdop / 100, utc, lat * 1e-7, lon * 1e-7))

        elif (cls, mid) == (0x01, 0x04) and len(p) >= 18:
            itow, gdop, pdop, tdop, vdop, hdop = struct.unpack_from('<IHHHHH', p, 0)
            rows['dop'].append((itow, hdop / 100, vdop / 100))

        elif (cls, mid) == (0x01, 0x03) and len(p) >= 16:
            itow, fix, flags, fixstat, flags2, ttff, msss = struct.unpack_from('<IBBBBII', p, 0)
            rows['status'].append((t, itow, fix, flags & 1, ttff, msss, flags2 >> 3 & 3))

        elif (cls, mid) == (0x01, 0x35) and len(p) >= 8:
            itow, version, num = struct.unpack_from('<IBB', p, 0)

            for k in range(num):
                o = 8 + 12 * k

                if o + 12 > len(p):
                    break

                gnss, sv, cno, elev, azim, prres, flags = struct.unpack_from('<BBBbhhI', p, o)

                if sv == 255:
                    continue

                rows['sat'].append((t, itow, gnss, sv, cno, elev, azim, flags >> 3 & 1, flags & 7, flags >> 4 & 3,
                                    flags >> 8 & 7, flags >> 11 & 1, flags >> 12 & 1))

        elif (cls, mid) == (0x01, 0x43) and len(p) >= 8:
            itow, version, num = struct.unpack_from('<IBB', p, 0)

            for k in range(num):
                o = 8 + 16 * k

                if o + 16 > len(p):
                    break

                gnss, sv, sig, freq, prres, cno, quality, corr, iono, sigflags = struct.unpack_from('<BBBBhBBBBH', p, o)

                if sv == 255:
                    continue

                rows['sig'].append((t, itow, gnss, sv, sig, cno, quality, sigflags >> 3 & 1, sigflags & 3, corr))

        elif (cls, mid) == (0x0a, 0x31) and len(p) >= 4:
            num = p[1]

            for k in range(num):
                o = 4 + 272 * k

                if o + 272 > len(p):
                    break

                spectrum = np.frombuffer(p[o:o + 256], dtype=np.uint8) * 0.25
                span_hz, res, center, pga = struct.unpack_from('<IIIB', p, o + 256)
                span.append((t, k, spectrum, span_hz, res, center, pga))

        elif (cls, mid) == (0x0a, 0x38) and len(p) >= 4:
            num = p[1]

            for k in range(num):
                o = 4 + 24 * k

                if o + 24 > len(p):
                    break

                block, flags, ant_status, ant_power = struct.unpack_from('<BBBB', p, o)
                noise, agc, cw = struct.unpack_from('<HHB', p, o + 12)
                rows['rf'].append((t, block, flags & 3, ant_status, ant_power, noise, agc / 8191 * 100, cw))

        elif (cls, mid) == (0x27, 0x09) and len(p) >= 2:
            if p[0] >= 2:
                # version 2 (X20): one flags byte, then the jamming state per center frequency
                rows['secsig'].append((t, p[1] >> 1 & 3, p[1] >> 4 & 7))

                for k in range(p[3] if len(p) >= 4 else 0):
                    if 4 + 4 * k + 4 <= len(p):
                        word, = struct.unpack_from('<I', p, 4 + 4 * k)
                        jammed[(word & 0xFFFFFF) / 1e3] += word >> 24 & 1

            elif len(p) >= 5:
                # version 1 (F9): jamming flags in byte 1, spoofing flags in byte 4
                rows['secsig'].append((t, p[1] >> 1 & 3, p[4] >> 1 & 7))

    pvt = table(rows['pvt'], PVT)
    dop = table(rows['dop'], DOP)

    # The flight controller checks PDOP as the root sum of squares of the HDOP and VDOP the node sends (NAV-DOP),
    # which comes out lower than NAV-PVT's pDOP; take NAV-DOP's for the epoch where the stream has it.
    pvt['pdop_pvt'] = pvt['pdop'].copy()

    if len(dop['itow']):
        k = {int(i): n for n, i in enumerate(dop['itow'])}

        for n, itow in enumerate(pvt['itow']):
            j = k.get(int(itow))

            if j is not None:
                pvt['pdop'][n] = np.hypot(dop['hdop'][j], dop['vdop'][j])

    dec = {'pvt': pvt, 'status': table(rows['status'], STATUS), 'sat': table(rows['sat'], SAT),
           'sig': table(rows['sig'], SIG), 'rf': table(rows['rf'], RF), 'secsig': table(rows['secsig'], SECSIG),
           'span': span, 'jammed_freqs': jammed}
    sig = dec['sig']
    sig['band'] = np.array([SIGNAL_BAND.get((int(g), int(s)), '') for g, s in zip(sig['gnss'], sig['sig'])])
    return dec


# ----------------------------------------------------------------------------------------------------------------------
# Analysis
# ----------------------------------------------------------------------------------------------------------------------

def receiver_runs(dec, log_start, log_end):
    """The receiver's runs between (re)starts, from NAV-STATUS's time since startup: [(start, first, last)], where
    start is the receiver's start time on the flight controller clock (before the log if it started earlier) and
    first..last the part of the log it covers. Without NAV-STATUS, one run from the log start."""
    st = dec['status']

    if not len(st['t']):
        return [(log_start, log_start, log_end)]

    starts = st['t'] - st['msss'] * 1e3
    # a restart sets the time since startup back; the start time itself jitters by the message's latency
    new = np.concatenate(([True], np.diff(st['msss']) < -1000))
    idx = np.flatnonzero(new)
    runs = []

    for k, i in enumerate(idx):
        j = idx[k + 1] if k + 1 < len(idx) else len(st['t'])
        first = log_start if k == 0 else st['t'][i]
        last = st['t'][idx[k + 1]] if k + 1 < len(idx) else log_end
        runs.append((float(np.median(starts[i:j])), float(first), float(last)))

    return runs


def passing_runs(t, ok):
    """(start, end) of each stretch where ok holds, in time t."""
    out = []
    start = None

    for i in range(len(t)):
        if ok[i] and start is None:
            start = t[i]

        if not ok[i] and start is not None:
            out.append((start, t[i]))
            start = None

    if start is not None:
        out.append((start, t[-1]))

    return out


def cleared_at(t, ok, hold_us):
    """When a check first held for hold_us without a failure, as the flight controller requires, or None, and whether
    it was already passing at the first sample."""
    for start, end in passing_runs(t, ok):
        if end - start >= hold_us:
            return start + hold_us, start == t[0]

    return None, False


def gate(dec, limits):
    """Each enabled check per NAV-PVT epoch: {name: (label, pass array, value array, threshold)}."""
    pvt = dec['pvt']
    mask = int(limits['mask'])
    checks = {'fix': ('3D fix', ((pvt['fix'] == 3) | (pvt['fix'] == 4)) & (pvt['fix_ok'] > 0), pvt['fix'], 3)}
    spec = {
        'nsats': ('satellites >= {:.0f}', pvt['numsv'] >= limits['nsats'], pvt['numsv']),
        'pdop': ('PDOP <= {:.1f}', pvt['pdop'] <= limits['pdop'], pvt['pdop']),
        'eph': ('hAcc <= {:.1f} m', pvt['hacc'] <= limits['eph'], pvt['hacc']),
        'epv': ('vAcc <= {:.1f} m', pvt['vacc'] <= limits['epv'], pvt['vacc']),
        'sacc': ('sAcc <= {:.2f} m/s', pvt['sacc'] <= limits['sacc'], pvt['sacc']),
    }

    for key, (label, ok, value) in spec.items():
        if mask >> CHECK_MASK_BIT[key] & 1:
            checks[key] = (label.format(limits[key]), ok, value, limits[key])

    return checks


def ephemeris_waits(dec, run):
    """Per satellite tracked in the run (code locked): seconds from first tracked to ephemeris available, None if it
    never got one, and its median C/N0 while tracked without. Satellites with ephemeris when first tracked are left out
    (a warm or hot start)."""
    sat = dec['sat']
    start, first, last = run
    rows = (sat['t'] >= first) & (sat['t'] < last)
    waits = []

    for key in sorted(set(zip(sat['gnss'][rows], sat['sv'][rows]))):
        m = rows & (sat['gnss'] == key[0]) & (sat['sv'] == key[1])
        tracked = m & (sat['quality'] >= 4)

        if not tracked.any():
            continue

        t_track = sat['t'][tracked].min()

        if sat['eph'][tracked][0] > 0:
            continue

        has = m & (sat['eph'] > 0) & (sat['t'] >= t_track)
        without = tracked & (sat['eph'] == 0)
        cno = float(np.median(sat['cno'][without])) if without.any() else np.nan
        wait = (sat['t'][has].min() - t_track) / 1e6 if has.any() else None
        waits.append((key, wait, cno, (sat['t'][tracked].max() - t_track) / 1e6))

    return waits


def satellite_states(dec):
    """Per NAV-SAT epoch, how many satellites are used, tracked with ephemeris but unused, tracked without ephemeris,
    acquired or searching, and visible with no signal."""
    sat = dec['sat']
    out = defaultdict(lambda: np.zeros(5))

    for t, used, q, eph in zip(sat['t'], sat['used'], sat['quality'], sat['eph']):
        if used:
            k = 0
        elif q >= 4 and eph:
            k = 1
        elif q >= 4:
            k = 2
        elif q >= 1:
            k = 3
        else:
            k = 4

        out[t][k] += 1

    ts = np.array(sorted(out))
    return ts, np.array([out[t] for t in ts]).reshape(-1, 5)


def strongest(sig, n=4):
    """Per band and NAV-SIG epoch, the mean C/N0 of the n strongest tracked signals: (times, values)."""
    out = {}

    for band in BANDS:
        m = (sig['band'] == band) & (sig['cno'] > 0)

        if not m.any():
            continue

        per = defaultdict(list)

        for t, c in zip(sig['t'][m], sig['cno'][m]):
            per[t].append(c)

        ts = np.array(sorted(per))
        out[band] = (ts, np.array([np.mean(sorted(per[t])[-n:]) for t in ts]))

    return out


def signal_elevation(dec):
    """NAV-SIG rows with the elevation and azimuth of their satellite from the latest NAV-SAT: (elev, azim) arrays,
    NaN where NAV-SAT has none."""
    sat, sig = dec['sat'], dec['sig']
    el = np.full(len(sig['t']), np.nan)
    az = np.full(len(sig['t']), np.nan)

    if not len(sat['t']) or not len(sig['t']):
        return el, az

    look = {}

    for itow, g, s, e, a in zip(sat['itow'], sat['gnss'], sat['sv'], sat['elev'], sat['azim']):
        look[(itow, g, s)] = (e, a)

    itows = np.array(sorted(set(sat['itow'])))
    k = np.searchsorted(itows, sig['itow'], side='right') - 1

    for i in range(len(sig['t'])):
        if k[i] >= 0:
            v = look.get((itows[k[i]], sig['gnss'][i], sig['sv'][i]))

            if v and -90 <= v[0] <= 90:
                el[i], az[i] = v

    return el, az


ELEV_EDGES = np.arange(0, 95, 10)


def elevation_curve(dec, el):
    """Per band: elevation bin centers and median C/N0 of tracked signals, bins with at least 20 samples from at least
    three satellites."""
    sig = dec['sig']
    out = {}

    for band in BANDS:
        m = (sig['band'] == band) & (sig['cno'] > 0) & np.isfinite(el)

        if not m.any():
            continue

        centers, medians, counts = [], [], []

        for lo, hi in zip(ELEV_EDGES[:-1], ELEV_EDGES[1:]):
            b = m & (el >= lo) & (el < hi)

            if b.sum() >= 20 and len(set(zip(sig['gnss'][b], sig['sv'][b]))) >= 3:
                centers.append((lo + hi) / 2)
                medians.append(np.median(sig['cno'][b]))
                counts.append(int(b.sum()))

        out[band] = (np.array(centers), np.array(medians), np.array(counts))

    return out


def sat_elevation_curve(sat):
    """Median NAV-SAT C/N0 per 5 deg of elevation, for the residuals in the sky."""
    m = (sat['cno'] > 0) & (sat['elev'] >= 0) & (sat['elev'] <= 90)
    edges = np.arange(0, 95, 5)
    centers, medians = [], []

    for lo, hi in zip(edges[:-1], edges[1:]):
        b = m & (sat['elev'] >= lo) & (sat['elev'] < hi)

        if b.sum() >= 10:
            centers.append((lo + hi) / 2)
            medians.append(np.median(sat['cno'][b]))

    return np.array(centers), np.array(medians)


AZ_STEP = 30
EL_EDGES_SKY = np.array([0, 15, 30, 45, 60, 90])


def sky_residuals(sat):
    """Median C/N0 minus this log's median at the same elevation, per sky cell (azimuth x elevation): (grid, counts).
    A cell well below zero is a direction that is weaker than the rest of the sky at the same elevation."""
    az_edges = np.arange(0, 360 + AZ_STEP, AZ_STEP)
    grid = np.full((len(az_edges) - 1, len(EL_EDGES_SKY) - 1), np.nan)
    counts = np.zeros_like(grid, dtype=int)
    x, y = sat_elevation_curve(sat)
    m = (sat['cno'] > 0) & (sat['elev'] >= 0) & (sat['elev'] <= 90) & (sat['azim'] >= 0) & (sat['azim'] <= 360)

    if len(x) < 2 or not m.any():
        return az_edges, grid, counts

    resid = sat['cno'][m] - np.interp(sat['elev'][m], x, y)
    ai = np.clip(np.digitize(sat['azim'][m], az_edges) - 1, 0, len(az_edges) - 2)
    ei = np.clip(np.digitize(sat['elev'][m], EL_EDGES_SKY) - 1, 0, len(EL_EDGES_SKY) - 2)

    for a in range(grid.shape[0]):
        for e in range(grid.shape[1]):
            c = (ai == a) & (ei == e)
            counts[a, e] = int(c.sum())

            if counts[a, e] >= 30:
                grid[a, e] = np.median(resid[c])

    return az_edges, grid, counts


def spectrum_excess(dec, ref):
    """Per RF block both logs share, this log's mean spectrum (PGA removed) against the reference's: the band's offset
    {block: dB} (the median difference, which a different gain ahead of the receiver or broadband noise moves), and
    the lines standing at least 6 dB above that offset, the strongest first: [(block, MHz, dB)]."""
    out = []
    offsets = {}

    for b in sorted(set(r[1] for r in dec['span'])):
        rows = [r for r in dec['span'] if r[1] == b]
        center, span = rows[-1][5], rows[-1][3]
        rrows = [r for r in ref['span'] if r[1] == b and r[5] == center]

        if not rrows:
            continue

        mean = (np.stack([r[2] for r in rows]) - np.array([r[6] for r in rows], dtype=float)[:, None]).mean(axis=0)
        rmean = (np.stack([r[2] for r in rrows]) - np.array([r[6] for r in rrows], dtype=float)[:, None]).mean(axis=0)
        # three bins wide: one bin is about 0.5 MHz, and a line can straddle two
        diff = np.convolve(mean - rmean, np.ones(3) / 3, mode='same')
        offsets[b] = float(np.median(diff[64:192]))
        diff -= offsets[b]
        f = (center + span * (np.arange(256) - 127) / 256) / 1e6
        peaks = [i for i in range(1, 255) if diff[i] >= 6 and diff[i] >= diff[i - 1] and diff[i] >= diff[i + 1]]
        out += [(b, f[i], diff[i]) for i in peaks]

    return offsets, sorted(out, key=lambda x: -x[2])


def block_names(dec):
    """RF block -> center frequency label from MON-SPAN, for the MON-RF lines."""
    names = {}

    for t, k, spectrum, span, res, center, pga in dec['span']:
        names[k] = '{:.0f} MHz'.format(center / 1e6)

    return names


def latency_vs_fix2(dec, gnss):
    """Per epoch: NAV-PVT arrival through the tunnel minus the typical Fix2 arrival for that epoch [ms].

    The logged Fix2 arrivals map receiver UTC onto the flight controller clock: the median of Fix2 arrival minus
    epoch time. Returns (lag, itow) for every NAV-PVT with valid time.
    """
    pvt = dec['pvt']

    if gnss is None or not len(pvt['t']) or 'time_utc_usec' not in gnss:
        return None, None

    valid = gnss['time_utc_usec'] > 0

    if not valid.any():
        return None, None

    offset = np.median(gnss['timestamp'][valid].astype(np.int64) - gnss['time_utc_usec'][valid].astype(np.int64))
    ok = np.isfinite(pvt['utc'])

    if not ok.any():
        return None, None

    return (pvt['t'][ok] - (pvt['utc'][ok] + offset)) / 1e3, pvt['itow'][ok].astype(np.int64)


def near_restart(times, runs, t0):
    """Which of the times fall from 5 s before a receiver restart inside the log to 30 s after it."""
    near = np.zeros(len(times), bool)

    for start, first, last in runs:
        if start >= t0:
            near |= (times >= start - 5e6) & (times < start + 30e6)

    return near


def fmt_s(seconds):
    if seconds is None:
        return 'never'

    if abs(seconds) < 10:
        return '{:.1f} s'.format(seconds)

    if abs(seconds) < 120:
        return '{:.0f} s'.format(seconds)

    if abs(seconds) < 7200:
        return '{:.0f} min {:02.0f} s'.format(seconds // 60, seconds % 60)

    return '{:.0f} h {:02.0f} min'.format(seconds // 3600, seconds % 3600 // 60)


# ----------------------------------------------------------------------------------------------------------------------
# Figures
# ----------------------------------------------------------------------------------------------------------------------

def style(ax, ylabel=None):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)

    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)

    for side in ('left', 'bottom'):
        ax.spines[side].set_color(TEXT_2)

    ax.tick_params(colors=TEXT_2, labelsize=8)

    if ylabel:
        ax.set_ylabel(ylabel, color=TEXT, fontsize=9)


def log_axis(ax, ticks):
    ax.set_yscale('log')
    ax.set_yticks(ticks)
    ax.yaxis.set_major_formatter(ScalarFormatter())
    ax.yaxis.set_minor_formatter(NullFormatter())


def rolling_median(y, k=10):
    """Rolling median over k samples: a band's strongest few signals jump from epoch to epoch."""
    k = min(k, len(y))
    return np.array([np.median(y[max(0, j - k + 1):j + 1]) for j in range(len(y))])


def rtk_line(ax):
    """The C/N0 u-blox asks for on average for RTK, labelled so it doesn't read as a grid line."""
    ax.axhline(CNO_RTK, color=TEXT_2, linewidth=0.9, linestyle='--', zorder=1)
    ax.annotate('{} dB-Hz'.format(CNO_RTK), (1, CNO_RTK), xycoords=('axes fraction', 'data'), xytext=(-2, 2),
                textcoords='offset points', ha='right', va='bottom', fontsize=7, color=TEXT_2)


def label_end(ax, x, y, text, color):
    ax.annotate(text, (x, y), xytext=(4, 0), textcoords='offset points', va='center', fontsize=8, color=TEXT)
    ax.plot([x], [y], 'o', color=color, markersize=4)


def mark_restarts(ax, runs, t0, top=False):
    """A vertical line at every receiver start inside the log."""
    for k, (start, first, last) in enumerate(runs):
        if start >= t0:
            x = (start - t0) / 60e6
            ax.axvline(x, color=TEXT_2, linewidth=0.8)

            if top:
                ax.annotate('receiver (re)start', (x, 1), xycoords=('data', 'axes fraction'), xytext=(3, -2),
                            textcoords='offset points', fontsize=7, color=TEXT_2, va='top')


def status_rows(ax, rows, t0, t_end):
    """Pass/fail strips, one per row: (label, times, pass array)."""
    for i, (label, t, ok) in enumerate(rows):
        y = len(rows) - 1 - i

        if not len(t):
            ax.broken_barh([(0, (t_end - t0) / 60e6)], (y - 0.35, 0.7), color=NO_DATA)
            continue

        x = (np.asarray(t, dtype=float) - t0) / 60e6
        step = np.median(np.diff(x)) if len(x) > 1 else 0
        ax.broken_barh([(0, (t_end - t0) / 60e6)], (y - 0.35, 0.7), color=NO_DATA, linewidth=0)
        # a sample stands until the next one, or for 1 s where the next is later than that
        ends = np.minimum(np.append(x[1:], x[-1] + step), x + max(step * 5, 1 / 60))
        change = np.flatnonzero((np.diff(ok.astype(int)) != 0) | (ends[:-1] < x[1:])) + 1
        bounds = np.concatenate(([0], change, [len(ok)]))

        for a, b in zip(bounds[:-1], bounds[1:]):
            ax.broken_barh([(x[a], ends[b - 1] - x[a])], (y - 0.35, 0.7), color=GOOD if ok[a] else CRITICAL,
                           linewidth=0)

    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows][::-1], fontsize=8, color=TEXT)
    ax.set_ylim(-0.6, len(rows) - 0.4)
    ax.tick_params(colors=TEXT_2, labelsize=8)

    for side in ('top', 'right', 'left'):
        ax.spines[side].set_visible(False)

    ax.legend(handles=[Patch(color=GOOD, label='pass'), Patch(color=CRITICAL, label='fail'),
                       Patch(color=NO_DATA, label='no data')], loc='lower left', bbox_to_anchor=(0, 1.0), ncol=3,
              fontsize=8, frameon=False)


def fig_overview(dec, an, t0, t_end, path, title):
    pvt = dec['pvt']
    rf = dec['rf']
    checks = an['checks']
    tm = (pvt['t'] - t0) / 60e6
    names = block_names(dec)
    rows = [('receiver: modelled checks', pvt['t'], an['all_pass'])]
    fc = an['fc']

    if fc is not None:
        rows.append(('flight controller: checks\n(while it used this receiver)', fc['t'], fc['passed']))

        if fc['fusing'] is not None:
            rows.append(('flight controller: fusing GNSS\n(any receiver)', fc['fusing'][0], fc['fusing'][1]))

    fig, axes = plt.subplots(7, 1, figsize=(11, 15), sharex=True,
                             gridspec_kw={'height_ratios': [0.2 * len(rows) + 0.25, 1, 1, 1, 1, 1, 1]})
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')
    status_rows(axes[0], rows, t0, t_end)

    ax = axes[1]
    style(ax, 'satellites')
    ax.plot(tm, pvt['numsv'], color=SERIES[0], linewidth=1.5, label='used (NAV-PVT)')
    ts, states = satellite_states(dec)

    if len(ts):
        ax.plot((ts - t0) / 60e6, states[:, :3].sum(axis=1), color=SERIES[1], linewidth=1.5,
                label='tracked (NAV-SAT)')

    if 'nsats' in checks:
        ax.axhline(checks['nsats'][3], color=TEXT_2, linewidth=0.8)

    ax.legend(loc='lower right', fontsize=8, frameon=False, ncol=2)

    ax = axes[2]
    style(ax, 'accuracy [m]')
    ax.plot(tm, pvt['hacc'], color=SERIES[0], linewidth=1.5, label='hAcc')
    ax.plot(tm, pvt['vacc'], color=SERIES[1], linewidth=1.5, label='vAcc')

    for key, color in (('eph', SERIES[0]), ('epv', SERIES[1])):
        if key in checks:
            ax.axhline(checks[key][3], color=color, linewidth=0.8)
            ax.annotate('{} limit'.format(key.upper()), (1, checks[key][3]), xycoords=('axes fraction', 'data'),
                        xytext=(-2, 2), textcoords='offset points', ha='right', fontsize=7, color=TEXT_2)

    log_axis(ax, [0.01, 0.03, 0.1, 0.3, 1, 3, 10, 30, 100, 300, 1000])
    if len(tm):
        hi = max(np.nanmax(np.minimum(pvt['vacc'], 1000)), checks.get('epv', (0, 0, 0, 5))[3]) * 1.5
        ax.set_ylim(max(0.005, min(np.nanmin(pvt['hacc']), np.nanmin(pvt['vacc'])) * 0.7), hi)
    ax.legend(loc='lower left', fontsize=8, frameon=False, ncol=2)

    ax = axes[3]
    style(ax, 'strongest 4, C/N0 [dB-Hz]')
    top = strongest(dec['sig'])

    for band in BANDS:
        if band in top:
            x, y = top[band]
            ax.plot((x - t0) / 60e6, rolling_median(y), color=SERIES[BANDS.index(band)], linewidth=1.5, label=band)

    rtk_line(ax)
    ax.set_ylabel('strongest 4, C/N0 [dB-Hz]\n10 s median', color=TEXT, fontsize=9)

    if top:
        ax.legend(loc='lower right', fontsize=8, frameon=False, ncol=len(top))

    else:
        ax.text(0.5, 0.5, 'no NAV-SIG in the stream (needs GPS_SAT_INFO 2 or 3)', transform=ax.transAxes, ha='center',
                fontsize=9, color=TEXT_2)

    blocks = sorted(set(int(b) for b in rf['block']))

    for ax, col, ylabel in ((axes[4], 'cw', 'CW jamming indicator'), (axes[5], 'agc', 'AGC [% of max gain]'),
                            (axes[6], 'noise', 'noise per ms')):
        style(ax, ylabel)

        for b in blocks:
            m = rf['block'] == b
            ax.plot((rf['t'][m] - t0) / 60e6, rf[col][m], color=SERIES[b], linewidth=1.5,
                    label='RF block {} {}'.format(b, names.get(b, '')))

        if blocks:
            ax.legend(loc='upper left', fontsize=8, frameon=False, ncol=len(blocks))

    for ax in axes[1:]:
        mark_restarts(ax, an['runs'], t0, top=ax is axes[1])

    axes[-1].set_xlabel('time since log start [min]', color=TEXT, fontsize=9)
    finish(fig, path, notes_overview(an))


def fig_acquisition(dec, an, t0, t_end, path, title):
    pvt = dec['pvt']
    checks = an['checks']
    rows = [(label, pvt['t'], ok) for key, (label, ok, value, limit) in checks.items()]
    fc = an['fc']

    if fc is not None:
        rows.append(('flight controller: checks\n(while it used this receiver)', fc['t'], fc['passed']))

        if fc['fusing'] is not None:
            rows.append(('flight controller: fusing GNSS\n(any receiver)', fc['fusing'][0], fc['fusing'][1]))

    fig, axes = plt.subplots(4, 1, figsize=(11, 13), sharex=True,
                             gridspec_kw={'height_ratios': [0.4 * len(rows) + 0.3, 1.6, 1, 1]})
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')
    status_rows(axes[0], rows, t0, t_end)

    # where every satellite stands
    ax = axes[1]
    style(ax, 'satellites')
    ts, states = satellite_states(dec)

    if len(ts):
        x = (ts - t0) / 60e6
        labels = ['used', 'tracked, ephemeris, not used', 'tracked, no ephemeris', 'acquiring or unusable']
        ax.stackplot(x, states[:, :4].T, colors=ORDINAL, labels=labels, edgecolor='white', linewidth=0.6)
        ax.plot(x, states.sum(axis=1), color=TEXT_2, linewidth=1, label='all known to be visible')
        ax.legend(loc='lower left', bbox_to_anchor=(0, 1.0), fontsize=8, frameon=False, ncol=5)

    else:
        ax.text(0.5, 0.5, 'no NAV-SAT in the stream (needs GPS_SAT_INFO 1 or 3)', transform=ax.transAxes,
                ha='center', fontsize=9, color=TEXT_2)

    # used per constellation
    ax = axes[2]
    style(ax, 'used per constellation')
    sat = dec['sat']

    for g in sorted(set(int(v) for v in sat['gnss'][sat['used'] > 0])):
        m = (sat['gnss'] == g) & (sat['used'] > 0)
        per = Counter(sat['t'][m].tolist())
        x = np.array(ts)
        ax.plot((x - t0) / 60e6, [per.get(t, 0) for t in x], color=GNSS_COLOR.get(g, TEXT_2), linewidth=1.5,
                label=GNSS_NAMES.get(g, str(g)))

    if (sat['used'] > 0).any():
        ax.legend(loc='lower left', bbox_to_anchor=(0, 1.0), fontsize=8, frameon=False, ncol=7)

    ax = axes[3]
    style(ax, 'PDOP')
    ax.plot((pvt['t'] - t0) / 60e6, pvt['pdop'], color=SERIES[0], linewidth=1.5)

    if 'pdop' in checks:
        ax.axhline(checks['pdop'][3], color=TEXT_2, linewidth=0.8)
        ax.annotate('PDOP limit', (1, checks['pdop'][3]), xycoords=('axes fraction', 'data'), xytext=(-2, 2),
                    textcoords='offset points', ha='right', fontsize=7, color=TEXT_2)

    log_axis(ax, [0.5, 1, 2, 5, 10, 20, 50, 100])

    for ax in axes[1:]:
        mark_restarts(ax, an['runs'], t0, top=ax is axes[1])

    axes[-1].set_xlabel('time since log start [min]', color=TEXT, fontsize=9)
    finish(fig, path, notes_acquisition(an))


GNSS_ORDER = [0, 2, 3, 6, 5, 1, 7]
GRAYS = LinearSegmentedColormap.from_list('grays', ['#f2f2f2', '#c2c2c2', '#8c8c8c', '#5c5c5c'])


def fig_signals(dec, an, t0, path, title):
    """C/N0 of every satellite over time, one row each: blue while the solution uses it, gray while it is tracked but
    not used. Rows run by constellation, then by when the satellite was first tracked."""
    sat = dec['sat']
    tracked = sat['cno'] > 0

    if not tracked.any():
        return False

    first = {}

    for t, g, sv in zip(sat['t'][tracked], sat['gnss'][tracked], sat['sv'][tracked]):
        first.setdefault((int(g), int(sv)), t)

    keys = sorted(first, key=lambda k: (GNSS_ORDER.index(k[0]) if k[0] in GNSS_ORDER else 9, first[k], k[1]))
    row = {k: i for i, k in enumerate(keys)}
    ts = np.array(sorted(set(sat['t'])))
    col = np.searchsorted(ts, sat['t'])
    used = np.full((len(keys), len(ts)), np.nan)
    unused = np.full((len(keys), len(ts)), np.nan)

    for i in np.flatnonzero(tracked):
        r = row[(int(sat['gnss'][i]), int(sat['sv'][i]))]
        (used if sat['used'][i] else unused)[r, col[i]] = sat['cno'][i]

    rows_in = 0.13 * len(keys)
    height = 1.75 + rows_in
    fig = plt.figure(figsize=(12, height))
    ax = fig.add_axes([0.11, 0.55 / height, 0.86, rows_in / height])
    cax = [fig.add_axes([0.11, (height - 0.85) / height, 0.4, 0.1 / height]),
           fig.add_axes([0.57, (height - 0.85) / height, 0.4, 0.1 / height])]
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, y=1 - 0.1 / height, ha='left', va='top')
    x = (ts - t0) / 60e6
    y = np.arange(len(keys))
    a = ax.pcolormesh(x, y, used, cmap=SEQ, vmin=15, vmax=50, shading='nearest')
    b = ax.pcolormesh(x, y, unused, cmap=GRAYS, vmin=15, vmax=50, shading='nearest')
    ax.set_yticks(y)
    ax.set_yticklabels(['{}{:02d}'.format(GNSS_LETTER.get(g, '?'), sv) for g, sv in keys], fontsize=6.5, color=TEXT)
    ax.set_ylim(len(keys) - 0.5, -0.5)

    # a rule and a name for each constellation
    starts = [i for i in range(len(keys)) if i == 0 or keys[i][0] != keys[i - 1][0]]

    for k, i in enumerate(starts):
        if i:
            ax.axhline(i - 0.5, color=TEXT_2, linewidth=0.8)

        j = starts[k + 1] if k + 1 < len(starts) else len(keys)
        ax.annotate(GNSS_NAMES.get(keys[i][0], str(keys[i][0])), (0, (i + j - 1) / 2),
                    xycoords=('axes fraction', 'data'), xytext=(-34, 0), textcoords='offset points', ha='right',
                    va='center', fontsize=9, color=TEXT)

    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)

    ax.tick_params(colors=TEXT_2, labelsize=7)
    ax.set_xlabel('time since log start [min]', color=TEXT, fontsize=9)
    mark_restarts(ax, an['runs'], t0)

    for i, (im, label) in enumerate(((a, 'C/N0 [dB-Hz] while used in the solution'),
                                     (b, 'C/N0 [dB-Hz] while tracked, not used'))):
        cb = fig.colorbar(im, cax=cax[i], orientation='horizontal')
        cb.set_label(label, color=TEXT, fontsize=8)
        cb.ax.xaxis.set_label_position('top')
        cb.ax.tick_params(labelsize=7, colors=TEXT_2)

    finish(fig, path, SIGNALS_NOTES, tight=False)
    return True


def fig_antenna(dec, an, path, title, ref_curve=None):
    sat = dec['sat']
    sig = dec['sig']

    if not len(sat['t']) and not len(sig['t']):
        return False

    el = an['sig_elev']
    curve = an['curve']
    present = [b for b in BANDS if b in curve]
    ncol = max(len(present), 3)
    fig = plt.figure(figsize=(4 * ncol, 9.5))
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')

    # C/N0 against elevation, one panel per band: a weak antenna path lowers every elevation, an obstruction only some
    for i, band in enumerate(present):
        ax = fig.add_subplot(2, ncol, i + 1)
        style(ax, 'C/N0 [dB-Hz]' if i == 0 else None)
        m = (sig['band'] == band) & (sig['cno'] > 0) & np.isfinite(el)
        ax.scatter(el[m], sig['cno'][m], s=3, color=SERIES[BANDS.index(band)], alpha=0.15, linewidths=0)
        x, y, n = curve[band]
        ax.plot(x, y, color=TEXT, linewidth=2, label='this log, median')

        if ref_curve and band in ref_curve:
            rx, ry, rn = ref_curve[band]
            ax.plot(rx, ry, color=REFERENCE, linewidth=1.2, zorder=4, label='reference, median')
            d = an['ref_deficit'].get(band)

            if d is not None:
                ax.text(0.98, 0.04, '{:+.1f} dB vs reference'.format(d), transform=ax.transAxes, ha='right',
                        fontsize=8, color=TEXT)

        rtk_line(ax)
        ax.set_title('{} ({} signals)'.format(band, int(m.sum())), fontsize=9, color=TEXT, loc='left')
        ax.set_xlabel('elevation [deg]', color=TEXT, fontsize=9)
        ax.set_xlim(0, 90)
        ax.set_ylim(10, 55)

        if i == 0:
            ax.legend(loc='upper left', fontsize=7, frameon=False)

    # sky: C/N0 of each satellite at its position
    ax = fig.add_subplot(2, 2, 3, projection='polar')
    ax.set_theta_zero_location('N')
    ax.set_theta_direction(-1)
    m = (sat['cno'] > 0) & (sat['elev'] >= 0) & (sat['elev'] <= 90) & (sat['azim'] >= 0)

    if m.any():
        sc = ax.scatter(np.radians(sat['azim'][m]), 90 - sat['elev'][m], c=sat['cno'][m], cmap=SEQ, s=5, vmin=15,
                        vmax=52, linewidths=0)
        cb = fig.colorbar(sc, ax=ax, pad=0.1, shrink=0.8)
        cb.set_label('C/N0 [dB-Hz]', color=TEXT_2, fontsize=8)
        cb.ax.tick_params(labelsize=7, colors=TEXT_2)

    polar_axes(ax)
    ax.set_title('sky: C/N0 per satellite (NAV-SAT)', fontsize=9, color=TEXT, loc='left', pad=14)

    # sky: residual against the elevation median, per cell
    ax = fig.add_subplot(2, 2, 4, projection='polar')
    ax.set_theta_zero_location('N')
    ax.set_theta_direction(-1)
    az_edges, grid, counts = an['sky']
    theta, r = np.meshgrid(np.radians(az_edges), 90 - EL_EDGES_SKY)
    pm = ax.pcolormesh(theta, r, grid.T, cmap=DIVERGING, vmin=-10, vmax=10, shading='flat')
    cb = fig.colorbar(pm, ax=ax, pad=0.1, shrink=0.8)
    cb.set_label('dB against the median at that elevation', color=TEXT_2, fontsize=8)
    cb.ax.tick_params(labelsize=7, colors=TEXT_2)
    polar_axes(ax)
    ax.set_title('sky: weaker (red) and stronger (blue) directions', fontsize=9, color=TEXT, loc='left', pad=14)

    finish(fig, path, notes_antenna(ref_curve))
    return True


def polar_axes(ax):
    ax.set_ylim(0, 90)
    ax.set_yticks([30, 60])
    ax.set_yticklabels(['60\N{DEGREE SIGN}', '30\N{DEGREE SIGN}'], fontsize=7, color=TEXT_2)
    ax.set_rlabel_position(22.5)
    ax.set_xticks(np.radians([0, 90, 180, 270]))
    ax.set_xticklabels(['N', 'E', 'S', 'W'], fontsize=8, color=TEXT_2)
    ax.tick_params(labelsize=7, colors=TEXT_2)


def fig_spectrum(dec, t0, path, title, ref=None):
    blocks = sorted(set(r[1] for r in dec['span']))

    if not blocks:
        return False

    fig, axes = plt.subplots(len(blocks), 2, figsize=(14, 3.6 * len(blocks)), squeeze=False,
                             gridspec_kw={'width_ratios': [3, 2]})
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')

    for row, b in enumerate(blocks):
        rows = [r for r in dec['span'] if r[1] == b]
        t = np.array([(r[0] - t0) / 60e6 for r in rows])
        span, center, pga = rows[-1][3], rows[-1][5], np.array([r[6] for r in rows], dtype=float)
        # the spectrum is measured after the PGA; taking its gain out makes levels comparable while the AGC moves it
        spec = np.stack([r[2] for r in rows]) - pga[:, None]
        f = (center + span * (np.arange(256) - 127) / 256) / 1e6

        ax = axes[row][0]
        im = ax.pcolormesh(t, f, spec.T, cmap=SEQ, shading='nearest')
        ax.set_ylabel('RF block {} [MHz]'.format(b), color=TEXT, fontsize=9)
        ax.tick_params(colors=TEXT_2, labelsize=8)
        cb = fig.colorbar(im, ax=ax, pad=0.01)
        cb.set_label('dB, PGA removed', color=TEXT_2, fontsize=8)
        cb.ax.tick_params(labelsize=7, colors=TEXT_2)
        ax.text(0.01, 0.97, 'PGA {:.0f}..{:.0f} dB'.format(pga.min(), pga.max()), transform=ax.transAxes,
                va='top', fontsize=8, color=TEXT, bbox=dict(facecolor='white', edgecolor='none', alpha=0.8))

        if row == len(blocks) - 1:
            ax.set_xlabel('time since log start [min]', color=TEXT, fontsize=9)

        ax = axes[row][1]
        style(ax, 'dB, PGA removed')
        ax.plot(f, spec.mean(axis=0), color=SERIES[0], linewidth=1.5, label='mean')
        ax.plot(f, spec.max(axis=0), color=SERIES[1], linewidth=1.0, label='max hold')
        rrows = [r for r in ref['span'] if r[1] == b and r[5] == center] if ref else []

        if rrows:
            rspec = np.stack([r[2] for r in rrows]) - np.array([r[6] for r in rrows], dtype=float)[:, None]
            ax.plot(f, rspec.mean(axis=0), color=TEXT_2, linewidth=1.0, linestyle='--', label='reference mean')

        ax.legend(loc='lower center', fontsize=8, frameon=False, ncol=3)
        lo, hi = f[0], f[-1]

        for name, mhz in CARRIERS.items():
            if lo < mhz < hi:
                ax.axvline(mhz, color=TEXT_2, linewidth=0.6, linestyle=':')
                ax.text(mhz, ax.get_ylim()[1], name, rotation=90, fontsize=7, color=TEXT_2, va='top', ha='right')

        if row == len(blocks) - 1:
            ax.set_xlabel('frequency [MHz]', color=TEXT, fontsize=9)

    finish(fig, path, notes_spectrum(ref))
    return True


def fig_stream(tun, dec, ulog, t0, path, title):
    ts = tun['timestamps']
    fig, axes = plt.subplots(3, 1, figsize=(11, 9))
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')

    ax = axes[0]
    style(ax, 'tunnel rate [B/s]')
    sec = (ts - ts[0]) // 1_000_000
    rate = np.bincount(sec, weights=tun['lengths'])
    ax.plot((np.arange(len(rate)) * 1e6 + ts[0] - t0) / 60e6, rate, color=SERIES[0], linewidth=1.5)
    lost = tun['transfers_lost'] > 0

    if lost.any():
        ax.plot((ts[lost] - t0) / 60e6, np.full(lost.sum(), rate.max()), 'v', color=SERIES[7], markersize=6,
                label='transfers lost')
        ax.legend(loc='lower right', fontsize=8, frameon=False)

    ax.set_xlabel('time since log start [min]', color=TEXT, fontsize=9)

    ax = axes[1]
    style(ax, 'transfers')
    dt = np.diff(ts) / 1e3

    if len(dt):
        ax.hist(dt, bins=np.arange(0, max(60, np.percentile(dt, 99.9) + 2), 0.5), color=SERIES[0])
    ax.set_yscale('log')
    ax.set_xlabel('time between transfers at the flight controller [ms]', color=TEXT, fontsize=9)

    # arrival of each epoch's NAV-PVT through the tunnel against the Fix2 for the same epoch
    ax = axes[2]
    style(ax, 'epochs')
    lag, itow = latency_vs_fix2(dec, fix2_arrivals(ulog, tun['node']))

    if lag is not None and len(lag):
        ax.hist(lag, bins=np.arange(np.floor(lag.min()) - 1, np.ceil(lag.max()) + 2, 2), color=SERIES[0])
        ax.set_yscale('log')
        ax.axvline(np.median(lag), color=TEXT, linewidth=1)
        ax.text(np.median(lag), ax.get_ylim()[1], ' median {:.1f} ms'.format(np.median(lag)), fontsize=8,
                color=TEXT, va='top')

    ax.set_xlabel('NAV-PVT arrival through the tunnel minus Fix2 arrival, same epoch [ms]', color=TEXT, fontsize=9)

    finish(fig, path, STREAM_NOTES)


# ----------------------------------------------------------------------------------------------------------------------
# How to read each figure, printed under it
# ----------------------------------------------------------------------------------------------------------------------

NOTE_SIZE = 8.5  # [pt]


def finish(fig, path, notes, tight=True):
    """Lay the figure out, add notes under it (a list of paragraphs) and save it."""
    if tight:
        fig.tight_layout()

    w, h = fig.get_size_inches()
    width = int(w * 72 * 0.97 / (NOTE_SIZE * 0.5))
    lines = []

    for para in notes:
        lines += textwrap.wrap(para, width, initial_indent='\N{BULLET} ', subsequent_indent='   ')

    line_in = NOTE_SIZE * 1.5 / 72
    note_h = 0.55 + (len(lines) + 1) * line_in
    new_h = h + note_h

    # move everything up to make room
    for ax in fig.axes:
        x0, y0, aw, ah = ax.get_position().bounds
        ax.set_position([x0, (y0 * h + note_h) / new_h, aw, ah * h / new_h])

    for t in set(fig.texts + ([fig._suptitle] if fig._suptitle else [])):
        x, y = t.get_position()
        t.set_position((x, (y * h + note_h) / new_h))

    fig.set_size_inches(w, new_h)
    top = (note_h - 0.25) / new_h
    fig.add_artist(plt.Line2D([0.01, 0.99], [top + 0.12 / new_h] * 2, color=GRID, linewidth=1))
    fig.text(0.01, top, 'How to read this figure', fontsize=NOTE_SIZE + 1, fontweight='bold', color=TEXT, va='top')
    fig.text(0.01, top - line_in * 1.4 / new_h, '\n'.join(lines), fontsize=NOTE_SIZE, color=TEXT, va='top',
             linespacing=1.5)
    fig.savefig(path, dpi=110)
    plt.close(fig)


RESTART_NOTE = ('A vertical line marks each time the receiver (re)started: power-up, a reset or a reconfiguration that '
                'restarts it. The findings in summary.txt count times from it.')


def notes_overview(an):
    lim = an['limits']
    return [
        'Top strip: green where the receiver passes the GNSS checks modelled here (3D fix, satellites, PDOP, hAcc, '
        'vAcc, speed accuracy, at this log\'s thresholds), red where it fails, gray where there is no data. The '
        'flight controller\'s own check result shows only while it used this receiver; "fusing GNSS" is whether its '
        'estimator used any receiver.',
        'Satellites: used in the solution, and tracked. Many tracked but few used means satellites without '
        'ephemeris or with weak signals (see acquisition.png). The gray line is the {:.0f}-satellite limit.'.format(
            lim['nsats']),
        'Accuracy: the receiver\'s horizontal and vertical accuracy estimates (hAcc, vAcc) against the flight '
        'controller\'s EPH and EPV limits, on a log scale. GNSS stays out of the estimator until both are under '
        'their limits.',
        'Strongest 4: the C/N0 of the four strongest signals in each band, a 10 s median, the best the antenna '
        'delivers. Under open sky with a good active antenna they sit in the mid-40s dB-Hz or higher; the dashed gray '
        'line is the 40 dB-Hz u-blox asks for on average for RTK. Every band low together points at the antenna path '
        'or what covers the antenna; compare with a known-good log (--reference).',
        'CW jamming indicator per RF block (0 none, 255 strong): continuous-wave interference. A rise that lines up '
        'with falling C/N0 is interference costing signal.',
        'AGC: the gain the receiver applies, as a share of its maximum. It falls when more power arrives, from '
        'interference or an amplifier with more gain. Its level depends on the installation, so compare it with a '
        'known-good log rather than read it alone.',
        'Noise per ms: the receiver\'s noise estimate per RF block; like AGC, compare it between installations.',
        RESTART_NOTE,
    ]


def notes_acquisition(an):
    lim = an['limits']
    return [
        'Top strips: each GNSS check over time, green where it passes. The flight controller uses the receiver only '
        'after every check has held for {:.0f} s, so the strip that turns green last is what kept GNSS out. A '
        'flight controller strip shows its own result while it used this receiver.'.format(lim['hold']),
        'Satellite states, stacked: used in the solution; tracked with ephemeris but left out by the receiver; '
        'tracked without ephemeris; acquiring or unusable. The gray line is every satellite the receiver expects to '
        'be visible. A receiver must decode each satellite\'s ephemeris from its signal before using it, which takes '
        'about 30 s at a good signal level. After a cold start, the "tracked, no ephemeris" layer should empty within '
        'a minute or two; if it stays for many minutes, the signals are too weak to decode, and the findings list '
        'those satellites\' C/N0.',
        'Used per constellation: a constellation stuck at 0 contributes nothing, because it is disabled or was not '
        'reacquired.',
        'PDOP: how well the satellites\' geometry fixes the position (lower is better), computed from the receiver\'s '
        'HDOP and VDOP as the flight controller does, against its {:.1f} limit.'.format(lim['pdop']),
        RESTART_NOTE,
    ]


SIGNALS_NOTES = [
    'One row per satellite, grouped by constellation and ordered by when the receiver first tracked it. Blue while '
    'the solution uses the satellite, gray while it is tracked but not used, white while it is not tracked. Darker '
    'is stronger (C/N0).',
    'Rows that stay gray: tracked but never used (no ephemeris, weak, or left out by the receiver). Rows that come '
    'and go: a signal blocked or fading, as by an obstruction or the airframe. A constellation that never returns '
    'after a restart: disabled, or too weak to reacquire. Everything pale: little signal reaches the receiver.',
    RESTART_NOTE,
]


def notes_antenna(ref):
    return [
        'Top: C/N0 against elevation for each band, every signal a dot and the median a black line{}. C/N0 rises '
        'with elevation as the path through the atmosphere shortens and the antenna\'s gain rises toward the zenith. '
        'The dashed gray line is the 40 dB-Hz u-blox asks for on average for RTK.'.format(
            ', the reference log\'s median a thin green line on top of it' if ref else ''),
        'Against the reference: a deficit at every elevation means less signal reaches the receiver, from the '
        'antenna, cable, connectors or amplifier, or from what covers the antenna (radome, skin, a roof). A deficit '
        'at low elevations only is the horizon or nearby obstructions.' if ref else
        'Run with --reference and a log from a known-good installation to see this installation\'s loss in dB.',
        'Bottom left: each satellite\'s track across the sky, colored by C/N0. The center is straight up, the edge '
        'the horizon, north at the top.',
        'Bottom right: each patch of sky against the median C/N0 at the same elevation, red weaker and blue stronger. '
        'A red sector among blue ones is something blocking that direction: a structure, or part of the airframe. A '
        'patch needs 30 samples, so short logs leave gaps (white).',
    ]


def notes_spectrum(ref):
    return [
        'Left: the spectrum of each RF block over time (MON-SPAN), with the receiver\'s programmable gain (PGA) '
        'taken out so that levels compare over time. Right: its mean, its maximum (max hold){}.'.format(
            ' and the reference log\'s mean, dashed' if ref else ''),
        'The broad hump is the band shape set by the receiver\'s filters; dotted lines mark GNSS carriers. Narrow '
        'lines can be the receiver\'s own spurs, which a known-good log of the same receiver shows too. A line the '
        'reference lacks is an emitter near this installation; one in the max hold but not the mean is intermittent, '
        'such as a pulsed radar or a transmitter keyed on and off. The findings list lines 6 dB above the reference.',
        'Vertical stripes in the waterfall are the gain stepping; a whole band raised against the reference is more '
        'gain ahead of the receiver, or broadband noise.',
    ]


STREAM_NOTES = [
    'Top: bytes per second through the tunnel. A drop to zero is the receiver restarting or the node stopping; red '
    'markers are transfers lost on the bus, which leave holes in every other figure.',
    'Middle: time between tunnel transfers at the flight controller, on a log scale.',
    'Bottom: how much later each epoch\'s NAV-PVT arrives through the tunnel than the same epoch\'s position (Fix2). '
    'It is the tunnel\'s delay, which doesn\'t affect navigation; epochs that follow the once-a-second messages '
    'wait longest.',
]


# ----------------------------------------------------------------------------------------------------------------------
# Report
# ----------------------------------------------------------------------------------------------------------------------

def load(ulog_file, node, channel):
    ulog, tun = read_tunnel(ulog_file, node, channel)
    frames, stats = parse_ubx(tun['stream'])
    ends = tun['end_offsets']
    ts = tun['timestamps']

    def arrival(end):
        return int(ts[min(np.searchsorted(ends, end), len(ts) - 1)])

    for key in ('junk', 'bad'):
        k = np.searchsorted(ends, stats[key + '_offsets'], side='right')
        stats[key + '_times'] = ts[np.minimum(k, len(ts) - 1)]
    return ulog, tun, frames, stats, decode(frames, arrival)


def analyze(dec, ulog, tun, ref=None):
    """ref: the reference log's decoded stream and C/N0 curve, or None."""
    t0 = ulog.start_timestamp
    t_end = max(ulog.last_timestamp, int(tun['timestamps'][-1]))
    limits = check_params(ulog)
    checks = gate(dec, limits)
    all_pass = np.all([c[1] for c in checks.values()], axis=0) if len(dec['pvt']['t']) else np.zeros(0, bool)
    el, az = signal_elevation(dec)
    an = {
        'limits': limits,
        'checks': checks,
        'all_pass': all_pass,
        'runs': receiver_runs(dec, t0, t_end),
        'fc': fc_gnss_decision(ulog, tun['node']),
        'sig_elev': el,
        'curve': elevation_curve(dec, el),
        'sky': sky_residuals(dec['sat']),
        'ref_deficit': {},
    }

    if an['fc'] is not None and 'never' in an['fc']:
        an['fc_never'], an['fc'] = an['fc'], None

    if ref is not None:
        for band, (x, y, n) in an['curve'].items():
            if band in ref['curve']:
                rx, ry, rn = ref['curve'][band]
                common = [(a, b - ry[list(rx).index(a)]) for a, b in zip(x, y) if a in rx and a >= 20]

                if common:
                    an['ref_deficit'][band] = float(np.mean([d for a, d in common]))

    return an


def findings(dec, an, tun, stats, frames, t0, ref=None):
    out = []
    p = out.append
    pvt = dec['pvt']
    hold = an['limits']['hold'] * 1e6

    # the stream
    lost = int(tun['transfers_lost'][1:].sum())
    at_restart = near_restart(stats['bad_times'], an['runs'], t0)
    bad = stats['bad_checksum'] - int(at_restart.sum())

    if lost or tun['sequence_gaps'] or bad:
        p('Stream: {} transfers lost before the flight controller, {} messages lost by its logger, {} UBX frames with '
          'a bad checksum. The receiver data below has holes there.'.format(lost, tun['sequence_gaps'], bad))

    else:
        p('Stream: complete, {} UBX frames with no transfer, logger or checksum loss{}.'.format(
            len(frames), ' ({} frame cut short by a receiver reset)'.format(int(at_restart.sum()))
            if at_restart.any() else ''))

    # acquisition, per receiver run
    st = dec['status']

    for k, (start, first, last) in enumerate(an['runs']):
        rows = (pvt['t'] >= first) & (pvt['t'] < last)

        if not rows.any():
            continue

        if not len(st['t']):
            where = 'start unknown without NAV-STATUS, times from the log start'

        elif start >= t0:
            where = '(re)started {:.1f} min into the log'.format((start - t0) / 60e6)

        else:
            where = '(re)started {} before the log'.format(fmt_s((t0 - start) / 1e6))

        line = 'Receiver run {} ({}):'.format(k + 1, where)
        srow = (st['t'] >= first) & (st['t'] < last) & (st['ttff'] > 0) if len(st['t']) else np.zeros(0, bool)

        if srow.any():
            line += ' first fix {} after start.'.format(fmt_s(st['ttff'][srow][0] / 1e3))

        t = pvt['t'][rows]
        base = start if len(st['t']) else first
        cleared = {}

        for key, (label, ok, value, limit) in an['checks'].items():
            c, at_first = cleared_at(t, ok[rows], hold)
            cleared[key] = (label, c, at_first, value[rows])

        if all(c is not None and at_first for label, c, at_first, v in cleared.values()):
            line += ' Every check passed from the first sample of the {}.'.format('log' if k == 0 else 'run')

        elif all(c is not None for label, c, at_first, v in cleared.values()):
            t_pass = max(c for label, c, at_first, v in cleared.values())
            line += ' Checks held {:.0f} s and passed {} after start'.format(hold / 1e6,
                                                                             fmt_s((t_pass - base) / 1e6))
            held_back = [label for label, c, at_first, v in cleared.values() if c > t_pass - 1e6]

            if len(held_back) == len(cleared):
                line += '; every check cleared together {} after start, with {:.0f} satellites in use.'.format(
                    fmt_s((t_pass - hold - base) / 1e6), pvt['numsv'][rows][np.searchsorted(t, t_pass - hold)])

            else:
                line += '; the last to clear: {}. Each check (held): {}.'.format(', '.join(held_back), ', '.join(
                    '{} {}'.format(lb, 'from the first sample' if af else fmt_s((cc - base) / 1e6))
                    for lb, cc, af, v in cleared.values()))

        else:
            failing = ['{} (median {:.2f})'.format(label, np.median(v)) for label, c, at_first, v in cleared.values()
                       if c is None]
            line += ' The checks never held {:.0f} s: {} never did.'.format(hold / 1e6, ', '.join(failing))

        p(line)

        sat = dec['sat']
        end = (sat['t'] >= max(first, last - 300e6)) & (sat['t'] < last)

        if end.any():
            # every constellation the log saw, so one that never came back shows as 0
            per = {int(g): Counter() for g in set(sat['gnss'])}

            for t, g, used, q in zip(sat['t'][end], sat['gnss'][end], sat['used'][end], sat['quality'][end]):
                per[int(g)]['tracked', t] += q >= 4
                per[int(g)]['used', t] += used > 0

            epochs = sorted(set(sat['t'][end]))
            p('  Per constellation over the run\'s last {}, median used / tracked: {}.'.format(
                fmt_s(min(300, (last - first) / 1e6)), ', '.join('{} {:.0f} / {:.0f}'.format(
                    GNSS_NAMES.get(g, g), np.median([c['used', t] for t in epochs]),
                    np.median([c['tracked', t] for t in epochs])) for g, c in sorted(per.items()))))

        waits = ephemeris_waits(dec, (start, first, last))

        got = [w for key, w, cno, tracked in waits if w is not None]
        never = [(key, cno, tracked) for key, w, cno, tracked in waits if w is None and tracked >= 60]

        if got or never:
            line = '  Ephemeris: {} satellites tracked without it'.format(len(waits))

            if got:
                line += '; {} got one after a median {} (longest {})'.format(
                    len(got), fmt_s(float(np.median(got))), fmt_s(max(got)))

            if never:
                line += ', {} tracked for over a minute never did (median C/N0 {:.0f} dB-Hz: too weak to decode the ' \
                        'navigation message)'.format(len(never), np.median([c for key, c, tr in never]))

            p(line + '.')

    missing = [name for name, key in (('NAV-SAT', 'sat'), ('NAV-SIG', 'sig'), ('MON-RF', 'rf'))
               if not len(dec[key]['t'])]
    missing += ['MON-SPAN'] if not dec['span'] else []

    if missing:
        p('Not in the stream: {}. On a PX4 node, GPS_SAT_INFO 3 adds NAV-SAT and NAV-SIG, GPS_UBX_SPECTRUM 1 adds '
          'MON-SPAN.'.format(', '.join(missing)))

    # signal strength
    sig = dec['sig']

    if len(sig['t']):
        top = strongest(sig)
        el = an['sig_elev']
        parts = []

        for band in BANDS:
            if band in top:
                high = (sig['band'] == band) & (sig['cno'] > 0) & (el >= 45)
                parts.append('{} {:.0f} / {}'.format(band, np.median(top[band][1]), '{:.0f}'.format(
                    np.median(sig['cno'][high])) if high.sum() >= 20 else '-'))

        p('C/N0 [dB-Hz], strongest 4 per band / all signals above 45 deg elevation, medians: {}. u-blox asks for {} '
          'dB-Hz on average for RTK.'.format('; '.join(parts), CNO_RTK))

        if an['ref_deficit']:
            p('  Against the reference above 20 deg elevation: {}. A deficit at every elevation is less signal '
              'reaching the receiver, from the antenna path (antenna, LNA, cable, connectors) or from what covers the '
              'antenna (radome, skin, a roof); one at low elevations only is the horizon.'.format(
                  ', '.join('{} {:+.1f} dB'.format(b, d) for b, d in an['ref_deficit'].items())))

    az_edges, grid, counts = an['sky']
    weak = [(grid[a, e], a, e) for a in range(grid.shape[0]) for e in range(grid.shape[1])
            if np.isfinite(grid[a, e]) and grid[a, e] <= -6]

    if weak:
        weak.sort()
        p('Weak directions (C/N0 at least 6 dB under the median at the same elevation): {}. An obstruction or the '
          'airframe shadows them.'.format(', '.join('azimuth {}-{} deg, elevation {}-{} deg {:.0f} dB'.format(
              az_edges[a], az_edges[a + 1], EL_EDGES_SKY[e], EL_EDGES_SKY[e + 1], g) for g, a, e in weak[:4])))

    elif len(dec['sat']['t']):
        p('Weak directions: none (no sky cell 6 dB under the median at its elevation).')

    # interference
    rf = dec['rf']
    names = block_names(dec)

    for b in sorted(set(int(v) for v in rf['block'])):
        m = rf['block'] == b
        states = Counter(JAMMING_STATE.get(int(v), int(v)) for v in rf['jam_state'][m])
        line = 'RF block {} ({}): CW jamming indicator median {:.0f}, max {:.0f}; AGC median {:.0f}%; noise median ' \
               '{:.0f}'.format(b, names.get(b, 'band unknown'), np.median(rf['cw'][m]), rf['cw'][m].max(),
                               np.median(rf['agc'][m]), np.median(rf['noise'][m]))

        if set(states) != {'unknown'}:
            line += '; jamming state {}'.format(
                ', '.join('{} {:.0f}%'.format(st_, 100 * c / m.sum()) for st_, c in states.most_common()))

        status = sorted(set(ANTENNA_STATUS.get(int(v), str(v)) for v in rf['ant_status'][m]))
        power = sorted(set(ANTENNA_POWER.get(int(v), str(v)) for v in rf['ant_power'][m]))

        if ref is not None:
            rm = ref['dec']['rf']['block'] == b

            if rm.any():
                line += ' (reference: CW {:.0f}, AGC {:.0f}%, noise {:.0f})'.format(
                    np.median(ref['dec']['rf']['cw'][rm]), np.median(ref['dec']['rf']['agc'][rm]),
                    np.median(ref['dec']['rf']['noise'][rm]))

        if status == ['DONTKNOW'] and power == ['DONTKNOW']:
            line += '; no antenna supervisor, so an open or shorted antenna doesn\'t show here'

        else:
            line += '; antenna {}, power {}'.format('/'.join(status), '/'.join(power))

        p(line + '.')

    if ref is not None and dec['span']:
        offsets, excess = spectrum_excess(dec, ref['dec'])
        line = 'Spectrum against the reference (mean, PGA removed): band {}'.format(', '.join(
            'block {} {:+.0f} dB'.format(b, d) for b, d in offsets.items()))

        if any(abs(d) >= 6 for d in offsets.values()):
            line += ' (a whole band apart is a different gain ahead of the receiver, or broadband noise)'

        if excess:
            line += '; lines 6 dB or more above that: {}. A line the reference lacks is an emitter near this ' \
                    'installation, or the antenna\'s own amplifier'.format(', '.join(
                        '{:.1f} MHz +{:.0f} dB (block {})'.format(f, d, b) for b, f, d in excess[:5]))

        else:
            line += '; no line stands 6 dB above that'

        p(line + '.')

    sec = dec['secsig']

    if len(sec['t']):
        jam = Counter(JAMMING_STATE.get(int(v), int(v)) for v in sec['jam_state'])
        spf = Counter(SPOOFING_STATE.get(int(v), int(v)) for v in sec['spoof_state'])
        line = 'SEC-SIG: jamming {}; spoofing {}'.format(
            ', '.join('{} {:.0f}%'.format(s, 100 * c / len(sec['t'])) for s, c in jam.most_common()),
            ', '.join('{} {:.0f}%'.format(s, 100 * c / len(sec['t'])) for s, c in spf.most_common()))
        jammed = {f: c for f, c in dec['jammed_freqs'].items() if c}

        if jammed:
            line += '; jammed frequencies: {}'.format(
                ', '.join('{:.2f} MHz ({} s)'.format(f, c) for f, c in sorted(jammed.items())))

        p(line + '.')

    # what the flight controller made of it
    fc = an['fc']
    never = an.get('fc_never')

    if never is not None:
        p('Flight controller ({}): never used this receiver; it used node {}.'.format(
            never['topic'], ', '.join(str(n) for n in never['never'])))

    elif fc is not None:
        line = 'Flight controller ({}): '.format(fc['topic'])

        if fc['share'] is not None and fc['share'] < 0.99:
            line += 'used this receiver for {:.0f}% of samples; '.format(100 * fc['share'])

        c, at_first = cleared_at(fc['t'], fc['passed'], hold)

        if c is not None and at_first:
            line += 'checks passing from the log start'

        elif c is not None:
            line += 'checks held {:.0f} s and passed {:.1f} min into the log'.format(hold / 1e6, (c - t0) / 60e6)

        else:
            line += 'checks never held {:.0f} s'.format(hold / 1e6)

        before = fc['t'] < (c if c is not None else np.inf)
        failing = Counter(n for names_, ok, b in zip(fc['failing'], fc['passed'], before) if b and not ok
                          for n in names_)

        if failing:
            line += ', failing {} of the samples before: {}'.format(
                'most' if c is None else 'these', ', '.join('{} {:.0f}%'.format(n, 100 * k / before.sum())
                                                            for n, k in failing.most_common()))

        if fc['fusing'] is not None and fc['fusing'][1].any():
            line += '; GNSS fusion from {:.1f} min'.format((fc['fusing'][0][fc['fusing'][1]][0] - t0) / 60e6)

        elif fc['fusing'] is not None:
            line += '; no GNSS fusion'

        p(line + '.')

    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('ulog')
    parser.add_argument('-o', '--output', default=None, help='output directory (default: <log>_ubx next to the log)')
    parser.add_argument('--node', type=int, default=None, help='node ID of the GNSS node (default: the first)')
    parser.add_argument('--channel', type=int, default=None,
                        help='receiver of the node, its tunnel channel (default: the first)')
    parser.add_argument('--reference', default=None,
                        help='log of a known-good installation to compare C/N0 against elevation with')
    parser.add_argument('--reference-node', type=int, default=None, help='node ID in the reference log')
    args = parser.parse_args()

    out = args.output or os.path.splitext(args.ulog)[0] + '_ubx'
    os.makedirs(out, exist_ok=True)
    ulog, tun, frames, stats, dec = load(args.ulog, args.node, args.channel)
    t0 = ulog.start_timestamp
    ts = tun['timestamps']

    with open(os.path.join(out, 'stream.ubx'), 'wb') as f:
        f.write(tun['stream'])

    ref = None

    if args.reference:
        rulog, rtun, rframes, rstats, rdec = load(args.reference, args.reference_node, None)
        rel, raz = signal_elevation(rdec)
        ref = {'dec': rdec, 'curve': elevation_curve(rdec, rel)}

    an = analyze(dec, ulog, tun, ref)
    counts = Counter((f[2], f[3]) for f in frames)
    duration = (ts[-1] - ts[0]) / 1e6
    lines = []
    p = lines.append

    p('log: {}'.format(args.ulog))
    p('node {}: {} bytes in {} transfers over {:.1f} s ({:.0f} B/s)'.format(
        tun['node'], len(tun['stream']), len(ts), duration, len(tun['stream']) / max(duration, 1e-9)))

    if args.reference:
        p('reference: {}'.format(args.reference))

    lim = an['limits']
    p('checks ({} parameters): {}, held {:.0f} s. Not modelled here: drift and speed at rest, spoofing, jamming, '
      'kinematic consistency'.format(lim['source'], ', '.join(c[0] for c in an['checks'].values()), lim['hold']))
    p('')
    p('findings')

    for line in findings(dec, an, tun, stats, frames, t0, ref):
        p('- ' + line)

    p('')
    p('integrity')
    p('  transfers lost before the flight controller: {}'.format(int(tun['transfers_lost'][1:].sum())))
    p('  messages lost after it (logger): {}'.format(tun['sequence_gaps']))

    if tun['silences']:
        p('  silences over {:.0f} s: {} (longest {:.1f} s), transfers lost during them are not counted'.format(
            TRANSFER_ID_TIMEOUT_US / 1e6, tun['silences'], tun['longest_silence']))
    p('  UBX frames: {} good, {} bad checksum, {} bytes between frames that are neither UBX nor RTCM3'.format(
        len(frames), stats['bad_checksum'], stats['skipped_bytes']))
    near = near_restart(stats['junk_times'], an['runs'], t0)

    if near.any():
        p('    {} of them within 30 s of a receiver restart: what the node read while the receiver reset'.format(
            int(near.sum())))

    if stats['rtcm_frames']:
        p('  RTCM3 frames: {} ({} bytes, CRC-24Q good)'.format(stats['rtcm_frames'], stats['rtcm_bytes']))
    p('  partial frames at the log edges: {} bytes before the first, {} after the last'.format(
        stats['leading_bytes'], stats['truncated_bytes']))

    pvt = dec['pvt']

    if len(pvt['t']):
        # epochs missing within each receiver run; a restart starts the receiver's time over
        missing = 0
        nominal = 0

        for start, first, last in an['runs']:
            m = (pvt['t'] >= first) & (pvt['t'] < last)
            step = np.diff(pvt['itow'][m].astype(np.int64))
            step = step[(step > 0) & (step < 60_000)]

            if len(step):
                nominal = int(np.median(step))
                missing += int(((step // nominal) - 1)[step > nominal].sum())

        p('  NAV-PVT epochs: {} at {} ms, {} missing'.format(len(pvt['t']), nominal, missing))

    for name, key in (('NAV-SAT', (0x01, 0x35)), ('NAV-SIG', (0x01, 0x43)), ('MON-SPAN', (0x0a, 0x31)),
                      ('MON-RF', (0x0a, 0x38))):
        p('  {}: {} ({:.2f} Hz)'.format(name, counts.get(key, 0), counts.get(key, 0) / max(duration, 1e-9)))

    p('')
    p('messages')

    for key, c in counts.most_common():
        p('  {:14s} {:6d}  {:7.2f} Hz'.format(UBX_NAMES.get(key, '0x{:02x} 0x{:02x}'.format(*key)), c,
                                              c / max(duration, 1e-9)))

    lag, itow = latency_vs_fix2(dec, fix2_arrivals(ulog, tun['node']))

    if lag is not None and len(lag):
        p('')
        p('NAV-PVT through the tunnel minus Fix2, same epoch [ms]: median {:.1f}, 95th percentile {:.1f}, '
          'max {:.1f} ({} epochs)'.format(np.median(lag), np.percentile(lag, 95), lag.max(), len(lag)))
        whole = (itow % 1000) == 0
        p('  epochs on the whole second (after the 1 Hz messages): median {:.1f}, max {:.1f}; others: median {:.1f},'
          ' max {:.1f}'.format(np.median(lag[whole]) if whole.any() else float('nan'),
                               lag[whole].max() if whole.any() else float('nan'),
                               np.median(lag[~whole]) if (~whole).any() else float('nan'),
                               lag[~whole].max() if (~whole).any() else float('nan')))

    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')

    print('\n'.join(lines))

    title = '{} - node {}'.format(os.path.basename(args.ulog), tun['node'])
    t_end = max(ulog.last_timestamp, int(ts[-1]))
    fig_overview(dec, an, t0, t_end, os.path.join(out, 'overview.png'), title)
    fig_acquisition(dec, an, t0, t_end, os.path.join(out, 'acquisition.png'), title + ' - acquisition')
    fig_signals(dec, an, t0, os.path.join(out, 'signals.png'), title + ' - signals')
    fig_antenna(dec, an, os.path.join(out, 'antenna.png'), title + ' - antenna', ref['curve'] if ref else None)
    fig_spectrum(dec, t0, os.path.join(out, 'spectrum.png'), title + ' - MON-SPAN', ref['dec'] if ref else None)
    fig_stream(tun, dec, ulog, t0, os.path.join(out, 'stream.png'), title + ' - tunnel')
    print('\nwritten to {}'.format(out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
