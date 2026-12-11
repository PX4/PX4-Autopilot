#!/usr/bin/env python3
"""
Report on a u-blox receiver's raw output logged through the DroneCAN tunnel (dronecan_tunnel_rx in a PX4 ULog).

Checks the stream (transfer and logger losses, UBX checksums, epoch continuity), then plots what the receiver saw:
RF spectrum per band (MON-SPAN), jamming, AGC and noise (MON-RF), C/N0 per band (NAV-SIG) and per satellite (NAV-SAT),
and the tunnel's own rate and latency against the Fix2 the flight controller used.

    python3 Tools/gnss/ubx_analyzer.py log.ulg [-o outdir] [--node 52]

Writes summary.txt, the raw .ubx stream (opens in u-center) and PNG figures to outdir (default: <log>_ubx).
Needs pyulog, numpy and matplotlib.
"""

import argparse
import datetime
import os
import struct
import sys
from collections import Counter, defaultdict

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dronecan_tunnel_extract import TRANSFER_ID_TIMEOUT_US, read_streams  # noqa: E402

PROTOCOL_GPS_GENERIC = 2

# A DroneCAN GNSS receiver's device ID: bus type UAVCAN in bits 0-2, the node ID in bits 8-15
DEVICE_BUS_TYPE_UAVCAN = 3

# categorical slots in fixed order, and a one-hue sequential ramp (light -> dark)
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT = '#191919'
TEXT_2 = '#666666'
GRID = '#e5e5e5'
SEQ = LinearSegmentedColormap.from_list('seq_blue', ['#f4f9ff', '#cce3fd', '#84b9f3', '#338ced', '#1b64be',
                                                     '#0e3d7e'])

GNSS_NAMES = {0: 'GPS', 1: 'SBAS', 2: 'Galileo', 3: 'BeiDou', 4: 'IMES', 5: 'QZSS', 6: 'GLONASS', 7: 'NavIC'}
GNSS_LETTER = {0: 'G', 1: 'S', 2: 'E', 3: 'C', 4: 'I', 5: 'J', 6: 'R', 7: 'I'}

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
    (0x05, 0x01): 'ACK-ACK', (0x05, 0x00): 'ACK-NAK', (0x01, 0x16): 'NAV-DAHEADING',
}


# ----------------------------------------------------------------------------------------------------------------------
# ULog
# ----------------------------------------------------------------------------------------------------------------------

def read_tunnel(ulog_file, node=None, channel=None):
    """The GNSS stream of one node and channel (the first of each, by default) and the ULog it came from."""
    ulog, streams = read_streams(ulog_file, ['sensor_gnss', 'vehicle_gnss'])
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


def fix2_arrivals(ulog, node):
    """The node's Fix2 arrival time and receiver UTC per logged sample, from whichever sensor_gnss instance or
    vehicle_gnss (while it selects the node) logs it at the higher rate.

    A 1 Hz log of an 8 Hz receiver can lock onto the epochs that also carry the 1 Hz messages, whose Fix2 arrives
    later than the rest, so a decimated topic can misplace the receiver clock by tens of milliseconds.
    """
    candidates = []

    for d in ulog.data_list:
        if d.name == 'sensor_gnss':
            device_id, utc = d.data['device_id'], d.data['time_utc_usec']

        elif d.name == 'vehicle_gnss' and 'receiver.device_id' in d.data:
            device_id, utc = d.data['receiver.device_id'], d.data['receiver.time_utc_usec']

        else:
            continue

        rows = from_node(device_id, node)

        if rows.any():
            candidates.append({'timestamp': d.data['timestamp'][rows], 'time_utc_usec': utc[rows]})

    return max(candidates, key=lambda c: len(c['timestamp'])) if candidates else None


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

            else:
                skipped_leading += 2

            i = j + 2

    return frames, {'bad_checksum': bad_checksum, 'skipped_bytes': skipped, 'leading_bytes': skipped_leading,
                    'truncated_bytes': truncated, 'rtcm_frames': rtcm_frames, 'rtcm_bytes': rtcm_bytes}


def decode(frames, arrival):
    out = defaultdict(list)

    for start, end, cls, mid, p in frames:
        t = arrival(end)

        if (cls, mid) == (0x01, 0x07) and len(p) >= 92:
            itow, year, month, day, hour, minute, sec, valid, tacc, nano, fix, flags, flags2, numsv = \
                struct.unpack_from('<IHBBBBBBIiBBBB', p, 0)
            lon, lat, height, hmsl, hacc, vacc = struct.unpack_from('<iiiiII', p, 24)
            utc = None

            if (valid & 0x03) == 0x03:
                try:
                    utc = (datetime.datetime(year, month, day, hour, minute, sec,
                                             tzinfo=datetime.timezone.utc).timestamp() * 1e6 + nano / 1e3)
                except ValueError:
                    pass

            out['pvt'].append((t, itow, fix, numsv, hacc / 1e3, vacc / 1e3, utc, lat * 1e-7, lon * 1e-7))

        elif (cls, mid) == (0x01, 0x35) and len(p) >= 8:
            itow, version, num = struct.unpack_from('<IBB', p, 0)

            for k in range(num):
                o = 8 + 12 * k

                if o + 12 > len(p):
                    break

                gnss, sv, cno, elev, azim, prres, flags = struct.unpack_from('<BBBbhhI', p, o)
                out['sat'].append((t, itow, gnss, sv, cno, elev, azim, (flags >> 3) & 1, flags & 7))

        elif (cls, mid) == (0x01, 0x43) and len(p) >= 8:
            itow, version, num = struct.unpack_from('<IBB', p, 0)

            for k in range(num):
                o = 8 + 16 * k

                if o + 16 > len(p):
                    break

                gnss, sv, sig, freq, prres, cno, quality, corr, iono, sigflags = struct.unpack_from('<BBBBhBBBBH', p, o)
                out['sig'].append((t, itow, gnss, sv, sig, cno, quality, (sigflags >> 3) & 1))

        elif (cls, mid) == (0x0a, 0x31) and len(p) >= 4:
            num = p[1]

            for k in range(num):
                o = 4 + 272 * k

                if o + 272 > len(p):
                    break

                spectrum = np.frombuffer(p[o:o + 256], dtype=np.uint8) * 0.25
                span, res, center, pga = struct.unpack_from('<IIIB', p, o + 256)
                out['span'].append((t, k, spectrum, span, res, center, pga))

        elif (cls, mid) == (0x0a, 0x38) and len(p) >= 4:
            num = p[1]

            for k in range(num):
                o = 4 + 24 * k

                if o + 24 > len(p):
                    break

                block, flags, ant_status, ant_power = struct.unpack_from('<BBBB', p, o)
                noise, agc, cw = struct.unpack_from('<HHB', p, o + 12)
                out['rf'].append((t, block, flags & 3, ant_status, ant_power, noise, agc / 8191 * 100, cw))

        elif (cls, mid) == (0x27, 0x09) and len(p) >= 2:
            out['secsig'].append((t, (p[1] >> 1) & 3, (p[1] >> 4) & 7))

    return out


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


def label_end(ax, x, y, text, color):
    ax.annotate(text, (x, y), xytext=(4, 0), textcoords='offset points', va='center', fontsize=8, color=TEXT)
    ax.plot([x], [y], 'o', color=color, markersize=4)


def band_cno(sig, t0):
    """Median C/N0 of the tracked signals per band and epoch."""
    per = defaultdict(lambda: defaultdict(list))

    for t, itow, gnss, sv, s, cno, quality, used in sig:
        band = SIGNAL_BAND.get((gnss, s))

        if band and cno > 0:
            per[band][t].append(cno)

    result = {}

    for band in BANDS:
        if band in per:
            ts = sorted(per[band])
            result[band] = (np.array([(t - t0) / 60e6 for t in ts]), np.array([np.median(per[band][t]) for t in ts]),
                            np.array([len(per[band][t]) for t in ts]))

    return result


def fig_overview(dec, t0, path, title):
    pvt = np.array([r[:6] for r in dec['pvt']], dtype=float) if dec['pvt'] else np.zeros((0, 6))
    rf = dec['rf']
    bands = band_cno(dec['sig'], t0)

    fig, axes = plt.subplots(6, 1, figsize=(11, 14), sharex=True)
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')
    tm = (pvt[:, 0] - t0) / 60e6 if len(pvt) else []

    ax = axes[0]
    style(ax, 'satellites used')
    ax.plot(tm, pvt[:, 3], color=SERIES[0], linewidth=1.5)

    ax = axes[1]
    style(ax, 'horizontal accuracy [m]')
    ax.plot(tm, pvt[:, 4], color=SERIES[0], linewidth=1.5)

    ax = axes[2]
    style(ax, 'median C/N0, 10 s [dB-Hz]')

    for i, band in enumerate(BANDS):
        if band in bands:
            x, y, _ = bands[band]
            # rolling median over 10 epochs: a band's median over a handful of signals jumps from epoch to epoch
            k = min(10, len(y))
            y = np.array([np.median(y[max(0, j - k + 1):j + 1]) for j in range(len(y))])
            ax.plot(x, y, color=SERIES[i], linewidth=1.5, label=band)
            label_end(ax, x[-1], y[-1], band, SERIES[i])

    if bands:
        ax.legend(loc='lower left', fontsize=8, frameon=False, ncol=len(bands))

    else:
        ax.text(0.5, 0.5, 'no NAV-SIG in the stream (needs GPS_SAT_INFO 2 or 3)', transform=ax.transAxes, ha='center',
                fontsize=9, color=TEXT_2)

    blocks = sorted(set(r[1] for r in rf))

    for ax, col, ylabel in ((axes[3], 7, 'CW jamming indicator'), (axes[4], 6, 'AGC [% of max gain]'),
                            (axes[5], 5, 'noise per ms')):
        style(ax, ylabel)

        for b in blocks:
            rows = np.array([(r[0], r[col]) for r in rf if r[1] == b], dtype=float)
            x = (rows[:, 0] - t0) / 60e6
            ax.plot(x, rows[:, 1], color=SERIES[b], linewidth=1.5, label='RF block {}'.format(b))
            label_end(ax, x[-1], rows[-1, 1], 'block {}'.format(b), SERIES[b])

        if blocks:
            ax.legend(loc='upper left', fontsize=8, frameon=False, ncol=len(blocks))

    axes[-1].set_xlabel('time [min]', color=TEXT, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def fig_spectrum(dec, t0, path, title):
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
            ax.set_xlabel('time [min]', color=TEXT, fontsize=9)

        ax = axes[row][1]
        style(ax, 'dB, PGA removed')
        ax.plot(f, spec.mean(axis=0), color=SERIES[0], linewidth=1.5, label='mean')
        ax.plot(f, spec.max(axis=0), color=SERIES[1], linewidth=1.0, label='max hold')
        ax.legend(loc='lower center', fontsize=8, frameon=False, ncol=2)
        lo, hi = f[0], f[-1]

        for name, mhz in CARRIERS.items():
            if lo < mhz < hi:
                ax.axvline(mhz, color=TEXT_2, linewidth=0.6, linestyle=':')
                ax.text(mhz, ax.get_ylim()[1], name, rotation=90, fontsize=7, color=TEXT_2, va='top', ha='right')

        if row == len(blocks) - 1:
            ax.set_xlabel('frequency [MHz]', color=TEXT, fontsize=9)

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return True


def fig_satellites(dec, t0, path, title):
    sat = dec['sat']
    sig = dec['sig']

    if not sat:
        return False

    # elevation per satellite and epoch from NAV-SAT, joined onto NAV-SIG by satellite and nearest earlier epoch
    elev = {}

    for t, itow, gnss, sv, cno, el, az, used, q in sat:
        elev[(itow, gnss, sv)] = el

    sat_itows = np.array(sorted(set(r[1] for r in sat)))
    per_band = defaultdict(list)

    for t, itow, gnss, sv, s, cno, quality, used in sig:
        band = SIGNAL_BAND.get((gnss, s))

        if band is None or cno == 0:
            continue

        k = np.searchsorted(sat_itows, itow, side='right') - 1

        if k >= 0 and (sat_itows[k], gnss, sv) in elev:
            per_band[band].append((elev[(sat_itows[k], gnss, sv)], cno))

    present = [b for b in BANDS if b in per_band]
    fig = plt.figure(figsize=(14, 9))
    fig.suptitle(title, color=TEXT, fontsize=11, x=0.01, ha='left')

    # C/N0 against elevation, one panel per band: a weak antenna path lowers every elevation, an obstruction only some
    for i, band in enumerate(present):
        ax = fig.add_subplot(2, max(len(present), 3), i + 1)
        style(ax, 'C/N0 [dB-Hz]' if i == 0 else None)
        a = np.array(per_band[band], dtype=float)
        ax.scatter(a[:, 0], a[:, 1], s=4, color=SERIES[BANDS.index(band)], alpha=0.25, linewidths=0)
        edges = np.arange(0, 95, 10)
        centers, medians = [], []

        for lo, hi in zip(edges[:-1], edges[1:]):
            m = (a[:, 0] >= lo) & (a[:, 0] < hi)

            if m.sum() >= 5:
                centers.append((lo + hi) / 2)
                medians.append(np.median(a[m, 1]))

        ax.plot(centers, medians, color=TEXT, linewidth=2)
        ax.set_title('{} ({} signals)'.format(band, len(a)), fontsize=9, color=TEXT, loc='left')
        ax.set_xlabel('elevation [deg]', color=TEXT, fontsize=9)
        ax.set_xlim(0, 90)
        ax.set_ylim(10, 55)

    # satellites tracked and used per constellation over time
    ax = fig.add_subplot(2, 2, 3)
    style(ax, 'satellites')
    by_epoch = defaultdict(Counter)
    used_epoch = defaultdict(Counter)

    for t, itow, gnss, sv, cno, el, az, used, q in sat:
        if cno > 0:
            by_epoch[t][gnss] += 1

        if used:
            used_epoch[t][gnss] += 1

    ts = sorted(by_epoch)
    x = np.array([(t - t0) / 60e6 for t in ts])
    gnss_ids = sorted(set(g for c in by_epoch.values() for g in c))

    for i, g in enumerate(gnss_ids):
        y = np.array([used_epoch[t][g] for t in ts])
        ax.plot(x, y, color=SERIES[i], linewidth=1.5, label=GNSS_NAMES.get(g, str(g)))

    ax.plot(x, [sum(by_epoch[t].values()) for t in ts], color=TEXT_2, linewidth=1, linestyle='--',
            label='tracked, all')
    ax.legend(loc='upper left', fontsize=7, frameon=False, ncol=3)
    ax.set_xlabel('time [min]', color=TEXT, fontsize=9)
    ax.set_title('used in the solution', fontsize=9, color=TEXT, loc='left')

    # sky plot, colored by C/N0
    ax = fig.add_subplot(2, 2, 4, projection='polar')
    ax.set_theta_zero_location('N')
    ax.set_theta_direction(-1)
    a = np.array([(az, el, cno) for t, itow, gnss, sv, cno, el, az, used, q in sat if cno > 0 and el >= 0],
                 dtype=float)

    if len(a):
        sc = ax.scatter(np.radians(a[:, 0]), 90 - a[:, 1], c=a[:, 2], cmap=SEQ, s=6, vmin=15, vmax=50, linewidths=0)
        cb = fig.colorbar(sc, ax=ax, pad=0.08, shrink=0.8)
        cb.set_label('C/N0 [dB-Hz]', color=TEXT_2, fontsize=8)

    ax.set_ylim(0, 90)
    ax.set_yticks([0, 30, 60, 90])
    ax.set_yticklabels(['90', '60', '30', '0'], fontsize=7, color=TEXT_2)
    ax.tick_params(labelsize=7, colors=TEXT_2)
    ax.set_title('sky (NAV-SAT, strongest signal per satellite)', fontsize=9, color=TEXT, loc='left')

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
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

    ax.set_xlabel('time [min]', color=TEXT, fontsize=9)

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

    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def latency_vs_fix2(dec, gnss):
    """Per epoch: NAV-PVT arrival through the tunnel minus the typical Fix2 arrival for that epoch [ms].

    The logged Fix2 arrivals map receiver UTC onto the flight controller clock: the median of Fix2 arrival minus
    epoch time. Returns (lag, itow) for every NAV-PVT with valid time.
    """
    if gnss is None or not dec['pvt'] or 'time_utc_usec' not in gnss:
        return None, None

    valid = gnss['time_utc_usec'] > 0

    if not valid.any():
        return None, None

    offset = np.median(gnss['timestamp'][valid].astype(np.int64) - gnss['time_utc_usec'][valid].astype(np.int64))
    rows = [(t - (utc + offset), itow) for t, itow, fix, numsv, hacc, vacc, utc, lat, lon in dec['pvt']
            if utc is not None]

    if not rows:
        return None, None

    a = np.array(rows, dtype=float)
    return a[:, 0] / 1e3, a[:, 1].astype(np.int64)


# ----------------------------------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('ulog')
    parser.add_argument('-o', '--output', default=None, help='output directory (default: <log>_ubx next to the log)')
    parser.add_argument('--node', type=int, default=None, help='node ID of the GNSS node (default: the first)')
    parser.add_argument('--channel', type=int, default=None,
                        help='receiver of the node, its tunnel channel (default: the first)')
    args = parser.parse_args()

    out = args.output or os.path.splitext(args.ulog)[0] + '_ubx'
    os.makedirs(out, exist_ok=True)
    ulog, tun = read_tunnel(args.ulog, args.node, args.channel)
    t0 = ulog.start_timestamp

    with open(os.path.join(out, 'stream.ubx'), 'wb') as f:
        f.write(tun['stream'])

    frames, stats = parse_ubx(tun['stream'])
    ends = tun['end_offsets']
    ts = tun['timestamps']

    def arrival(end):
        return int(ts[min(np.searchsorted(ends, end), len(ts) - 1)])

    dec = decode(frames, arrival)
    counts = Counter((f[2], f[3]) for f in frames)
    duration = (ts[-1] - ts[0]) / 1e6
    lines = []
    p = lines.append

    p('log: {}'.format(os.path.basename(args.ulog)))
    p('node {}: {} bytes in {} transfers over {:.1f} s ({:.0f} B/s)'.format(
        tun['node'], len(tun['stream']), len(ts), duration, len(tun['stream']) / max(duration, 1e-9)))
    p('')
    p('integrity')
    p('  transfers lost before the flight controller: {}'.format(int(tun['transfers_lost'][1:].sum())))
    p('  messages lost after it (logger): {}'.format(tun['sequence_gaps']))

    if tun['silences']:
        p('  silences over {:.0f} s: {} (longest {:.1f} s), transfers lost during them are not counted'.format(
            TRANSFER_ID_TIMEOUT_US / 1e6, tun['silences'], tun['longest_silence']))
    p('  UBX frames: {} good, {} bad checksum, {} bytes between frames that are neither UBX nor RTCM3'.format(
        len(frames), stats['bad_checksum'], stats['skipped_bytes']))

    if stats['rtcm_frames']:
        p('  RTCM3 frames: {} ({} bytes, CRC-24Q good)'.format(stats['rtcm_frames'], stats['rtcm_bytes']))
    p('  partial frames at the log edges: {} bytes before the first, {} after the last'.format(
        stats['leading_bytes'], stats['truncated_bytes']))

    if dec['pvt']:
        itow = np.array([r[1] for r in dec['pvt']], dtype=np.int64)
        step = np.diff(itow)
        nominal = int(np.median(step)) if len(step) else 0
        missing = int(((step // max(nominal, 1)) - 1)[step > nominal].sum()) if nominal else 0
        p('  NAV-PVT epochs: {} at {} ms, {} missing'.format(len(itow), nominal, missing))

    for name, key in (('NAV-SAT', (0x01, 0x35)), ('NAV-SIG', (0x01, 0x43)), ('MON-SPAN', (0x0a, 0x31)),
                      ('MON-RF', (0x0a, 0x38))):
        p('  {}: {} ({:.2f} Hz)'.format(name, counts.get(key, 0), counts.get(key, 0) / max(duration, 1e-9)))

    p('')
    p('messages')

    for key, c in counts.most_common():
        p('  {:14s} {:6d}  {:7.2f} Hz'.format(UBX_NAMES.get(key, '0x{:02x} 0x{:02x}'.format(*key)), c,
                                               c / max(duration, 1e-9)))

    if dec['sig']:
        p('')
        p('C/N0 per band (NAV-SIG, tracked signals) [dB-Hz]: median, mean of the strongest 4, signals per epoch')
        bands = band_cno(dec['sig'], t0)
        top = defaultdict(list)
        per_epoch = defaultdict(lambda: defaultdict(list))

        for t, itow, gnss, sv, s, cno, quality, used in dec['sig']:
            band = SIGNAL_BAND.get((gnss, s))

            if band and cno > 0:
                per_epoch[band][t].append(cno)

        for band, epochs in per_epoch.items():
            for cnos in epochs.values():
                top[band].append(np.mean(sorted(cnos)[-4:]))

        for band in BANDS:
            if band in bands:
                x, y, n = bands[band]
                p('  {:8s} {:5.1f}  {:5.1f}  {:5.1f}'.format(band, np.median(y), np.median(top[band]), np.median(n)))

    if dec['rf']:
        p('')
        p('RF blocks (MON-RF): CW jamming indicator, AGC %, noise per ms, antenna status (median, max)')

        for b in sorted(set(r[1] for r in dec['rf'])):
            a = np.array([r for r in dec['rf'] if r[1] == b], dtype=float)
            p('  block {}: jam {:.0f} / {:.0f}, AGC {:.1f} / {:.1f}, noise {:.0f} / {:.0f}, antenna status {}'.format(
                b, np.median(a[:, 7]), a[:, 7].max(), np.median(a[:, 6]), a[:, 6].max(), np.median(a[:, 5]),
                a[:, 5].max(), sorted(set(int(v) for v in a[:, 3]))))

    if dec['secsig']:
        a = np.array(dec['secsig'])
        p('')
        p('SEC-SIG: jamming state {}, spoofing state {}'.format(dict(Counter(a[:, 1].tolist())),
                                                               dict(Counter(a[:, 2].tolist()))))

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
    fig_overview(dec, t0, os.path.join(out, 'overview.png'), title)
    fig_spectrum(dec, t0, os.path.join(out, 'spectrum.png'), title + ' - MON-SPAN')
    fig_satellites(dec, t0, os.path.join(out, 'satellites.png'), title + ' - satellites')
    fig_stream(tun, dec, ulog, t0, os.path.join(out, 'stream.png'), title + ' - tunnel')
    print('\nwritten to {}'.format(out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
