#!/usr/bin/env python3
"""
Estimate the GNSS measurement delay (SENS_GNSSx_DELAY) from a ULog.

Method: the IMU acceleration (rotated to NED, gravity removed) is integrated to
velocity and sampled at the GNSS timestamps shifted back by a candidate delay.
Both this and the GNSS velocity are high-passed with the same moving average,
which removes integration drift, accelerometer bias and slow tilt errors. The
delay with the smallest residual between the two is the estimate.

The delay is measured relative to the time the driver published the fix, which
is what SENS_GNSSx_DELAY is subtracted from. It includes the receiver's internal
filtering lag, so it depends on receiver settings like GPS_UBX_DYNMODEL. If the
driver or PPS capture provides the sample time, the configured delay is not used
and the remaining error of that timestamp is estimated instead.

Requirements:
- GNSS logged at full rate: SDLOG_PROFILE bit 1 (estimator replay) or bit 11
  (high rate sensors).
- A flight with clear horizontal accelerations (stops, direction changes).
  Hover alone gives a flat cost curve and an unreliable result.

Usage: estimate_gps_delay.py log.ulg [--instance 0] [--plot]
"""

import argparse
import sys

import numpy as np
from pyulog import ULog

G = 9.80665
MIN_RATE_HZ = 3

# (topic, publication timestamp field, field prefix, velocity fields), newest naming first
GNSS_SOURCES = [
    ('sensor_gnss', 'timestamp', '', ('vel_north', 'vel_east', 'vel_down')),
    ('sensor_gps', 'timestamp', '', ('vel_n_m_s', 'vel_e_m_s', 'vel_d_m_s')),
    ('vehicle_gnss', 'receiver.timestamp', 'receiver.', ('vel_north', 'vel_east', 'vel_down')),
    ('vehicle_gps_position', 'timestamp', '', ('vel_n_m_s', 'vel_e_m_s', 'vel_d_m_s')),
]


def get(ulog, name, instance=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == instance:
            return d.data
    return None


def rate_hz(t):
    return 1e6 / np.median(np.diff(t)) if len(t) > 1 else 0.


def load_gnss(ulog, instance):
    """Returns the first GNSS topic logged at full rate, or exits explaining how to log one."""
    found = []

    for topic, ts_field, prefix, vel_fields in GNSS_SOURCES:
        is_selected_output = topic.startswith('vehicle_')
        d = get(ulog, topic, 0 if is_selected_output else instance)

        if d is None:
            continue

        rate = rate_hz(d[ts_field])
        found.append(f'{topic} at {rate:.1f} Hz')

        if rate < MIN_RATE_HZ:
            continue

        ok = (d[prefix + 'vel_ned_valid'] == 1) & (d[prefix + 'fix_type'] >= 3)
        t_pub = d[ts_field][ok].astype(np.int64)
        t_sample = d['timestamp_sample'][ok].astype(np.int64) if 'timestamp_sample' in d else None
        vel = np.stack([d[prefix + f][ok] for f in vel_fields], axis=1)
        return topic, rate, t_pub, t_sample, vel

    sys.exit('No GNSS topic logged at full rate (found: ' + (', '.join(found) or 'none') + ').\n'
             'Set SDLOG_PROFILE bit 1 (estimator replay) or bit 11 (high rate sensors), reboot and fly again.')


def quat_to_dcm(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]).transpose(2, 0, 1)


def in_air_mask(ulog, t):
    land = get(ulog, 'vehicle_land_detected')

    if land is None:
        return np.ones_like(t, dtype=bool)

    idx = np.clip(np.searchsorted(land['timestamp'], t, side='right') - 1, 0, None)
    return land['landed'][idx] == 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('ulog')
    p.add_argument('--instance', type=int, default=0, help='sensor_gnss instance (default 0)')
    p.add_argument('--max-delay', type=float, default=400, help='search range upper bound [ms]')
    p.add_argument('--window', type=float, default=2.0, help='high-pass moving-average window [s] (default 2)')
    p.add_argument('--plot', action='store_true', help='plot the cost curve (needs matplotlib)')
    a = p.parse_args()

    ulog = ULog(a.ulog, [s[0] for s in GNSS_SOURCES] + ['sensor_combined', 'vehicle_attitude', 'vehicle_land_detected'])

    topic, rate, t_pub, t_sample, v_gnss = load_gnss(ulog, a.instance)
    imu = get(ulog, 'sensor_combined')
    att = get(ulog, 'vehicle_attitude')

    if imu is None or att is None:
        sys.exit('log needs sensor_combined and vehicle_attitude')

    # Reference time to measure the delay against: the publication time, unless the driver (or PPS)
    # corrected timestamp_sample itself. A constant offset is the configured SENS_GNSSx_DELAY.
    has_sample = (t_sample > 0) & (t_sample < t_pub) if t_sample is not None else np.zeros_like(t_pub, dtype=bool)
    offset = (t_pub - t_sample)[has_sample] if has_sample.any() else np.zeros(1)
    driver_corrected = has_sample.mean() > 0.5 and np.std(offset) > 2e3
    t_ref = np.where(has_sample, t_sample, t_pub) if driver_corrected else t_pub
    min_delay = -100 if driver_corrected else 0

    # IMU acceleration in NED, integrated to a velocity-like signal
    t_imu = (imu['timestamp'] + imu['accelerometer_timestamp_relative']).astype(np.int64)
    f_body = np.stack([imu[f'accelerometer_m_s2[{i}]'] for i in range(3)], axis=1)
    t_att = att['timestamp_sample'] if 'timestamp_sample' in att else att['timestamp']
    q = np.stack([np.interp(t_imu, t_att, att[f'q[{i}]']) for i in range(4)], axis=0)
    q /= np.linalg.norm(q, axis=0)
    a_ned = np.einsum('nij,nj->ni', quat_to_dcm(q), f_body)
    a_ned[:, 2] += G
    ts = t_imu * 1e-6
    v_imu = np.vstack([np.zeros(3), np.cumsum(0.5 * (a_ned[1:] + a_ned[:-1]) * np.diff(ts)[:, None], axis=0)])

    # In-air segments without gaps. Both velocities get the same centred moving-average
    # high-pass in the GNSS sample domain, which removes integration drift, accelerometer
    # bias and slow tilt errors locally while keeping the manoeuvres.
    w = max(1, int(round(a.window * rate / 2)))  # half window in samples
    max_d_us = int(a.max_delay * 1e3)
    good = in_air_mask(ulog, t_ref) & (t_ref - max_d_us > t_imu[0]) & (t_ref - int(min_delay * 1e3) < t_imu[-1])
    brk = np.flatnonzero(~good[1:] | ~good[:-1] | (np.diff(t_ref) > 3e6 / rate)) + 1
    segments = [s for s in np.split(np.arange(len(t_ref)), brk) if good[s[0]] and len(s) > 2 * w + 1]

    if not segments:
        sys.exit('no in-air segment long enough, need a flight')

    def highpass(x):  # x: (n, 3) one segment, returns centre samples only
        c = np.vstack([np.zeros(3), np.cumsum(x, axis=0)])
        mean = (c[2 * w + 1:] - c[:-2 * w - 1]) / (2 * w + 1)
        return x[w:-w] - mean

    def interp_v(t):
        return np.stack([np.interp(t * 1e-6, ts, v_imu[:, i]) for i in range(3)], axis=1)

    hp_gnss = np.vstack([highpass(v_gnss[s]) for s in segments])

    delays = np.arange(min_delay, a.max_delay + 1, 2.0)
    sq_res = np.empty((len(delays), len(hp_gnss), 3))

    for k, d in enumerate(delays):
        hp_imu = np.vstack([highpass(interp_v(t_ref[s] - int(d * 1e3))) for s in segments])
        sq_res[k] = (hp_gnss - hp_imu) ** 2

    cost = np.sqrt(sq_res.mean(1))

    def best(c):
        i = int(np.argmin(c))

        if 0 < i < len(c) - 1:  # parabolic refinement
            den = c[i - 1] - 2 * c[i] + c[i + 1]

            if den > 0:
                return delays[i] + 0.5 * (c[i - 1] - c[i + 1]) / den * (delays[1] - delays[0])

        return delays[i]

    horiz = np.sqrt((cost[:, 0] ** 2 + cost[:, 1] ** 2) / 2)
    d_h = best(horiz)
    # spread of the estimate across chunks of the flight as a confidence measure
    chunks = [best(np.sqrt(c[:, :, :2].mean((1, 2)))) for c in np.array_split(sq_res, 5, axis=1)]
    excitation = hp_gnss[:, :2].std()
    contrast = (horiz[np.argmin(np.abs(delays))] - horiz.min()) / horiz.min()
    params = {k: v for k, v in ulog.initial_parameters.items()
              if ('GPS' in k or 'GNSS' in k) and ('DELAY' in k or 'DYNMODEL' in k)}
    n_used = sum(len(s) - 2 * w for s in segments)

    print(f'{topic}: used {n_used / rate:.0f} s of in-air data at {rate:.0f} Hz in {len(segments)} segment(s)')
    print(f'horizontal velocity excitation (high-passed std): {excitation:.2f} m/s  (more manoeuvring = sharper estimate)')

    for k, v in sorted(params.items()):
        print(f'{k} = {v}')

    if not driver_corrected and np.median(offset) > 0:
        print(f'delay applied in log: {np.median(offset) / 1e3:.0f} ms')

    print()
    axes = f'N: {best(cost[:, 0]):.0f} ms  E: {best(cost[:, 1]):.0f} ms  D: {best(cost[:, 2]):.0f} ms'
    chunk_line = f'per flight chunk: {", ".join(f"{c:.0f}" for c in chunks)} ms  (spread {np.ptp(chunks):.0f} ms, large = low confidence)'

    if driver_corrected:
        print(f'remaining timestamp error {axes}')
        print(f'remaining timestamp error (horizontal): {d_h:.0f} ms  (close to 0 = timestamp_sample is correct)')
        print(chunk_line)
        print()
        print(f'timestamp_sample is corrected by the driver or PPS, {np.median(offset) / 1e3:.0f} ms before publication '
              f'(5-95 %: {np.percentile(offset, 5) / 1e3:.0f}-{np.percentile(offset, 95) / 1e3:.0f} ms).')
        print('SENS_GNSSx_DELAY is only a fallback for when that correction is unavailable, keep it at the default.')

    else:
        print(f'estimate {axes}')
        print(f'estimate horizontal (use this): {d_h:.0f} ms')
        print(chunk_line)
        print(f'cost improvement vs zero delay: {100 * contrast:.0f} %')

    if a.plot:
        import matplotlib.pyplot as plt
        plt.plot(delays, cost[:, 0], label='N')
        plt.plot(delays, cost[:, 1], label='E')
        plt.plot(delays, cost[:, 2], label='D')
        plt.plot(delays, horiz, 'k', lw=2, label='horizontal')
        plt.axvline(d_h, color='k', ls='--')
        plt.xlabel('delay [ms]')
        plt.ylabel('RMS high-passed velocity residual [m/s]')
        plt.legend()
        plt.grid()
        plt.show()


if __name__ == '__main__':
    main()
