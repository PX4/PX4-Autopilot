#!/usr/bin/env python3
"""Plot the CSV logs written by the TECS closed-loop unit tests.

Run all test cases and plot them into build/px4_sitl_test/tecs_closed_loop/png:

    make px4_sitl_test tecs_closed_loop_plots

The tests in TECSControlClosedLoopTest.cpp write one CSV per test when
TECS_TEST_LOG_DIR is set, which also works through make tests:

    TECS_TEST_LOG_DIR=/tmp/tecs make tests TESTFILTER=TECSControlClosedLoop
    python3 src/lib/tecs/plot_closed_loop.py /tmp/tecs            # interactive
    python3 src/lib/tecs/plot_closed_loop.py /tmp/tecs -o /tmp/tecs/png

Each CSV becomes one figure with eight panels on a shared time axis:
altitude, airspeed, pitch, throttle, total energy rate, energy balance rate,
altitude rate and airspeed rate. The measured rates are finite differences of
the logged states. A test that loops over cases (speed weights, time
constants) tags its rows with the optional `case` column; its cases are drawn
over each other, one colour per case. A test whose cases are all energy error
labels (SKE, SPE, STE, SEB, each optionally negated) is drawn as a phase
portrait of the energy errors instead: one trajectory per case in the
(SKE error, SPE error) plane, errors being setpoint - state.
Only numpy and matplotlib are required.
"""

import argparse
import csv
import sys
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

# Colours by role (fixed assignment, never cycled).
C_MEAS = "#2a78d6"    # measured / estimated state
C_SP = "#eb6834"      # setpoint / reference
C_INTEG = "#6250d6"   # integrator contribution
C_GRID = "#d8d7d2"

# One colour per case, assigned in this fixed order (categorical slots 1-8)
C_CASES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#8a5cf5", "#d03b3b"]
C_TEXT = "#52514e"

G = 9.80665  # [m/s^2]

# Phase portrait trajectory colour by case label; a negated case ("-SKE") shares its colour.
PHASE_COLOURS = {"SKE": "#1f77b4", "SPE": "#ff7f0e", "STE": "#2ca02c", "SEB": "#d62728"}
PHASE_COLOURS.update({"-" + label: c for label, c in list(PHASE_COLOURS.items())})

REQUIRED = ["t", "V", "h", "V_sp", "alt_sp", "pitch_cmd", "throttle",
            "pitch_integ", "throttle_integ",
            "ste_rate_sp", "ste_rate_est", "seb_rate_sp", "seb_rate_est"]


def load(path):
    """Return a list of (case label, columns) in the order the cases were logged."""
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = [r for r in reader if r]

    missing = [c for c in REQUIRED if c not in header]

    if missing:
        raise ValueError(f"{path}: missing columns {missing} in header {header}")

    case_col = header.index("case") if "case" in header else None
    cases = {}

    for r in rows:
        label = r[case_col] if case_col is not None else ""
        cases.setdefault(label, []).append([float(x) for i, x in enumerate(r) if i != case_col])

    names = [n for i, n in enumerate(header) if i != case_col]
    out = []

    for label, case_rows in cases.items():
        data = np.asarray(case_rows)
        out.append((label, {name: data[:, i] for i, name in enumerate(names)}))

    return out


def style_axis(ax, ylabel):
    ax.set_ylabel(ylabel, color=C_TEXT)
    ax.grid(True, color=C_GRID, linewidth=0.6)
    ax.tick_params(colors=C_TEXT, labelsize=8)
    ax.ticklabel_format(axis="y", useOffset=False)

    for side in ("top", "right"):
        ax.spines[side].set_visible(False)

    for side in ("left", "bottom"):
        ax.spines[side].set_color(C_GRID)


def robust_ylim(ax, *series, skip=1):
    """Set y limits from the data excluding the first `skip` samples.

    The first TECS update after reset produces transient energy-rate
    estimates that would otherwise dominate the axis.
    """
    vals = np.concatenate([s[skip:] for s in series])
    lo, hi = float(np.min(vals)), float(np.max(vals))
    pad = 0.08 * (hi - lo) if hi > lo else 1.0
    ax.set_ylim(lo - pad, hi + pad)


def plot(cases, title):
    if len(cases) > 1:
        return plot_cases(cases, title)

    d = cases[0][1]
    t = d["t"]
    fig, axes = plt.subplots(4, 2, figsize=(13, 11), sharex=True)
    fig.suptitle(title, fontsize=13, color="#0b0b0b")
    (ax_h, ax_v), (ax_p, ax_thr), (ax_ste, ax_seb), (ax_hr, ax_vr) = axes

    ax_h.plot(t, d["alt_sp"], color=C_SP, lw=1.6, ls="--", label="alt_sp")
    ax_h.plot(t, d["h"], color=C_MEAS, lw=1.8, label="h")
    style_axis(ax_h, "altitude [m]")

    ax_v.plot(t, d["V_sp"], color=C_SP, lw=1.6, ls="--", label="V_sp")
    ax_v.plot(t, d["V"], color=C_MEAS, lw=1.8, label="V")
    style_axis(ax_v, "airspeed [m/s]")

    ax_p.plot(t, np.degrees(d["pitch_cmd"]), color=C_MEAS, lw=1.8, label="pitch_cmd")
    ax_p.plot(t, np.degrees(d["pitch_integ"]), color=C_INTEG, lw=1.4, label="pitch_integ")
    style_axis(ax_p, "pitch [deg]")

    ax_thr.plot(t, d["throttle"], color=C_MEAS, lw=1.8, label="throttle")
    ax_thr.plot(t, d["throttle_integ"], color=C_INTEG, lw=1.4, label="throttle_integ")
    style_axis(ax_thr, "throttle [-]")

    ax_ste.plot(t, d["ste_rate_sp"], color=C_SP, lw=1.6, ls="--", label="ste_rate_sp")
    ax_ste.plot(t, d["ste_rate_est"], color=C_MEAS, lw=1.8, label="ste_rate_est")
    style_axis(ax_ste, "total energy rate [m²/s³]")
    robust_ylim(ax_ste, d["ste_rate_sp"], d["ste_rate_est"])

    ax_seb.plot(t, d["seb_rate_sp"], color=C_SP, lw=1.6, ls="--", label="seb_rate_sp")
    ax_seb.plot(t, d["seb_rate_est"], color=C_MEAS, lw=1.8, label="seb_rate_est")
    style_axis(ax_seb, "energy balance rate [m²/s³]")
    robust_ylim(ax_seb, d["seb_rate_sp"], d["seb_rate_est"])

    h_rate = np.gradient(d["h"], t)
    ax_hr.plot(t, h_rate, color=C_MEAS, lw=1.8, label="dh/dt")
    style_axis(ax_hr, "altitude rate [m/s]")
    robust_ylim(ax_hr, h_rate)

    v_rate = np.gradient(d["V"], t)
    ax_vr.plot(t, v_rate, color=C_MEAS, lw=1.8, label="dV/dt")
    style_axis(ax_vr, "airspeed rate [m/s²]")
    robust_ylim(ax_vr, v_rate)

    for ax in axes.flat:
        ax.legend(loc="best", fontsize=8, frameon=False, labelcolor=C_TEXT)

    for ax in axes[-1]:
        ax.set_xlabel("time [s]", color=C_TEXT)

    ax_h.set_xlim(t[0], t[-1])
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    return fig


def plot_cases(cases, title):
    """Draw the cases of one test over each other: colour is the case, line style the role."""
    if len(cases) > len(C_CASES):
        raise ValueError(f"{title}: {len(cases)} cases, at most {len(C_CASES)} can be told apart")

    fig, axes = plt.subplots(4, 2, figsize=(13, 11), sharex=True)
    fig.suptitle(title, fontsize=13, color="#0b0b0b")
    (ax_h, ax_v), (ax_p, ax_thr), (ax_ste, ax_seb), (ax_hr, ax_vr) = axes
    limits = {ax: [] for ax in (ax_ste, ax_seb, ax_hr, ax_vr)}

    for (label, d), color in zip(cases, C_CASES):
        t = d["t"]
        meas = dict(color=color, lw=1.6)
        sp = dict(color=color, lw=1.0, ls="--")
        integ = dict(color=color, lw=1.0, ls=":")

        ax_h.plot(t, d["alt_sp"], **sp)
        ax_h.plot(t, d["h"], label=label, **meas)
        ax_v.plot(t, d["V_sp"], **sp)
        ax_v.plot(t, d["V"], **meas)
        ax_p.plot(t, np.degrees(d["pitch_cmd"]), **meas)
        ax_p.plot(t, np.degrees(d["pitch_integ"]), **integ)
        ax_thr.plot(t, d["throttle"], **meas)
        ax_thr.plot(t, d["throttle_integ"], **integ)
        ax_ste.plot(t, d["ste_rate_sp"], **sp)
        ax_ste.plot(t, d["ste_rate_est"], **meas)
        ax_seb.plot(t, d["seb_rate_sp"], **sp)
        ax_seb.plot(t, d["seb_rate_est"], **meas)

        h_rate = np.gradient(d["h"], t)
        v_rate = np.gradient(d["V"], t)
        ax_hr.plot(t, h_rate, **meas)
        ax_vr.plot(t, v_rate, **meas)

        limits[ax_ste] += [d["ste_rate_sp"][1:], d["ste_rate_est"][1:]]
        limits[ax_seb] += [d["seb_rate_sp"][1:], d["seb_rate_est"][1:]]
        limits[ax_hr].append(h_rate[1:])
        limits[ax_vr].append(v_rate[1:])

    for ax, ylabel in ((ax_h, "altitude [m]"), (ax_v, "airspeed [m/s]"), (ax_p, "pitch [deg]"),
                       (ax_thr, "throttle [-]"), (ax_ste, "total energy rate [m²/s³]"),
                       (ax_seb, "energy balance rate [m²/s³]"), (ax_hr, "altitude rate [m/s]"),
                       (ax_vr, "airspeed rate [m/s²]")):
        style_axis(ax, ylabel)

    for ax, series in limits.items():
        robust_ylim(ax, *series, skip=0)

    for ax in axes[-1]:
        ax.set_xlabel("time [s]", color=C_TEXT)

    # One legend for the figure: the cases by colour, the roles by line style
    handles, labels = ax_h.get_legend_handles_labels()
    roles = [Line2D([], [], color=C_TEXT, lw=1.6, label="measured"),
             Line2D([], [], color=C_TEXT, lw=1.0, ls="--", label="setpoint"),
             Line2D([], [], color=C_TEXT, lw=1.0, ls=":", label="integrator")]
    fig.legend(handles + roles, labels + [r.get_label() for r in roles], loc="lower center",
               ncol=min(len(handles) + len(roles), 5), fontsize=8, frameon=False, labelcolor=C_TEXT)

    ax_h.set_xlim(min(d["t"][0] for _, d in cases), max(d["t"][-1] for _, d in cases))
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    return fig


def is_phase_portrait(cases):
    return all(label in PHASE_COLOURS for label, _ in cases)


def plot_phase(cases, title):
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_title(title)
    ax.axhline(0, color="k", lw=0.5)
    ax.axvline(0, color="k", lw=0.5)

    for label, d in cases:
        e_ske = 0.5 * (d["V_sp"] ** 2 - d["V"] ** 2)
        e_spe = G * (d["alt_sp"] - d["h"])

        c = PHASE_COLOURS[label]
        ax.plot(e_ske, e_spe, color=c, lw=2)
        ax.plot(e_ske[0], e_spe[0], "o", color=c, ms=9)
        ax.annotate(label.replace("-", "\u2212"), (e_ske[0], e_spe[0]), xytext=(6, 6), textcoords="offset points",
                    color=c, fontsize=12, fontweight="bold")

    ax.set_xlim(-1.5, 1.5)
    ax.set_ylim(-1.5, 1.5)
    ax.set_aspect("equal")
    ax.set_xlabel("SKE error [J/kg]")
    ax.set_ylabel("SPE error [J/kg]")
    fig.tight_layout()
    return fig


def collect(paths):
    files = []

    for p in paths:
        p = Path(p)

        if p.is_dir():
            files += sorted(p.glob("*.csv"))

        elif p.suffix == ".csv":
            files.append(p)

        else:
            print(f"skipping {p}: not a CSV file or directory", file=sys.stderr)

    return files


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="CSV files or directories containing them")
    ap.add_argument("-o", "--out", type=Path,
                    help="write one PNG per CSV into this directory instead of showing")
    ap.add_argument("--dpi", type=int, default=130)
    args = ap.parse_args()

    files = collect(args.paths)

    if not files:
        sys.exit("no CSV files found")

    if args.out:
        matplotlib.use("Agg")
        args.out.mkdir(parents=True, exist_ok=True)

    for f in files:
        cases = load(f)
        fig = (plot_phase if is_phase_portrait(cases) else plot)(cases, f.stem)

        if args.out:
            target = args.out / f"{f.stem}.png"
            fig.savefig(target, dpi=args.dpi)
            plt.close(fig)
            print(target)

    if not args.out:
        plt.show()


if __name__ == "__main__":
    main()
