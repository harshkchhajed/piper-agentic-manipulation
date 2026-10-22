#!/usr/bin/env python3
"""Offline contact check from a touch-probe log (arm_touch_probe.py CSV). On the foam mat an object sinks when pressed, so
position lag stays small; the j2 / j3 efforts still UNLOAD (rise above their free-descent trend, linear in fingertip
height). Always re-read a probe log with this: the online detector both missed and false-fired on the mat.

Per probe point: the trend is fitted on the free descent (B0..B1 s after the descent starts, the live detector's window);
residuals are smoothed over 0.15 s (edge-padded, so a probe the live detector stopped right after contact keeps its last
samples) and binned over the whole descent below that window, so any surface height is covered (2026-10-22: the old
fixed +12..+1 mm bins missed a tape top at -3 mm). Verdict from the j2 residual at the END of the descent (in sd of the
free descent) and its RISE over the last 1.5 mm (pressing a surface is a ramp; trend drift is slow):
  CONTACT    end >= END_SURE sd, or end >= END_MIN sd and rise >= RISE_MIN sd and end + rise >= SUM_MIN sd
  UNCERTAIN  end >= END_UNSURE sd otherwise (re-probe: 2026-10-22 a false trigger 12 mm above the surface read 5.9 sd, falling)
  none       otherwise
Surface = where the residual last rose above half its end level (the live detector's half-band rule); on the foam mat it
reads ~2-3 mm below the true top (2026-10-21 box: +1.5..+2.7 for a +4.5 mm top) because the press ramps in.
Checked on the 2026-10-21 box logs (presses 18-28 sd) and the 2026-10-22 tape probes (edges 6-13 sd, misses < 0 sd).
Usage: probe_effort_offline.py ~/piper_agentic_logs/probe_<time>.csv
"""
import collections
import csv
import sys
import numpy as np

B0, B1, SMOOTH_S, RISE_DZ = 0.5, 3.0, 0.15, 0.0015
END_SURE, END_MIN, RISE_MIN, SUM_MIN, END_UNSURE = 8.0, 1.5, 3.0, 6.0, 3.0


def analyze(rows):
    """rows: dicts with point, t, tip_meas_z, e2, e3 -> {point: dict(verdict, surface, end_sd, rise_sd, sd, zmin, bins)}."""
    d = collections.OrderedDict()
    for r in rows:
        try:
            d.setdefault(r['point'], []).append([float(r[k]) for k in ('t', 'tip_meas_z', 'e2', 'e3')])
        except (KeyError, ValueError):
            continue
    out = collections.OrderedDict()
    for k, v in d.items():
        a = np.array(v); a = a[~np.isnan(a[:, 2])]
        free = (a[:, 0] > B0) & (a[:, 0] < B1)
        if free.sum() < 20:
            out[k] = dict(verdict=None, note='too short to fit a free-descent trend'); continue
        n = max(1, int(SMOOTH_S / max(np.median(np.diff(a[:, 0])), 1e-3)))

        def sm(x):
            pad = np.r_[np.full(n, x[0]), x, np.full(n, x[-1])]
            return np.convolve(pad, np.ones(n) / n, 'same')[n:-n]
        z = a[:, 1]
        r2 = sm(a[:, 2] - np.polyval(np.polyfit(z[free], a[free, 2], 1), z))
        r3 = sm(a[:, 3] - np.polyval(np.polyfit(z[free], a[free, 3], 1), z))
        sd = max(float(np.std(r2[free])), 1e-6)
        end = r2[-1] / sd; rise = (r2[-1] - r2[np.argmin(np.abs(z - (z[-1] + RISE_DZ)))]) / sd
        if end >= END_SURE or (end >= END_MIN and rise >= RISE_MIN and end + rise >= SUM_MIN):
            verdict = 'CONTACT'
        elif end >= END_UNSURE:
            verdict = 'UNCERTAIN'
        else:
            verdict = 'none'
        j = len(r2) - 1
        while j > 0 and r2[j - 1] > r2[-1] / 2:
            j -= 1
        g = lambda r, zz: float(r[np.argmin(np.abs(z - zz))])
        out[k] = dict(verdict=verdict, surface=float(z[j]) if verdict != 'none' else None, end_sd=float(end), rise_sd=float(rise),
                      sd=sd, zmin=float(z.min()), bins=[(float(zz), g(r2, zz), g(r3, zz)) for zz in np.linspace(z[free].min(), z.min(), 8)])
    return out


def main():
    for k, r in analyze(csv.DictReader(open(sys.argv[1]))).items():
        if r.get('verdict') is None:
            print(f'{k:>16}  {r.get("note", "no data")}'); continue
        surf = f'surface {r["surface"] * 1000:+5.1f} mm' if r['surface'] is not None else ' ' * 18
        bins = ' '.join(f'{z * 1000:+.0f}:{e2:+.2f}' for z, e2, _ in r['bins'])
        print(f'{k:>16}  {r["verdict"]:9s} {surf}  end {r["end_sd"]:+5.1f} sd, rise {r["rise_sd"]:+5.1f} sd (sd {r["sd"]:.2f}), '
              f'min z {r["zmin"] * 1000:+5.1f} mm | j2 residual by height (mm) {bins}')


if __name__ == '__main__':
    main()
