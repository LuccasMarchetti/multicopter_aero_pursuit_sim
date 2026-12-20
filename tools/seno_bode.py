#!/usr/bin/env python3
"""Gain and phase of the sine runs of one or more study folders (seno*.yaml, virtual_target.py).

    tools/seno_bode.py datasets/studies/<study folder> [...]   -> <folder>/bode.csv (+ a table)

For each run (row of summary.csv, CSV <folder>/virtual/<date>_<time>_<run_id>.csv) and each excited
axis: least squares of sin, cos, offset and drift over the sine part (from one period after the
start, T_SETTLE + 1/f, to 3 s before the end), for the reference and for the pursuer, then
gain = |response| / |reference| and phase = arg(response / reference) [deg, wrapped to (-180, 180]].
Axes x, y, z: positions; rumo: the bearing of the reference against the pursuer heading.
With via_estimator (CSV columns est_*): also the Kalman filter alone (estimated against true
relative position, target - pursuer), columns kf_gain, kf_phase_deg.
"""
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

T_SETTLE = 5.0
RUN_RE = re.compile(r'seno_f([0-9_]+?)_(xyz|xyc|xy|xz|x|y|z|rumo)-A([1-4])((?:-[A-Za-z0-9_]+)*)_r(\d+)$')


def fit(t, y, f):
    w = 2 * math.pi * f
    a = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t), t - t.mean()])
    c = np.linalg.lstsq(a, y, rcond=None)[0]
    return complex(c[0], c[1])


def analyze(csv_path: Path, f: float, axis: str):
    rows = list(csv.DictReader(open(csv_path)))
    if len(rows) < 20:
        return []
    col = lambda k: np.array([float(r[k]) if r.get(k) not in (None, '') else np.nan for r in rows])
    e = col('elapsed')
    w = (e >= T_SETTLE + 1.0 / f) & (e <= e.max() - 3.0)
    if w.sum() < 20:
        w = e >= T_SETTLE + min(1.0 / f, 2.0)
    out = []
    pairs = ([('rumo', 'bearing', 'psi', None)] if axis == 'rumo'
             else [(a, f'ref_{a}', f'p_{a}', f'est_{a}') for a in ('xyz' if axis == 'xyz' else
                                                                   'xy' if axis in ('xy', 'xyc') else
                                                                   'xz' if axis == 'xz' else axis)])
    for name, rk, pk, ek in pairs:
        ref, resp = col(rk), col(pk)
        if name == 'rumo':
            ref, resp = np.unwrap(ref), np.unwrap(resp)
        zr, zp = fit(e[w], ref[w], f), fit(e[w], resp[w], f)
        row = {'out_axis': name, 'ref_amp': abs(zr), 'gain': abs(zp) / abs(zr),
               'phase_deg': math.degrees(np.angle(zp / zr)), 'samples': int(w.sum()),
               'rate_hz': round(len(e) / max(1e-9, e.max() - e.min()), 1)}
        if ek and ek in rows[0]:
            # The filter alone: estimated against true relative position (target - pursuer), so the
            # pursuer's own motion does not enter (est - ref would carry it times the filter lag).
            est = col(ek)
            ok = w & np.isfinite(est)
            if ok.sum() > 20:
                zt, ze = fit(e[ok], ref[ok] - resp[ok], f), fit(e[ok], est[ok] - resp[ok], f)
                row.update(kf_gain=abs(ze) / abs(zt), kf_phase_deg=math.degrees(np.angle(ze / zt)))
        out.append(row)
    return out


def study(folder: Path):
    summary = {r['run_id']: r for r in csv.DictReader(open(folder / 'summary.csv'))} \
        if (folder / 'summary.csv').exists() else {}
    rows = []
    for c in sorted((folder / 'virtual').glob('*.csv')):
        m = RUN_RE.search(c.stem)
        if not m:
            continue
        run_id = m.group(0)
        f, axis, amp, rep = float(m.group(1).replace('_', '.')), m.group(2), int(m.group(3)), int(m.group(5))
        extra = m.group(4).lstrip('-')
        s = summary.get(run_id, {})
        for r in analyze(c, f, axis):
            rows.append({'run_id': run_id, 'controller': s.get('controller', ''), 'lane': s.get('lane', ''),
                         'end_reason': s.get('end_reason', ''), 'freq_hz': f, 'axis': axis,
                         'amplitude': f'A{amp}', 'variant_extra': extra, 'repetition': rep, **r,
                         'gain_db': 20 * math.log10(r['gain']) if r['gain'] > 0 else float('-inf'),
                         'csv': c.name})
    if not rows:
        print(f'{folder}: no sine CSV')
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(folder / 'bode.csv', 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        wr.writerows(rows)
    missing = sorted(set(summary) - {r['run_id'] for r in rows})
    print(f'{folder.name}: {len(rows)} points from {len({r["run_id"] for r in rows})} runs -> {folder / "bode.csv"}'
          + (f'; without CSV: {", ".join(missing[:8])}{" ..." if len(missing) > 8 else ""}' if missing else ''))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for d in sys.argv[1:]:
        study(Path(d))
