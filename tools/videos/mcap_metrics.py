#!/usr/bin/env python3
"""Séries e métricas de uma sessão (MCAP) para o meta.yaml dos vídeos do TCC.

Séries (TF do mundo, tempo de simulação): posição do perseguidor (x500_depth_0) e do alvo, distância
d(t). Métricas sobre [t0, t1] e, com --phases, por fase:
  - erro de distância e = d - d_ref: RMS, máximo |e|;
  - tempo até estabilizar: do início da fase até o último instante com |e| >= tol (e depois dentro
    por >= hold s);
  - pico de e (com sinal) e sobressinal: depois do pico, o maior erro do lado oposto (m).
  - erro de posição 3D: |p_perseguidor - (p_alvo - d_ref * u)|, com u a direção alvo<-perseguidor
    no plano (ref_horizontal) — o ponto de standoff mais próximo: RMS por fase.

  mcap_metrics.py <sessão> <saída.json> --t0 T --t1 T [--d-ref 7] [--phases 0,25,40,55] [--print-every 5]
"""
import argparse
import bisect
import json
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

PURSUER, TARGET = 'x500_depth_0', 'X4'


def series(session):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=session, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
    out = {PURSUER: [], TARGET: []}
    while r.has_next():
        _, data, _ = r.read_next()
        for tr in deserialize_message(data, TFMessage).transforms:
            if tr.child_frame_id in out:
                t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                p = tr.transform.translation
                out[tr.child_frame_id].append((t, p.x, p.y, p.z))
    for k in out:
        out[k].sort()
    return out


def interp(s, t):
    ts = [a[0] for a in s]
    j = bisect.bisect_left(ts, t)
    if j <= 0:
        return s[0][1:]
    if j >= len(s):
        return s[-1][1:]
    a, b = s[j - 1], s[j]
    w = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    return tuple(a[i] + w * (b[i] - a[i]) for i in (1, 2, 3))


def metrics(ts, d, perr, d_ref, tol, hold):
    """Erro e = d - d_ref. Tempo até estabilizar: do início da fase até o último instante com
    |e| >= tol, se depois ficar dentro da tolerância por pelo menos `hold` s (0 se nunca saiu; None
    se não estabiliza). Sobressinal: depois do pico de |e|, o maior erro do lado oposto ao do pico
    (o perseguidor passa de d_ref), em m; pico: o próprio maior |e| com sinal."""
    e = [x - d_ref for x in d]
    out = {'rms_dist_error': round(math.sqrt(sum(x * x for x in e) / len(e)), 3),
           'max_abs_dist_error': round(max(abs(x) for x in e), 3),
           'rms_position_error': round(math.sqrt(sum(x * x for x in perr) / len(perr)), 3),
           'mean_distance': round(sum(d) / len(d), 3)}
    out_idx = [i for i, x in enumerate(e) if abs(x) >= tol]
    if not out_idx:
        settle = 0.0
    else:
        k = out_idx[-1]
        settle = ts[k] - ts[0] if ts[-1] - ts[k] >= hold else None
    out['settling_time'] = None if settle is None else round(settle, 2)
    pk = max(range(len(e)), key=lambda i: abs(e[i]))
    out['peak_error'] = round(e[pk], 3)
    sgn = 1 if e[pk] > 0 else -1
    after = [-sgn * x for x in e[pk:]]
    out['overshoot'] = round(max(0.0, max(after)), 3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session')
    ap.add_argument('out')
    ap.add_argument('--t0', type=float, required=True)
    ap.add_argument('--t1', type=float, required=True)
    ap.add_argument('--d-ref', type=float, default=7.0)
    ap.add_argument('--tol', type=float, default=0.2)
    ap.add_argument('--hold', type=float, default=2.0)
    ap.add_argument('--phases', help='instantes (relativos a t0) que dividem as fases, ex. 0,25,40,55')
    ap.add_argument('--print-every', type=float)
    a = ap.parse_args()
    s = series(a.session)
    if not s[PURSUER] or not s[TARGET]:
        sys.exit(f'sem TF de {PURSUER} ou {TARGET}')
    dt = 0.05
    ts, d, perr, rows = [], [], [], []
    t = a.t0
    while t <= a.t1 + 1e-9:
        p, q = interp(s[PURSUER], t), interp(s[TARGET], t)
        dx, dy, dz = q[0] - p[0], q[1] - p[1], q[2] - p[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        h = math.hypot(dx, dy) or 1e-9
        ref = (q[0] - a.d_ref * dx / h, q[1] - a.d_ref * dy / h, q[2])
        pe = math.dist(p, ref)
        ts.append(t)
        d.append(dist)
        perr.append(pe)
        rows.append([round(t - a.t0, 3), *[round(x, 3) for x in p], *[round(x, 3) for x in q], round(dist, 3)])
        t += dt
    res = {'t0': a.t0, 't1': a.t1, 'd_ref': a.d_ref, 'tol': a.tol, 'hold': a.hold,
           'total': metrics(ts, d, perr, a.d_ref, a.tol, a.hold), 'phases': []}
    if a.phases:
        b = [float(x) for x in a.phases.split(',')]
        for k in range(len(b) - 1):
            idx = [i for i, x in enumerate(ts) if b[k] <= x - a.t0 < b[k + 1]]
            if idx:
                res['phases'].append({'from': b[k], 'to': b[k + 1],
                                      **metrics([ts[i] for i in idx], [d[i] for i in idx], [perr[i] for i in idx],
                                                a.d_ref, a.tol, a.hold)})
    res['series_columns'] = ['t', 'px', 'py', 'pz', 'tx', 'ty', 'tz', 'd']
    res['series'] = rows
    json.dump(res, open(a.out, 'w'))
    if a.print_every:
        step = int(round(a.print_every / dt))
        for r in rows[::step]:
            print(r)
    print(json.dumps({k: v for k, v in res.items() if k in ('total', 'phases')}, indent=1))


if __name__ == '__main__':
    main()
