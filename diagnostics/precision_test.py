#!/usr/bin/env python3
"""Maslow center-point precision test generator and CALMOT log analyzer.

Usage:
  precision_test.py gen [--feed 2500] [--out DIR]
  precision_test.py analyze LOG [--label NAME]

`gen` writes three motion patterns, each as both a FluidNC .nc file and a
line-by-line $J= command list for serial tools that only send Jog commands:
  - precision_circle.nc      : concentric/offset circles, CW and CCW
  - precision_figure8.nc     : figure-8 (Lissajous) with continuous reversals
  - precision_grid.nc        : 5x5 point positioning with dwell

All coordinates are absolute XY in mm; Z is left untouched.
"""

import argparse
import collections
import math
import os
import re
import statistics

CALMOT = re.compile(
    r't=(\d+) state=(\w+) event=(\w+) '
    r'cmdX=([-\d.]+) cmdY=([-\d.]+) actX=([-\d.]+) actY=([-\d.]+) errXY=([-\d.]+) '
    r'TL tgt=([-\d.]+) pos=([-\d.]+) e=([-\d.]+) pwm=([-\d.]+) adc=([-\d.]+) d=([-\d.]+) '
    r'TR tgt=([-\d.]+) pos=([-\d.]+) e=([-\d.]+) pwm=([-\d.]+) adc=([-\d.]+) d=([-\d.]+) '
    r'BL tgt=([-\d.]+) pos=([-\d.]+) e=([-\d.]+) pwm=([-\d.]+) adc=([-\d.]+) d=([-\d.]+) '
    r'BR tgt=([-\d.]+) pos=([-\d.]+) e=([-\d.]+) pwm=([-\d.]+) adc=([-\d.]+) d=([-\d.]+)'
)
CALMOT_EXT = re.compile(
    r' dx=(\S+) dy=(\S+) spdCmd=([-\d.]+) spdAct=([-\d.]+) att=(\S+) maxE=([-\d.]+) line=(-?\d+)'
    r'(?: spool=([\d,]+))?'
)


def circle_points(cx, cy, r, segments=72, cw=False):
    pts = []
    for i in range(segments + 1):
        a = 2 * math.pi * i / segments
        if cw:
            a = -a
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def figure8_points(cx, cy, a_amp, b_amp, segments=240):
    # X = A sin(t), Y = B sin(2t): two lobes, two reversals per cycle
    return [
        (cx + a_amp * math.sin(2 * math.pi * i / segments),
         cy + b_amp * math.sin(4 * math.pi * i / segments))
        for i in range(segments + 1)
    ]


def emit_path(points, feed, use_arc=False):
    """Return (nc_lines, jog_lines) for a continuous absolute XY path."""
    nc = ['G21', 'G90', 'G94']
    jog = []
    x0, y0 = points[0]
    nc.append(f'G00 X{x0:.3f} Y{y0:.3f}')
    jog.append(f'$J=G90G21F{feed}X{x0:.3f}Y{y0:.3f}')
    nc.append(f'G01 F{feed}')
    for x, y in points[1:]:
        nc.append(f'G01 X{x:.3f} Y{y:.3f}')
        jog.append(f'$J=G90G21F{feed}X{x:.3f}Y{y:.3f}')
    return nc, jog


def build_patterns(feed):
    patterns = {}

    # 1) Circles: CW then CCW at center, plus an offset circle to expose
    #    position-dependent calibration residual. Fits inside +-300 mm.
    nc, jog = [], []
    for cx, cy, r, cw in [(0, 0, 120, False), (0, 0, 120, True),
                          (0, 0, 220, False), (220, -180, 60, True)]:
        p = circle_points(cx, cy, r, segments=72, cw=cw)
        a, b = emit_path(p, feed)
        nc += a + ['G04 P0.5']
        jog += b
    patterns['precision_circle'] = (nc, jog)

    # 2) Figure-8: continuous curvature and direction reversals
    p = figure8_points(0, 0, 210, 150, segments=240)
    nc, jog = emit_path(p, feed)
    nc += ['G04 P0.5']
    patterns['precision_figure8'] = (nc, jog)

    # 3) Positioning grid: 5x5 points across +-300 mm, 0.8 s dwell at each
    nc = ['G21', 'G90', 'G94']
    jog = []
    for y in [-300, -150, 0, 150, 300]:
        for x in [-300, -150, 0, 150, 300]:
            nc.append(f'G00 X{x:.3f} Y{y:.3f}')
            nc.append('G04 P0.8')
            jog.append(f'$J=G90G21F{feed}X{x:.3f}Y{y:.3f}')
    patterns['precision_grid'] = (nc, jog)

    # Combined single-file version: upload once, run all three patterns in order.
    all_nc = ['G21', 'G90', 'G94', '(=== precision test: circle / figure8 / grid ===)', 'G04 P1.0']
    all_jog = []
    for name in ('precision_circle', 'precision_figure8', 'precision_grid'):
        nc_i, jog_i = patterns[name]
        all_nc.append(f'(=== {name} ===)')
        # Skip mode/setup lines of each sub-program; keep absolute X/Y moves.
        for line in nc_i:
            if line.startswith(('G21', 'G90', 'G94')):
                continue
            all_nc.append(line)
        all_nc.append('G04 P1.0')
        all_jog.extend(jog_i)
    patterns['precision_all'] = (all_nc, all_jog)
    return patterns


def pct(values, p):
    s = sorted(values)
    return s[min(len(s) - 1, int(p * len(s)))]


def _maybe_float(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def analyze(path, label=''):
    rows = []
    for line in open(path, encoding='utf-8', errors='replace'):
        m = CALMOT.search(line)
        if m:
            ex = CALMOT_EXT.search(line)
            ext = None
            if ex:
                ext = {
                    'dx': _maybe_float(ex.group(1)),
                    'dy': _maybe_float(ex.group(2)),
                    'spdCmd': _maybe_float(ex.group(3)),
                    'spdAct': _maybe_float(ex.group(4)),
                    'att': _maybe_float(ex.group(5)),
                    'maxE': _maybe_float(ex.group(6)),
                    'line': int(ex.group(7)),
                    'spool': [int(x) for x in ex.group(8).split(',')] if ex.group(8) else None,
                }
            rows.append((int(m.group(1)), m.group(2), m.group(3),
                         float(m.group(8)), [float(x) for x in m.groups()[8:]], ext))
    jog = [r for r in rows if r[1] in ('Jog', 'Cycle') and r[2] == 'tick']
    if not jog:
        print('no moving CALMOT frames found')
        return
    title = f'=== {label or os.path.basename(path)} ==='
    print(title)
    print(f'frames: total={len(rows)} jog={len(jog)}')
    err = [r[3] for r in jog]
    print('errXY mm : p50={:.2f} p90={:.2f} p95={:.2f} max={:.2f}'.format(
        statistics.median(err), pct(err, 0.90), pct(err, 0.95), max(err)))
    # frame-to-frame jitter of center point
    jitter = []
    for i in range(1, len(rows)):
        if rows[i][1] == 'Jog' and rows[i - 1][1] == 'Jog' and rows[i][0] - rows[i - 1][0] == 100:
            jitter.append(abs(rows[i][3] - rows[i - 1][3]))
    if jitter:
        print('|d errXY|/100ms: p50={:.2f} p95={:.2f} max={:.2f}'.format(
            statistics.median(jitter), pct(jitter, 0.95), max(jitter)))
    names = ['TL', 'TR', 'BL', 'BR']
    for a in range(4):
        g = [r[4] for r in jog]
        w = [x[a * 6 + 3] for x in g]
        adc = [x[a * 6 + 4] for x in g]
        d = [x[a * 6 + 5] for x in g]
        sat_hi = sum(abs(x) >= 1000 and c > 500 for x, c in zip(w, adc))
        sat_lo = sum(abs(x) >= 1000 and c < 150 for x, c in zip(w, adc))
        print('{}: |pwm| p95={:5.0f} sat_hi={:3d} sat_lo={:3d} | d p50={:6.2f} p95={:6.2f} max={:6.2f}'.format(
            names[a], pct([abs(x) for x in w], 0.95), sat_hi, sat_lo,
            statistics.median(d), pct(d, 0.95), max(d)))
    diff = [r[4][2 * 6 + 5] - r[4][3 * 6 + 5] for r in jog]
    print('BL-BR (attitude) mm: p50={:.2f} p95={:.2f} max|.|={:.2f}'.format(
        statistics.median(diff), pct(diff, 0.95), max(map(abs, diff))))
    stops = [r for r in rows if r[2] == 'stop']
    if stops:
        e = [r[3] for r in stops]
        print('stop errXY mm   : p50={:.2f} p95={:.2f} max={:.2f}'.format(
            statistics.median(e), pct(e, 0.95), max(e)))
    ext = [r[5] for r in jog if r[5]]
    if ext:
        for key, name in [('dx', 'dx (actX-cmdX)'), ('dy', 'dy (actY-cmdY)'), ('att', 'att (BL-BR)')]:
            vals = [d[key] for d in ext if d[key] is not None]
            if vals:
                print('{} mm: p50={:+.2f} p95={:+.2f} max|.|={:.2f}'.format(
                    name, statistics.median(vals), pct(vals, 0.95), max(map(abs, vals))))
        me = [d['maxE'] for d in ext if d['maxE'] is not None]
        if me:
            print('maxE mm (4 belts): p50={:.2f} p95={:.2f} max={:.2f}'.format(
                statistics.median(me), pct(me, 0.95), max(me)))
        print('speed bins (spdCmd mm/min):')
        for lo, hi in [(0, 2000), (2000, 4000), (4000, 6000), (6000, 100000)]:
            g = [r[3] for r in jog if r[5] and r[5]['spdCmd'] is not None
                 and lo <= r[5]['spdCmd'] < hi]
            if g:
                print('  {:5d}-{:5d}: n={:4d} err p50={:.2f} p95={:.2f} max={:.2f}'.format(
                    lo, hi, len(g), statistics.median(g), pct(g, 0.95), max(g)))
        top = sorted([r for r in jog if r[5]], key=lambda r: -r[3])[:5]
        print('top 5 errXY frames (nc line):')
        for r in top:
            print('  line={} t={} err={:.2f} spdCmd={:.0f} spdAct={:.0f} maxE={:.2f}'.format(
                r[5]['line'], r[0], r[3],
                r[5]['spdCmd'] or 0, r[5]['spdAct'] or 0, r[5]['maxE'] or 0))
        # 绕线盘状态机统计（0=Normal 1=PayOutSlack 2=TakeUpSlack 3=StallHighR）
        spool_rows = [r[5]['spool'] for r in jog if r[5] and r[5]['spool']]
        if spool_rows:
            print('spool frames (TL/TR/BL/BR):')
            for a, nm in enumerate(names):
                cnt = [sum(s[a] == k for s in spool_rows) for k in range(4)]
                print('  {}: Normal={} PayOutSlack={} TakeUpSlack={} StallHighR={}'.format(nm, *cnt))

    # SPOOLDIAG 事件摘要
    events = collections.Counter()
    for line in open(path, encoding='utf-8', errors='replace'):
        if 'SPOOLDIAG' in line:
            parts = line.split('SPOOLDIAG', 1)[1].split()
            if parts:
                events[(parts[0], parts[1] if len(parts) > 1 else '')] += 1
    if events:
        print('SPOOLDIAG events:')
        for k, v in sorted(events.items()):
            print('  {}: {}'.format(' '.join(k), v))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('gen')
    g.add_argument('--feed', type=int, default=2500,
                   help='G-code F value (firmware multiplies it)')
    g.add_argument('--out', default=os.path.dirname(os.path.abspath(__file__)))
    a = sub.add_parser('analyze')
    a.add_argument('log')
    a.add_argument('--label', default='')
    args = ap.parse_args()
    if args.cmd == 'gen':
        os.makedirs(args.out, exist_ok=True)
        for name, (nc, jog) in build_patterns(args.feed).items():
            nc_path = os.path.join(args.out, name + '.nc')
            jog_path = os.path.join(args.out, name + '.jog.txt')
            with open(nc_path, 'w', encoding='ascii') as f:
                f.write('\n'.join(nc) + '\n')
            with open(jog_path, 'w', encoding='ascii') as f:
                f.write('\n'.join(jog) + '\n')
            print(f'{name}: {len(nc)} nc lines, {len(jog)} jog commands')
    else:
        analyze(args.log, args.label)


if __name__ == '__main__':
    main()
