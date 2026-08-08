#!/usr/bin/env python3
"""Turn a recorded mission into a 3D dive map.

Reads run.csv (from record_dive.py) plus the world geometry, works out what
happened on each leg and where the vehicle behaved badly, and writes a
self-contained HTML page with an orbitable 3D view and linked timelines.

    python3 build_dive_map.py run.csv
    xdg-open dive_map.html
"""

import argparse
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))
WORLD = os.path.join(PKG, 'worlds', 'underwater_world.sdf')
TEMPLATE = os.path.join(HERE, 'dive_map_template.html')

# Duct tips reach 0.427 m from centre, so anything below this is a graze.
VEHICLE_HALF_W = 0.43
NEAR_MISS_M = 0.60      # clearance to a pillar surface worth flagging
SAT_THRUST_N = 24.5     # a nacelle effectively pinned at its 25 N limit
ATTITUDE_RAD = 0.35     # roll or pitch excursion worth flagging
MIN_EVENT_S = 0.30      # ignore anything shorter than this

C = {n: i for i, n in enumerate(
    ['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'surge', 'sway', 'heave',
     'yawrate', 'gx', 'gy', 'gz', 'T_fl', 'T_fr', 'T_rl', 'T_rr',
     'b_fl', 'b_fr', 'b_rl', 'b_rr'])}


def load_run(path):
    with open(path) as f:
        head = f.readline().strip().split(',')
        if head != list(C):
            sys.exit('unexpected CSV columns.\n  got:      %s\n  expected: %s'
                     % (','.join(head), ','.join(C)))
        return [[float(v) for v in line.strip().split(',')] for line in f if line.strip()]


def load_world():
    w = open(WORLD).read()

    pillars = []
    for m in re.finditer(
            r'<model name="(pillar_\d+)">\s*<static>true</static>\s*'
            r'<pose>([^<]+)</pose>.*?<cylinder><radius>([\d.]+)</radius>'
            r'<length>([\d.]+)</length>', w, re.S):
        pose = [float(v) for v in m.group(2).split()]
        r, L = float(m.group(3)), float(m.group(4))
        pillars.append({'name': m.group(1), 'x': pose[0], 'y': pose[1],
                        'r': r, 'bottom': pose[2] - L / 2,
                        'top': pose[2] + L / 2})

    ws = re.search(r'<model name="water_surface">\s*<static>true</static>\s*'
                   r'<pose>([^<]+)</pose>.*?<box><size>([^<]+)</size>', w, re.S)
    cx, cy = [float(v) for v in ws.group(1).split()][:2]
    sx, sy = [float(v) for v in ws.group(2).split()][:2]

    fl = re.search(r'<collision name="floor_collision">\s*<pose>([^<]+)</pose>'
                   r'\s*<geometry><box><size>([^<]+)</size>', w, re.S)
    fz = float(fl.group(1).split()[2])
    ft = float(fl.group(2).split()[2])

    lanes = sorted({round(float(m.split()[1]), 3) for m in re.findall(
        r'<visual name="lane_._main">\s*<pose>([^<]+)</pose>', w)})
    cross = sorted({round(float(m.split()[0]), 3) for m in re.findall(
        r'<visual name="tile_x\d+">\s*<pose>([^<]+)</pose>', w)})

    return {'pool': {'xmin': cx - sx / 2, 'xmax': cx + sx / 2,
                     'ymin': cy - sy / 2, 'ymax': cy + sy / 2,
                     'zfloor': fz + ft / 2, 'zsurface': 0.0},
            'pillars': pillars, 'lanes': lanes, 'cross': cross}


def runs_where(rows, predicate, min_s=MIN_EVENT_S):
    """Contiguous stretches where predicate(row) holds for long enough."""
    out, i = [], 0
    while i < len(rows):
        if predicate(rows[i]):
            j = i
            while j < len(rows) and predicate(rows[j]):
                j += 1
            if rows[j - 1][0] - rows[i][0] >= min_s:
                out.append((i, j - 1))
            i = j
        else:
            i += 1
    return out


def split_legs(rows, tol):
    """Break the run at every change of goal, and judge each leg."""
    legs, start = [], 0
    for i in range(1, len(rows) + 1):
        changed = i < len(rows) and any(
            abs(rows[i][C['g' + a]] - rows[i - 1][C['g' + a]]) > 1e-6
            for a in 'xyz')
        if not (changed or i == len(rows)):
            continue
        seg = rows[start:i]
        start = i
        g = [seg[-1][C['gx']], seg[-1][C['gy']], seg[-1][C['gz']]]
        if math.isnan(g[0]) or len(seg) < 5:
            continue
        final = math.dist(seg[-1][1:4], g)
        path = sum(math.dist(seg[k][1:4], seg[k - 1][1:4])
                   for k in range(1, len(seg)))
        straight = math.dist(seg[0][1:4], g)
        legs.append({
            'i': len(legs) + 1,
            # The recording stops mid-leg, so the last segment is cut short
            # rather than abandoned. Counting it as a failure would invent a
            # local minimum that never happened.
            'truncated': bool(i == len(rows)),
            'goal': [round(v, 3) for v in g],
            't0': round(seg[0][0], 1), 't1': round(seg[-1][0], 1),
            'dur': round(seg[-1][0] - seg[0][0], 1),
            'straight': round(straight, 2), 'path': round(path, 2),
            'ratio': round(path / straight, 2) if straight > 0.1 else 0.0,
            'dz': round(g[2] - seg[0][3], 2),
            'accuracy': round(final, 2),
            'reached': bool(final < tol * 1.6),
        })
    return legs


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv', nargs='?', default='run.csv')
    ap.add_argument('-o', '--out', default='dive_map.html')
    ap.add_argument('--tolerance', type=float, default=0.45,
                    help='goal_tolerance_m the mission ran with')
    opts = ap.parse_args()

    if not os.path.exists(opts.csv):
        sys.exit('%s not found - record a run first, while the sim is flying:\n'
                 '  ros2 run underwater_sim record_dive.py 300' % opts.csv)

    rows = load_run(opts.csv)
    if len(rows) < 10:
        sys.exit('%s has almost nothing in it' % opts.csv)
    world = load_world()
    pillars = world['pillars']

    # Clearance to the nearest pillar surface, at every sample.
    clear = []
    for r in rows:
        clear.append(min(math.hypot(r[1] - p['x'], r[2] - p['y']) - p['r']
                         for p in pillars) if pillars else 99.0)

    legs = split_legs(rows, opts.tolerance)
    events = []

    for leg in legs:
        if leg['reached']:
            kind = 'arrival'
            note = ('leg %d, %.2f m out, %.0f s'
                    % (leg['i'], leg['accuracy'], leg['dur']))
        elif leg['truncated']:
            kind = 'cutshort'
            note = ('leg %d still flying when the recording stopped, %.1f m out'
                    % (leg['i'], leg['accuracy']))
        else:
            kind = 'skipped'
            note = ('leg %d gave up %.2f m out after %.0f s'
                    % (leg['i'], leg['accuracy'], leg['dur']))
        events.append({
            'kind': kind, 't': leg['t1'], 'dur': leg['dur'],
            'x': leg['goal'][0], 'y': leg['goal'][1], 'z': leg['goal'][2],
            'note': note,
        })

    def near_miss_runs():
        out, i = [], 0
        while i < len(rows):
            if clear[i] < NEAR_MISS_M:
                j = i
                while j < len(rows) and clear[j] < NEAR_MISS_M:
                    j += 1
                k = min(range(i, j), key=lambda n: clear[n])
                out.append((i, j - 1, k))
                i = j
            else:
                i += 1
        return out

    for i, j, k in near_miss_runs():
        events.append({
            'kind': 'nearmiss', 't': round(rows[i][0], 1),
            'dur': round(rows[j][0] - rows[i][0], 1),
            'x': round(rows[k][1], 2), 'y': round(rows[k][2], 2),
            'z': round(rows[k][3], 2),
            'note': 'closest %.2f m to a pillar surface (hull needs %.2f)'
                    % (clear[k], VEHICLE_HALF_W),
        })

    def peak_thrust(r):
        return max(abs(r[C['T_' + i]]) for i in ('fl', 'fr', 'rl', 'rr'))

    for i, j in runs_where(rows, lambda r: peak_thrust(r) >= SAT_THRUST_N):
        k = max(range(i, j + 1), key=lambda n: peak_thrust(rows[n]))
        events.append({
            'kind': 'saturated', 't': round(rows[i][0], 1),
            'dur': round(rows[j][0] - rows[i][0], 1),
            'x': round(rows[k][1], 2), 'y': round(rows[k][2], 2),
            'z': round(rows[k][3], 2),
            'note': 'a nacelle pinned at %.1f N of 25' % peak_thrust(rows[k]),
        })

    def tilt_amount(r):
        return max(abs(r[C['roll']]), abs(r[C['pitch']]))

    for i, j in runs_where(rows, lambda r: tilt_amount(r) > ATTITUDE_RAD):
        k = max(range(i, j + 1), key=lambda n: tilt_amount(rows[n]))
        events.append({
            'kind': 'attitude', 't': round(rows[i][0], 1),
            'dur': round(rows[j][0] - rows[i][0], 1),
            'x': round(rows[k][1], 2), 'y': round(rows[k][2], 2),
            'z': round(rows[k][3], 2),
            'note': 'roll %.0f deg, pitch %.0f deg'
                    % (math.degrees(rows[k][C['roll']]),
                       math.degrees(rows[k][C['pitch']])),
        })

    events.sort(key=lambda e: e['t'])

    speeds = [math.sqrt(r[7] ** 2 + r[8] ** 2 + r[9] ** 2) for r in rows]
    travelled = sum(math.dist(rows[i][1:4], rows[i - 1][1:4])
                    for i in range(1, len(rows)))
    done = [l for l in legs if l['reached']]
    given_up = [l for l in legs if not l['reached'] and not l['truncated']]

    step = max(1, len(rows) // 6000)
    # x, y, z, speed, t, yaw - yaw so playback can point the marker
    path = [[round(rows[i][1], 3), round(rows[i][2], 3), round(rows[i][3], 3),
             round(speeds[i], 3), round(rows[i][0], 1),
             round(rows[i][C['yaw']], 3)]
            for i in range(0, len(rows), step)]

    cstep = max(1, len(rows) // 1500)
    series = [[round(rows[i][0], 1), round(rows[i][3], 3),
               round(rows[i][C['gz']], 3)]
              + [round(math.degrees(rows[i][C['b_' + k]]), 1)
                 for k in ('fl', 'fr', 'rl', 'rr')]
              for i in range(0, len(rows), cstep)]

    data = {
        'pool': {k: round(v, 3) for k, v in world['pool'].items()},
        'lanes': world['lanes'], 'cross': world['cross'],
        'pillars': pillars, 'path': path, 'series': series,
        'legs': legs, 'events': events,
        'stats': {
            'duration': round(rows[-1][0], 1),
            'travelled': round(travelled, 1),
            'legs': len(legs),
            'reached': len(done),
            'skipped': len(given_up),
            'cutShort': sum(1 for l in legs if l['truncated'] and not l['reached']),
            'meanLeg': round(sum(l['dur'] for l in done) / len(done), 1) if done else 0.0,
            'meanRatio': round(sum(l['ratio'] for l in done) / len(done), 2) if done else 0.0,
            'meanAccuracy': round(sum(l['accuracy'] for l in done) / len(done), 2) if done else 0.0,
            'minClearance': round(min(clear), 2),
            'hullHalfWidth': VEHICLE_HALF_W,
            'depthMin': round(min(r[3] for r in rows), 2),
            'depthMax': round(max(r[3] for r in rows), 2),
            'meanSpeed': round(sum(speeds) / len(speeds), 3),
            'maxSpeed': round(max(speeds), 3),
            'satPercent': round(100.0 * sum(
                1 for r in rows if peak_thrust(r) >= SAT_THRUST_N) / len(rows), 1),
        },
    }

    # NaN is valid Python but NOT valid JSON: JSON.parse throws on it and the
    # page renders blank. Goal columns are NaN until the first /mission/goal
    # message arrives, so this is not hypothetical.
    def clean(o):
        if isinstance(o, float):
            return None if math.isnan(o) or math.isinf(o) else o
        if isinstance(o, dict):
            return {k: clean(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [clean(v) for v in o]
        return o

    data = clean(data)
    tpl = open(TEMPLATE).read()
    dest = os.path.abspath(opts.out)
    with open(dest, 'w') as f:
        f.write(tpl.replace('__DATA__',
                            json.dumps(data, separators=(',', ':'),
                                       allow_nan=False)))

    s = data['stats']
    print('wrote %s (%.0f KB)' % (dest, os.path.getsize(dest) / 1024))
    print('open it with:  xdg-open %s\n' % dest)
    print('%d legs, %d reached, %d given up on%s'
          % (s['legs'], s['reached'], s['skipped'],
             ', 1 cut short by the recording ending' if s['cutShort'] else ''))
    print('mean leg %.1f s, path/straight %.2f, arrival %.2f m'
          % (s['meanLeg'], s['meanRatio'], s['meanAccuracy']))
    print('closest to a pillar %.2f m (hull half-width %.2f)'
          % (s['minClearance'], s['hullHalfWidth']))
    print('depth %.2f .. %.2f m, mean speed %.2f m/s, saturated %.1f%% of the time'
          % (s['depthMin'], s['depthMax'], s['meanSpeed'], s['satPercent']))
    print('\n%d events' % len(events))
    for e in events[:20]:
        print('  %-10s t=%7.1fs  %s' % (e['kind'], e['t'], e['note']))


if __name__ == '__main__':
    main()
