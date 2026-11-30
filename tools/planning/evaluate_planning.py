"""
evaluate_planning.py  (PC only)

Offline evaluation of the A* planner and of remove_backward_points. No car data.

    python tools/planning/evaluate_planning.py [output.json]

1. Every start/goal pair on the open road network: A* against Dijkstra and
   Floyd-Warshall, nodes expanded, and how often the shortest route on the full map
   (no closed-road list) would use a closed road.
2. Waypoints for the car A / car B plans and the extended test lap.
3. remove_backward_points on all 552 node-to-node paths.
4. Simulation of the car code's SteeringController on 14 -> 16 -> 18 -> 12, before and
   after the cleanup (kinematic car, exact pose, 0.2 m/s).
"""
import ast
import itertools
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from astar_planner import astar, graph_from_roadmap, load_roadmap, load_settings, open_graph

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
EXTENDED = [0, 2, 4, 14, 16, 18, 12, 0]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def car_code():
    """remove_backward_points, SteeringController and K_stanley, read from the car code."""
    src = open(os.path.join(ROOT, 'qcar', 'vehicle_control.py'), encoding='utf-8').read()
    keep = [n for n in ast.parse(src).body
            if getattr(n, 'name', None) in ('remove_backward_points', 'SteeringController')
            or (isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', None) == 'K_stanley')]
    ns = {'np': np, 'wrap_to_pi': wrap}
    exec(compile(ast.Module(body=keep, type_ignores=[]), 'vehicle_control.py', 'exec'), ns)
    return ns


def floyd(graph):
    """All-pairs shortest lengths; the diagonal is the shortest loop."""
    ids = sorted(graph.positions)
    k_of = {n: i for i, n in enumerate(ids)}
    d = np.full((len(ids), len(ids)), np.inf)
    for (a, b), w in graph.edges.items():
        d[k_of[a], k_of[b]] = w
    for k in range(len(ids)):
        d = np.minimum(d, d[:, [k]] + d[[k], :])
    return {(a, b): d[k_of[a], k_of[b]] for a in ids for b in ids}


def planner_results(full, graph, settings):
    ref = floyd(graph)
    closed = set(full.edges) - set(graph.edges)
    res = dict(pairs=0, routes=0, no_route=[], agree=0, exp_astar=[], exp_dijkstra=[],
               full_map_uses_closed=0)
    for a, b in itertools.product(sorted(graph.positions), repeat=2):
        res['pairs'] += 1
        p, q = astar(graph, a, b), astar(graph, a, b, use_heuristic=False)
        if p is None:
            assert q is None and np.isinf(ref[a, b])
            res['no_route'].append((a, b))
            continue
        assert all(e in graph.edges for e in zip(p.nodes, p.nodes[1:]))
        res['routes'] += 1
        res['agree'] += abs(p.length - q.length) < 1e-9 and abs(p.length - ref[a, b]) < 1e-9
        res['exp_astar'].append(p.expanded)
        res['exp_dijkstra'].append(q.expanded)
        f = astar(full, a, b).nodes
        res['full_map_uses_closed'] += any(e in closed for e in zip(f, f[1:]))
    for k in ('exp_astar', 'exp_dijkstra'):
        res[k] = float(np.mean(res[k]))
    return res


def quanser_agreement(roadmap, full):
    """Largest length difference between our A* and Quanser's find_shortest_path over
    all start != goal pairs on the full map (its waypoints are measured)."""
    diff = []
    for a, b in itertools.permutations(sorted(full.positions), 2):
        wp = roadmap.find_shortest_path(a, b)
        diff.append(abs(np.hypot(*np.diff(wp, axis=1)).sum() - astar(full, a, b).length))
    return dict(pairs=len(diff), max_diff=float(max(diff)))


def backward_steps(wp):
    """Indices i where the step i -> i+1 points more than 90 deg away from i-1 -> i."""
    v = np.diff(wp, axis=1)
    return [i + 1 for i in range(v.shape[1] - 1) if v[:, i] @ v[:, i + 1] <= 0]


def removed_points(wp, kept):
    k = {tuple(p) for p in kept.T}
    return [i for i in range(wp.shape[1]) if tuple(wp[:, i]) not in k]


def point_to_line(p, line):
    """Smallest distance from p to the polyline."""
    a, v = line[:, :-1], np.diff(line, axis=1)
    t = np.clip(((p[:, None] - a) * v).sum(0) / np.maximum((v * v).sum(0), 1e-12), 0, 1)
    return float(np.hypot(*(p[:, None] - (a + t * v))).min())


def cleanup_results(roadmap, clean):
    n = len(roadmap.nodes)
    res = dict(paths=0, with_backward=0, points_removed=0, left=0, max_dist=0.0, max_point_dist=0.0, pairs=[])
    for a, b in itertools.permutations(range(n), 2):
        wp = roadmap.generate_path([a, b])
        if wp is None:
            continue
        res['paths'] += 1
        if backward_steps(wp):
            res['with_backward'] += 1
            res['pairs'].append((a, b))
        kept = clean(wp)
        rem = removed_points(wp, kept)
        res['points_removed'] += len(rem)
        res['left'] += len(backward_steps(kept))
        res['max_point_dist'] = max([res['max_point_dist']] +
                                    [float(np.hypot(*(kept - wp[:, [i]])).min()) for i in rem])
        res['max_dist'] = max([res['max_dist']] + [point_to_line(wp[:, i], kept) for i in rem])
    return res


def crossings(p, q):
    """Points where polylines p and q (2xN) cross, merged within 5 cm."""
    out = []
    for i in range(p.shape[1] - 1):
        a, u = p[:, i], p[:, i + 1] - p[:, i]
        b, v = q[:, :-1], np.diff(q, axis=1)
        den = u[0] * v[1] - u[1] * v[0]
        w = b - a[:, None]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * v[1] - w[1] * v[0]) / den
            s = (w[0] * u[1] - w[1] * u[0]) / den
        for j in np.flatnonzero((t >= 0) & (t <= 1) & (s >= 0) & (s <= 1)):
            x = a + t[j] * u
            if all(np.hypot(*(x - y)) > 0.05 for y in out):
                out.append(x)
    return [tuple(float(c) for c in x) for x in out]


def simulate(code, wp, ref, v=0.2, dt=0.005, wheelbase=0.256, t_end=40.0):
    """Front-axle kinematic bicycle; exact pose fed to the car's SteeringController."""
    ctrl = code['SteeringController'](waypoints=wp, k=code['K_stanley'], cyclic=False)
    p = wp[:, 0].copy()
    d = wp[:, 1] - wp[:, 0]
    th = np.arctan2(d[1], d[0])
    xy, err = [], []
    for _ in range(int(t_end / dt)):
        st = ctrl.update(p, th, v)
        p = p + v * dt * np.array([np.cos(th + st), np.sin(th + st)])
        th = wrap(th + v * dt * np.sin(st) / wheelbase)
        xy.append(p.copy())
        err.append(point_to_line(p, ref))
        if np.hypot(*(p - wp[:, -1])) < 0.02:
            break
    return np.array(xy), np.array(err)


def node_miss(xy, pos):
    return float(np.hypot(*(xy - np.array(pos)).T).min())


def run():
    roadmap, settings, code = load_roadmap(), load_settings(), car_code()
    clean = code['remove_backward_points']
    full = graph_from_roadmap(roadmap)
    graph = open_graph(full, settings)
    out = dict(full=(len(full.positions), len(full.edges)),
               open=(len(graph.positions), len(graph.edges)),
               heuristic_margin=min(w - full.straight_line(*e) for e, w in full.edges.items()),
               planner=planner_results(full, graph, settings),
               quanser=quanser_agreement(roadmap, full), routes={})
    plans = {k: astar(graph, r['start'], r['goal']) for k, r in settings['routes'].items()}
    seqs = {k: p.nodes for k, p in plans.items()}
    seqs['extended'] = EXTENDED
    for k, seq in seqs.items():
        wp = roadmap.generate_path(seq)
        kept = clean(wp)
        out['routes'][k] = dict(
            nodes=seq, astar_length=plans[k].length if k in plans else None,
            expanded=plans[k].expanded if k in plans else None,
            waypoint_length=float(np.hypot(*np.diff(kept, axis=1)).sum()),
            points=wp.shape[1], removed=len(removed_points(wp, kept)),
            backward_before=len(backward_steps(wp)), backward_after=len(backward_steps(kept)),
            max_gap=float(np.hypot(*np.diff(kept, axis=1)).max()),
            closure=float(np.hypot(*(kept[:, 0] - kept[:, -1]))))
    ends = [clean(roadmap.generate_path(seqs[k])) for k in ('car_A', 'car_B')]
    out['crossings'] = crossings(*[np.hstack([w, w[:, :1]]) for w in ends])
    out['cleanup'] = cleanup_results(roadmap, clean)
    raw = roadmap.generate_path([14, 16, 18, 12])
    kept = clean(raw)
    out['sim'] = {}
    traces = {}
    for name, wp in (('raw', raw), ('cleaned', kept)):
        xy, err = simulate(code, wp, kept)
        traces[name] = (xy, err)
        out['sim'][name] = dict(max_off_route=float(err.max()), miss18=node_miss(xy, full.positions[18]),
                                miss12=node_miss(xy, full.positions[12]), seconds=len(xy) * 0.005)
    n = len(traces['cleaned'][0])          # same driving time for both
    out['sim']['raw']['off_route_same_time'] = float(traces['raw'][1][:n].max())
    return out, dict(roadmap=roadmap, full=full, graph=graph, raw=raw, kept=kept, traces=traces,
                     seqs=seqs, clean=clean, crossings=out['crossings'])


if __name__ == '__main__':
    result, _ = run()
    text = json.dumps(result, indent=1, default=float)
    print(text)
    if len(sys.argv) > 1:
        open(sys.argv[1], 'w').write(text)
