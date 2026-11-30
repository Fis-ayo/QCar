"""
plot_planning.py  (PC only)

Report figures from evaluate_planning.py: road graph with the two A* routes, and
waypoints before / after remove_backward_points.

    python tools/planning/plot_planning.py <output folder>
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from evaluate_planning import run

A, B, GREY, INK, INK2 = '#2a78d6', '#eb6834', '#c3c2b7', '#0b0b0b', '#52514e'
CZ1 = np.array([[0.1671, 0.7156], [0.6671, 0.7156], [0.6671, 1.2156], [0.1671, 1.2156]])
plt.rcParams.update({'font.family': 'Arial', 'font.size': 9, 'axes.spines.top': False,
                     'axes.spines.right': False, 'axes.edgecolor': GREY, 'axes.labelcolor': INK2,
                     'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK})


def save(folder, name):
    plt.savefig(os.path.join(folder, name), dpi=200, bbox_inches='tight', facecolor='white')
    plt.close()


def road_graph(d, folder):
    full, graph, roadmap = d['full'], d['graph'], d['roadmap']
    index = {id(n): i for i, n in enumerate(roadmap.nodes)}
    used = {}
    for name, c in (('car_A', A), ('car_B', B)):
        for e in zip(d['seqs'][name], d['seqs'][name][1:]):
            used[e] = c
    fig, ax = plt.subplots(figsize=(6.5, 6.6))
    for e in roadmap.edges:
        k = index[id(e.fromNode)], index[id(e.toNode)]
        w = np.hstack([e.fromNode.pose[:2], e.waypoints, e.toNode.pose[:2]])
        closed = k not in graph.edges
        c = GREY if closed else used.get(k, INK2)
        lw = 2.4 if k in used else 1.0
        ax.plot(*w, color=c, lw=lw, ls=(0, (3, 2)) if closed else '-', zorder=2 if k in used else 0 if closed else 1)
        if closed:
            continue
        m = int(w.shape[1] * (0.55 if k in used else 0.3))
        ax.annotate('', xy=w[:, m + 1], xytext=w[:, m - 1], zorder=3,
                    arrowprops=dict(arrowstyle='-|>', color=c, lw=lw, mutation_scale=11))
    ax.add_patch(plt.Polygon(CZ1, fc='#f0c24b', ec='none', alpha=.45, zorder=0))
    for x, y in d['crossings']:
        ax.plot(x, y, 'x', ms=8, mew=2, color=INK, zorder=6)
    ax.annotate('central conflict zone\n(CZ1)', (0.55, 0.73), xytext=(1.13, 0.35), fontsize=8,
                color=INK2, ha='center', va='center',
                arrowprops=dict(arrowstyle='-', color=INK2, lw=.8))
    for n, (x, y) in full.positions.items():
        op = n in graph.positions
        ax.plot(x, y, 'o', ms=15, mfc='white', mec=INK2 if op else GREY, mew=1.2, zorder=4)
        ax.text(x, y, str(n), ha='center', va='center', fontsize=8, color=INK if op else '#8d8c85',
                fontweight='bold' if n in (0, 11) else 'normal', zorder=5)
    H = plt.Line2D
    ax.legend(handles=[H([], [], color=A, lw=2.4), H([], [], color=B, lw=2.4),
                       H([], [], color=INK2, lw=1), H([], [], color=GREY, lw=1, ls=(0, (3, 2))),
                       H([], [], color=INK, lw=0, marker='x', ms=7, mew=2)],
              labels=['Car A route (node 0 to 0)', 'Car B route (node 11 to 11)',
                      'other open lane', 'closed', 'routes cross'],
              ncol=3, frameon=False, fontsize=8, loc='lower center', bbox_to_anchor=(.5, 1.0))
    ax.set_aspect('equal')
    ax.set_xlabel('Map x (m)')
    ax.set_ylabel('Map y (m)')
    save(folder, 'f_graph.png')


def waypoints(d, folder):
    raw, kept = d['raw'], d['kept']
    fig, axs = plt.subplots(1, 3, figsize=(7.4, 2.9), gridspec_kw={'width_ratios': [1, 1.15, 1]})
    n16, n18 = d['full'].positions[16], d['full'].positions[18]
    ax = axs[0]
    mm = lambda w: ((w[0] - n16[0]) * 1000, (w[1] - n16[1]) * 1000)
    ax.plot(*mm(raw), color=B, lw=1.2, marker='o', ms=6, label='before')
    ax.plot(*mm(kept), color=A, lw=1.2, marker='o', ms=3, label='after')
    k = [i for i in range(raw.shape[1]) if not (kept == raw[:, [i]]).all(0).any()][0]
    rx, ry = (raw[:, k] - np.array(n16)) * 1000
    ax.annotate('removed point\n(node 16)', (rx, ry), xytext=(5, 13), fontsize=7.5, color=INK2,
                arrowprops=dict(arrowstyle='-', color=INK2, lw=.8))
    ax.set_xlim(-12, 24); ax.set_ylim(-32, 32)
    ax.set_xlabel('x from node 16 (mm)'); ax.set_ylabel('y from node 16 (mm)')
    ax.set_title('a) Waypoints at node 16', loc='left', fontsize=8.5)
    ax = axs[1]
    for w, c, lab in ((raw, B, 'before'), (kept, A, 'after')):
        v = np.diff(w, axis=1)
        s = np.r_[0, np.cumsum(np.hypot(*v))]
        turn = np.degrees(np.abs((np.diff(np.arctan2(v[1], v[0])) + np.pi) % (2 * np.pi) - np.pi))
        ax.plot(s[1:-1], turn, color=c, lw=1.4, zorder=2 if c == B else 3)
    ax.set_xlabel('Distance from node 14 (m)'); ax.set_ylabel('Heading change per step (°)')
    ax.set_ylim(-5, 190); ax.set_title('b) Heading change', loc='left', fontsize=8.5)
    ax = axs[2]
    ax.plot(*kept, color=GREY, lw=3.5, zorder=1)
    t_raw, t_ok = d['traces']['raw'][0], d['traces']['cleaned'][0]
    ax.plot(*t_raw[:len(t_ok)].T, color=B, lw=1.4, zorder=2)
    ax.plot(*t_ok.T, color=A, lw=1.4, ls='--', zorder=3)
    for n, off in ((14, (-.28, 0)), (16, (.12, .1)), (18, (-.42, .12)), (12, (-.42, 0))):
        x, y = d['full'].positions[n]
        ax.plot(x, y, 'o', ms=4, color=INK, zorder=4)
        ax.text(x + off[0], y + off[1], str(n), fontsize=8, va='center')
    ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title('c) Simulated path', loc='left', fontsize=8.5)
    H = plt.Line2D
    fig.legend(handles=[H([], [], color=B, lw=2), H([], [], color=A, lw=2)],
               labels=['before cleanup', 'after cleanup'], ncol=2, frameon=False, fontsize=8.5,
               loc='lower center', bbox_to_anchor=(.5, .97))
    plt.tight_layout()
    save(folder, 'f_wp.png')


if __name__ == '__main__':
    _, data = run()
    road_graph(data, sys.argv[1])
    waypoints(data, sys.argv[1])
