"""
astar_planner.py  (PC only)

Offline A* route planner on the SDCS road network: start node + destination node
-> node sequence. Nothing in qcar/ imports this file; it does not change how the
cars drive.

- Graph: directed. Nodes = SDCS map nodes, edges = lane segments, cost = length (m).
- Closed roads come from road_availability.json (a copy of the list on main).
- Heuristic: straight-line distance, never longer than a lane segment, so A* is optimal.
- start == goal means "drive the shortest loop back to start". (Quanser's own
  RoadMap.find_shortest_path is also A*, but it returns None in that case, returns
  waypoints instead of nodes, and has no closed-road list.)

    python tools/planning/astar_planner.py 0 0
    python tools/planning/astar_planner.py 11 11
    python tools/planning/astar_planner.py            # car A and car B from the settings

Quanser's libraries must be importable: ../libraries/python (as for the other tools),
or the folder in the QUANSER_PYTHON environment variable.
"""
import heapq
import json
import math
import os
import sys
from dataclasses import dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
SETTINGS = os.path.join(HERE, 'road_availability.json')


@dataclass
class Plan:
    nodes: list       # node sequence, start ... goal
    length: float     # m
    expanded: int     # nodes taken from the queue and expanded


class RoadGraph:
    def __init__(self, positions, edges):
        """positions: {node: (x, y)}; edges: {(a, b): length in m}."""
        self.positions = dict(positions)
        self.edges = dict(edges)
        self.out = {n: [] for n in self.positions}
        for (a, b), length in self.edges.items():
            if a not in self.positions or b not in self.positions:
                raise ValueError(f'edge {a}->{b} uses an unknown node')
            if not (math.isfinite(length) and length > 0):
                raise ValueError(f'edge {a}->{b} has length {length}')
            self.out[a].append((b, length))

    def straight_line(self, a, b):
        return math.dist(self.positions[a], self.positions[b])

    def restricted(self, closed_nodes=(), closed_edges=()):
        """Copy without the closed nodes (and their edges) and the closed edges."""
        closed_nodes = set(closed_nodes)
        closed_edges = {tuple(e) for e in closed_edges}
        return RoadGraph(
            {n: p for n, p in self.positions.items() if n not in closed_nodes},
            {e: w for e, w in self.edges.items()
             if e not in closed_edges and not closed_nodes.intersection(e)})

    def length_of(self, nodes):
        return sum(self.edges[e] for e in zip(nodes, nodes[1:]))


def astar(graph, start, goal, use_heuristic=True):
    """Shortest route as a Plan, or None if there is none. start == goal gives the
    shortest loop. use_heuristic=False gives Dijkstra."""
    for n in (start, goal):
        if n not in graph.positions:
            raise ValueError(f'node {n} is unknown or closed')
    h = (lambda n: graph.straight_line(n, goal)) if use_heuristic else (lambda n: 0.0)

    # The start is expanded first and is not marked as reached, so that it can be
    # reached again as the goal of a loop.
    g, parent, closed, queue = {}, {}, set(), []

    def expand(n, cost):
        for m, length in graph.out[n]:
            if m in closed or (m == start and start != goal):
                continue
            if cost + length < g.get(m, math.inf):
                g[m] = cost + length
                parent[m] = n
                heapq.heappush(queue, (g[m] + h(m), m))

    expand(start, 0.0)
    expanded = 1
    while queue:
        _, n = heapq.heappop(queue)
        if n == goal:
            nodes = [goal]
            while True:
                nodes.append(parent[nodes[-1]])
                if nodes[-1] == start:
                    return Plan(nodes[::-1], g[goal], expanded)
        if n in closed:
            continue                      # older, longer queue entry
        closed.add(n)
        expanded += 1
        expand(n, g[n])
    return None


def load_settings(path=SETTINGS):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def load_roadmap():
    """Quanser's right-hand-traffic SDCS roadmap (read only)."""
    for p in (os.path.join(HERE, '..', '..', '..', 'libraries', 'python'),
              os.environ.get('QUANSER_PYTHON')):
        if p and os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)
    from hal.products.mats import SDCSRoadMap
    return SDCSRoadMap(leftHandTraffic=False)


def graph_from_roadmap(roadmap):
    index = {id(n): i for i, n in enumerate(roadmap.nodes)}
    positions = {i: (n.pose[0].item(), n.pose[1].item()) for i, n in enumerate(roadmap.nodes)}
    edges = {}
    for e in roadmap.edges:
        if e.length is None:
            continue
        length = e.length.item() if hasattr(e.length, 'item') else float(e.length)
        edges[index[id(e.fromNode)], index[id(e.toNode)]] = length
    return RoadGraph(positions, edges)


def open_graph(full, settings):
    return full.restricted(settings['disabled_nodes'] + settings['inactive_nodes'],
                           settings['disabled_edges'])


def main():
    if len(sys.argv) not in (1, 3):
        sys.exit('usage: astar_planner.py [start goal]')
    settings = load_settings()
    graph = open_graph(graph_from_roadmap(load_roadmap()), settings)
    if len(sys.argv) == 3:
        jobs = {'route': {'start': int(sys.argv[1]), 'goal': int(sys.argv[2])}}
    else:
        jobs = settings['routes']
    for name, r in jobs.items():
        plan = astar(graph, r['start'], r['goal'])
        if plan is None:
            print(f"{name}: no open route {r['start']} -> {r['goal']}")
        else:
            print(f'{name}: {plan.nodes}  {plan.length:.2f} m  ({plan.expanded} nodes expanded)')


if __name__ == '__main__':
    main()
