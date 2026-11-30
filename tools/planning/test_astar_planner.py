"""Unit tests for astar_planner.py: python tools/planning/test_astar_planner.py
(no Quanser library needed)."""
import itertools
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from astar_planner import RoadGraph, astar

SQUARE = RoadGraph({0: (0, 0), 1: (1, 0), 2: (1, 1), 3: (0, 1)},
                   {(0, 1): 1, (1, 2): 1, (2, 3): 1, (3, 0): 1, (0, 2): 3})


def brute(graph, start, goal):
    """Shortest length over every simple route (and simple loop), independent of A*."""
    best = math.inf
    stack = [(start, 0.0, {start})]
    while stack:
        n, c, seen = stack.pop()
        for m, w in graph.out[n]:
            if m == goal:
                best = min(best, c + w)
            elif m not in seen:
                stack.append((m, c + w, seen | {m}))
    return best


class Tests(unittest.TestCase):
    def test_shortest(self):
        p = astar(SQUARE, 0, 2)
        self.assertEqual((p.nodes, p.length), ([0, 1, 2], 2))

    def test_one_way(self):
        self.assertEqual(astar(SQUARE, 1, 0).nodes, [1, 2, 3, 0])

    def test_loop(self):
        p = astar(SQUARE, 0, 0)
        self.assertEqual((p.nodes, p.length), ([0, 1, 2, 3, 0], 4))

    def test_closed_edge_changes_route(self):
        self.assertEqual(astar(SQUARE.restricted((), [(0, 1)]), 0, 2).nodes, [0, 2])

    def test_no_route(self):
        self.assertIsNone(astar(SQUARE.restricted((), [(3, 0)]), 1, 0))
        self.assertIsNone(astar(SQUARE.restricted((), [(3, 0)]), 0, 0))

    def test_closed_node_rejected(self):
        with self.assertRaises(ValueError):
            astar(SQUARE.restricted([2]), 0, 2)

    def test_random_graphs_against_brute_force(self):
        rng = random.Random(1)
        for _ in range(200):
            pos = {i: (rng.random(), rng.random()) for i in range(7)}
            edges = {(a, b): math.dist(pos[a], pos[b]) * rng.uniform(1, 2)
                     for a, b in itertools.permutations(pos, 2) if rng.random() < 0.3}
            g = RoadGraph(pos, edges)
            for a, b in itertools.product(pos, pos):
                want, got = brute(g, a, b), astar(g, a, b)
                if math.isinf(want):
                    self.assertIsNone(got)
                else:
                    self.assertAlmostEqual(got.length, want)
                    self.assertAlmostEqual(g.length_of(got.nodes), want)


if __name__ == '__main__':
    unittest.main()
