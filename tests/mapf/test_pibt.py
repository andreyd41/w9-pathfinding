import unittest
from w9_pathfinding.mapf import PIBT, CBS
from w9_pathfinding.envs import Grid, Graph


class TestPIBT(unittest.TestCase):

    def test_without_agents(self):
        grid = Grid(width=5, height=5)

        paths = PIBT(grid).mapf([], [])
        self.assertEqual(paths, [])

    def test_agents_with_the_same_start(self):
        grid = Grid(width=5, height=5)

        paths = PIBT(grid).mapf([(0, 0), (0, 0)], [(1, 0), (0, 1)])
        self.assertEqual(paths, [])

    def test_agents_with_the_same_goal(self):
        grid = Grid(width=5, height=5)

        paths = PIBT(grid).mapf([(1, 0), (0, 1)], [(0, 0), (0, 0)])
        self.assertEqual(paths, [])

    def test_waits_with_pauses_disabled(self):
        grid = Grid(
            [[-1, 1, -1], [1, 1, 1], [-1, 1, -1]],
            pause_weights=[[-1] * 3 for _ in range(3)],
            edge_collision=True,
        )
        starts = [(1, 0), (0, 1)]
        goals = [(2, 1), (1, 2)]

        paths = PIBT(grid).mapf(starts, goals, max_length=3)

        self.assertEqual([path[-1] for path in paths], goals)
        self.assertEqual(sorted(len(path) for path in paths), [3, 4])

    def test_finishes_at_sink_goals(self):
        graph = Graph(5, edges=[[0, 1], [2, 3], [3, 4]])

        paths = PIBT(graph).mapf([0, 2], [1, 4], max_length=2)

        self.assertEqual(paths, [[0, 1], [2, 3, 4]])

    def test_wait_stays_reserved_after_backtracking(self):
        graph = Graph(
            9,
            edges=[
                (0, 1), (1, 7), (0, 3), (3, 4), (4, 7),
                (2, 1), (1, 8), (2, 5), (5, 6), (6, 8),
            ],
        )

        paths = PIBT(graph, seed=0).mapf([0, 1, 2], [7, 1, 8])

        self.assertEqual([path[-1] for path in paths], [7, 1, 8])
        self.assertEqual(paths[1], [1])
        self.assertNotIn(1, paths[0])
        self.assertNotIn(1, paths[2])
