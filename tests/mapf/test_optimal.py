import unittest

from w9_pathfinding import mapf
from w9_pathfinding.envs import Graph, Grid
from tests.mapf.utils import check_paths


class TestOptimal(unittest.TestCase):
    """
    pytest tests/mapf/test_optimal.py::TestOptimal
    """

    ALGORITHMS = [
        {
            "name": "CBS(disjoint_splitting=False)",
            "class": mapf.CBS,
            "params": {"disjoint_splitting": False},
        },
        {
            "name": "CBS(disjoint_splitting=True)",
            "class": mapf.CBS,
            "params": {"disjoint_splitting": True},
        },
        {
            "name": "ICTS(ict_pruning=False)",
            "class": mapf.ICTS,
            "params": {"ict_pruning": False},
        },
        {
            "name": "ICTS(ict_pruning=True)",
            "class": mapf.ICTS,
            "params": {"ict_pruning": True},
        },
        {
            "name": "A*(od=False)",
            "class": mapf.MultiAgentAStar,
            "params": {"operator_decomposition": False},
        },
        {
            "name": "A*(od=True)",
            "class": mapf.MultiAgentAStar,
            "params": {"operator_decomposition": True},
        },
    ]

    def test_agent_waits_at_cheaper_self_loop(self):
        graph = Graph(5, edges=[[0, 2], [1, 2], [2, 3], [2, 4]])
        graph.add_edges([[0, 0, 0.5], [1, 1, 1], [3, 3, 1], [4, 4, 1]])
        starts = [0, 1]
        goals = [3, 4]

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(paths, [[0, 0, 2, 3], [1, 2, 4]])

    def test_agents_pass_each_other_beyond_their_goals(self):
        """
        + -  -  -  -  -  - +
        | s1 s2 g2 g1      |
        | #  #  #  #     # |
        + -  -  -  -  -  - +
        """
        grid = Grid(
            [[1, 1, 1, 1, 1, 1], [-1, -1, -1, -1, 1, -1]],
            edge_collision=True,
        )
        starts = [(0, 0), (1, 0)]
        goals = [(3, 0), (2, 0)]

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )

                self.assertEqual(len(paths), 2)
                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 8)
                    self.assertEqual(path[-1], goal)

    def test_grid_1(self):
        """
        + - - - - +
        |         |
        |     #   |
        |         |
        | # #     |
        + - - - - +
        """
        grid = Grid(
            [
                [1.0, 1.0, 1.0, 1.0],
                [1.0, 1.0, -1.0, 1.0],
                [1.0, 1.0, 1.0, 1.0],
                [-1.0, -1.0, 1.0, 1.0],
            ],
            edge_collision=True,
        )
        starts, goals = ((3, 3), (1, 0), (1, 1)), ((3, 2), (1, 0), (3, 1))

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )
                self.assertEqual(len(paths), 3)
                self.assertTrue(check_paths(grid, paths))

                self.assertListEqual(
                    paths,
                    [
                        [(3, 3), (3, 2)],
                        [(1, 0), (0, 0), (1, 0)],
                        [(1, 1), (1, 0), (2, 0), (3, 0), (3, 1)],
                    ],
                )

    def test_grid_2(self):
        """
        + - - - - +
        |         |
        | #       |
        |       # |
        | #   # # |
        + - - - - +
        """

        grid = Grid(
            [
                [1.0, 1.0, 1.0, 1.0],
                [-1.0, 1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0, -1.0],
                [-1.0, 1.0, -1.0, -1.0],
            ],
            edge_collision=True,
        )
        starts = ((0, 0), (2, 0), (2, 2), (3, 0))
        goals = ((1, 0), (0, 2), (2, 1), (0, 0))

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )
                self.assertEqual(len(paths), 4)
                self.assertTrue(check_paths(grid, paths))

                self.assertListEqual(paths[0], [(0, 0), (0, 0), (1, 0), (1, 1), (1, 0)])
                self.assertListEqual(paths[1], [(2, 0), (1, 0), (1, 1), (1, 2), (0, 2)])
                self.assertListEqual(paths[2], [(2, 2), (2, 1)])
                self.assertIn(
                    paths[3],
                    [
                        [(3, 0), (2, 0), (2, 0), (1, 0), (0, 0)],
                        [(3, 0), (3, 0), (2, 0), (1, 0), (0, 0)],
                    ],
                )

    def test_with_weighted_grid(self):
        grid = Grid(
            [
                [1.089, -1.0, 1.399, 0.613],
                [1.076, -1.0, 0.508, 0.847],
                [0.637, 1.400, 0.790, 0.634],
                [0.51, 1.096, 0.910, 1.006],
            ],
            edge_collision=True,
        )

        starts = ((2, 3), (3, 1), (0, 1))
        goals = ((1, 2), (0, 2), (3, 0))

        for a in self.ALGORITHMS:
            if a["class"] is mapf.ICTS:
                # not optimal in weighted environments
                continue

            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )
                self.assertEqual(len(paths), 3)
                self.assertTrue(check_paths(grid, paths))

                self.assertIn(
                    paths[0],
                    (
                        [(2, 3), (1, 3), (1, 3), (1, 2)],
                        [(2, 3), (2, 3), (1, 3), (1, 2)],
                    ),
                )
                self.assertListEqual(
                    paths[1], [(3, 1), (2, 1), (2, 2), (2, 3), (1, 3), (0, 3), (0, 2)]
                )
                self.assertListEqual(
                    paths[2], [(0, 1), (0, 2), (1, 2), (2, 2), (2, 1), (3, 1), (3, 0)]
                )
