import unittest

from w9_pathfinding import mapf
from w9_pathfinding.envs import Graph, Grid
from tests.mapf.utils import check_paths


class TestMAPF(unittest.TestCase):
    """
    Check behavior shared by all multi-agent pathfinding algorithms.

    pytest tests/mapf/test_mapf.py::TestMAPF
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
        {"name": "HCA*", "class": mapf.HCAStar},
        {"name": "WHCA*", "class": mapf.WHCAStar},
        {
            "name": "GCBS(disjoint_splitting=False)",
            "class": mapf.GCBS,
            "params": {"disjoint_splitting": False},
        },
        {
            "name": "GCBS(disjoint_splitting=True)",
            "class": mapf.GCBS,
            "params": {"disjoint_splitting": True},
        },
        {"name": "PIBT", "class": mapf.PIBT},
        {"name": "LaCAM", "class": mapf.LaCAM},
    ]

    def assert_paths(self, env, starts, goals, expected):
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](env).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(paths, expected)

    def test_without_agents(self):
        grid = Grid(width=3, height=1)
        self.assert_paths(grid, starts=[], goals=[], expected=[])

    def test_single_agent_on_directed_graph(self):
        graph = Graph(3, directed=True, edges=[(0, 1), (1, 2)])
        self.assert_paths(graph, starts=[0], goals=[2], expected=[[0, 1, 2]])

    def test_agents_finish_at_sink_nodes(self):
        graph = Graph(5, edges=[(0, 1), (2, 3), (3, 4)])
        expected = [[0, 1], [2, 3, 4]]
        self.assert_paths(graph, starts=[0, 2], goals=[1, 4], expected=expected)

    def test_agent_follows_another_into_vacated_nodes(self):
        graph = Graph(5, edges=[(0, 1), (1, 2), (2, 3), (3, 4)])
        expected = [[0, 1, 2, 3], [1, 2, 3, 4]]
        self.assert_paths(graph, starts=[0, 1], goals=[3, 4], expected=expected)

    def test_graph_without_self_loops(self):
        graph = Graph(5, edges=[[0, 2], [1, 2], [2, 3], [2, 4]])
        starts = [0, 1]
        goals = [3, 4]

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                if a["class"] in (mapf.PIBT, mapf.LaCAM):
                    # These algorithms allow waiting even without a self-loop.
                    self.assertIn(
                        paths, ([[0, 0, 2, 3], [1, 2, 4]], [[0, 2, 3], [1, 1, 2, 4]])
                    )
                else:
                    self.assertEqual(paths, [])

    def test_graph_with_self_loops(self):
        graph = Graph(5, edges=[[0, 2], [1, 2], [2, 3], [2, 4]])
        # Allow waits at the starts and goals.
        graph.add_edges([[0, 0, 0.5], [1, 1, 1], [3, 3, 1], [4, 4, 1]])
        starts = [0, 1]
        goals = [3, 4]

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertIn(
                    paths, ([[0, 0, 2, 3], [1, 2, 4]], [[0, 2, 3], [1, 1, 2, 4]])
                )

    def test_two_agents_with_the_same_start(self):
        grid = Grid(width=3, height=1)
        starts = [(1, 0), (1, 0)]
        goals = [(0, 0), (2, 0)]
        self.assert_paths(grid, starts, goals, expected=[])

    def test_two_agents_with_the_same_goal(self):
        grid = Grid(width=3, height=1)
        starts = [(0, 0), (2, 0)]
        goals = [(1, 0), (1, 0)]
        self.assert_paths(grid, starts, goals, expected=[])

    def test_edge_collision_in_single_row(self):
        starts = [(0, 0), (2, 0)]
        goals = [(2, 0), (0, 0)]

        for edge_collision in (True, False):
            grid = Grid(width=3, height=1, edge_collision=edge_collision)
            for a in self.ALGORITHMS:
                with self.subTest(a["name"], edge_collision=edge_collision):
                    paths = a["class"](grid).mapf(
                        starts, goals, max_length=3, **a.get("params", {})
                    )
                    if edge_collision:
                        self.assertEqual(paths, [])
                    else:
                        self.assertEqual([path[0] for path in paths], starts)
                        self.assertEqual([path[-1] for path in paths], goals)
                        self.assertTrue(check_paths(grid, paths))

    def test_agents_already_at_their_goals(self):
        grid = Grid(width=3, height=1)
        starts = [(0, 0), (2, 0)]
        self.assert_paths(grid, starts, goals=starts, expected=[[(0, 0)], [(2, 0)]])

    def test_agents_reach_their_goals_at_different_times(self):
        grid = Grid(width=3, height=2)
        starts = [(0, 0), (1, 1)]
        goals = [(2, 0), (2, 1)]
        expected = [[(0, 0), (1, 0), (2, 0)], [(1, 1), (2, 1)]]
        self.assert_paths(grid, starts, goals, expected)

    def test_unreachable_goal(self):
        graph = Graph(3, edges=[(0, 1)])
        self.assert_paths(graph, starts=[0], goals=[2], expected=[])

    def test_solver_reuse_after_graph_edits(self):
        starts, goals = [0], [2]
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                graph = Graph(3, directed=True, edges=[(0, 1)])
                solver = a["class"](graph)
                params = a.get("params", {})
                self.assertEqual(solver.mapf(starts, goals, **params), [])

                graph.add_edges([(1, 2)])
                self.assertEqual(solver.mapf(starts, goals, **params), [[0, 1, 2]])

                graph.reverse(inplace=True)
                self.assertEqual(solver.mapf(starts, goals, **params), [])

    def test_solver_reuse_after_grid_edits(self):
        start, obstacle, goal = (0, 0), (1, 0), (2, 0)
        starts, goals = [start], [goal]
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                grid = Grid([[1, -1, 1]])
                solver = a["class"](grid)
                params = a.get("params", {})
                self.assertEqual(solver.mapf(starts, goals, **params), [])

                grid.remove_obstacle(obstacle)
                self.assertEqual(
                    solver.mapf(starts, goals, **params), [[start, obstacle, goal]]
                )

                grid.add_obstacle(obstacle)
                self.assertEqual(solver.mapf(starts, goals, **params), [])

    def test_solver_reuse_after_timeout(self):
        # CBS and GCBS check the timeout only after finding a conflict.
        grid = Grid(width=3, height=1, edge_collision=False)
        starts = [(0, 0), (2, 0)]
        goals = [(2, 0), (0, 0)]

        for a in self.ALGORITHMS:
            if a["class"] in (mapf.HCAStar, mapf.WHCAStar, mapf.PIBT):
                continue  # These algorithms have no max_time parameter.
            with self.subTest(a["name"]):
                solver = a["class"](grid)
                params = a.get("params", {})
                with self.assertRaisesRegex(RuntimeError, "Timeout"):
                    solver.mapf(starts, goals, max_time=0, **params)

                paths = solver.mapf(starts, goals, **params)
                self.assertEqual([path[-1] for path in paths], goals)
                self.assertTrue(check_paths(grid, paths))

    def test_mismatched_start_and_goal_counts(self):
        graph = Graph(2)
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]), self.assertRaises(ValueError):
                a["class"](graph).mapf([0], [], **a.get("params", {}))

    def test_invalid_node(self):
        graph = Graph(2)
        for a in self.ALGORITHMS:
            for start, goal in [(2, 0), (0, 2)]:
                with self.subTest(a["name"], start=start, goal=goal):
                    with self.assertRaises(ValueError):
                        a["class"](graph).mapf([start], [goal], **a.get("params", {}))

    def test_env_is_read_only(self):
        grid = Grid(width=2, height=1)
        other_grid = Grid(width=3, height=1)
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                solver = a["class"](grid)
                with self.assertRaises(AttributeError):
                    solver.env = other_grid

    def test_max_length(self):
        grid = Grid(width=5, height=5, edge_collision=True)
        starts = [(0, 0)]
        goals = [(4, 0)]

        for a in self.ALGORITHMS:
            for d in range(8):
                with self.subTest(a["name"], max_length=d):
                    paths = a["class"](grid).mapf(
                        starts, goals, max_length=d, **a.get("params", {})
                    )
                    if d < 4:
                        self.assertEqual(paths, [])
                    else:
                        self.assertEqual(paths, [[(x, 0) for x in range(5)]])

    def test_waits_with_pauses_disabled(self):
        # Both agents need the center cell, so one must wait a step.
        # PIBT and LaCAM allow waiting even when the grid disables pauses.
        grid = Grid(
            [[-1, 1, -1], [1, 1, 1], [-1, 1, -1]],
            pause_weights=[[-1] * 3 for _ in range(3)],
            edge_collision=True,
        )
        starts = [(1, 0), (0, 1)]
        goals = [(2, 1), (1, 2)]

        for algorithm in (mapf.PIBT, mapf.LaCAM):
            with self.subTest(algorithm.__name__):
                paths = algorithm(grid).mapf(starts, goals, max_length=3)
                self.assertEqual([path[-1] for path in paths], goals)
                self.assertEqual(sorted(len(path) for path in paths), [3, 4])
                self.assertTrue(check_paths(grid, paths))
