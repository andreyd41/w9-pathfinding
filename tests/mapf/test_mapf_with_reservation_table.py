import unittest
from w9_pathfinding import mapf
from w9_pathfinding.mapf import ReservationTable
from w9_pathfinding.envs import Graph, Grid, DiagonalMovement
from tests.mapf.utils import check_paths


class Test(unittest.TestCase):
    """
    pytest tests/mapf/test_mapf_with_reservation_table.py::Test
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
    ]

    def test_graph_agent_waits_for_reserved_node(self):
        graph = Graph(3, edges=[(0, 0), (0, 1), (1, 2)])
        rt = ReservationTable(graph)
        rt.add_vertex_constraint(time=1, node=1)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(
                    [0], [2], reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [[0, 0, 1, 2]])

    def test_graph_agent_waits_for_reserved_edge(self):
        graph = Graph(3, edges=[(0, 1), (1, 1), (1, 2)], edge_collision=True)
        rt = ReservationTable(graph)
        rt.add_edge_constraint(time=1, n1=1, n2=2)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(
                    [0], [2], reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [[0, 1, 1, 2]])

    def test_grid_agents_avoid_oncoming_reserved_path(self):
        """
        + -  -  -  - +
        | s1       g1|
        | s2       g2|
        + -  -  -  - +
        """
        grid = Grid(width=4, height=2, edge_collision=True)
        starts = [(0, 0), (0, 1)]
        goals = [(3, 0), (3, 1)]
        reserved_path = [(3, 0), (2, 0), (1, 0), (0, 0)]

        rt = ReservationTable(grid)
        rt.add_path(reserved_path, reserve_destination=True)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(len(paths), len(starts))
                self.assertTrue(check_paths(grid, paths + [reserved_path]))

    def test_grid_agent_moves_diagonally_around_reserved_cell(self):
        grid = Grid(
            [[1, 1, -1], [-1, 1, 1]],
            diagonal_movement=DiagonalMovement.if_at_most_one_obstacle,
        )
        starts = [(2, 1)]
        goals = [(0, 0)]

        rt = ReservationTable(grid)
        rt.add_vertex_constraint(time=0, node=(1, 0), permanent=True)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [[(2, 1), (1, 1), (0, 0)]])

    def test_grid_no_solution_when_oncoming_paths_block_both_rows(self):
        grid = Grid(width=4, height=2, edge_collision=True)
        starts = [(0, 0)]
        goals = [(3, 0)]
        reserved_paths = [
            [(3, 0), (2, 0), (1, 0), (0, 0)],
            [(3, 1), (2, 1), (1, 1), (0, 1)],
        ]

        rt = ReservationTable(grid)
        for path in reserved_paths:
            rt.add_path(path, reserve_destination=True)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [])

    def test_grid_agent_leaves_goal_to_avoid_reserved_path(self):
        grid = Grid(width=4, height=4, edge_collision=True)
        starts = [(2, 1)]
        goals = starts
        reserved_path = [(0, 1), (1, 1), (2, 1), (3, 1)]

        rt = ReservationTable(grid)
        rt.add_path(reserved_path, reserve_destination=True)

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertGreater(len(paths[0]), 2)
                self.assertTrue(check_paths(grid, paths + [reserved_path]))
