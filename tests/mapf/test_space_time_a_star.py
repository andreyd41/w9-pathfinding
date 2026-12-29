import unittest

from w9_pathfinding.envs import Grid, Grid3D, HexGrid, Graph, DiagonalMovement
from w9_pathfinding.mapf import SpaceTimeAStar, ReservationTable, HCAStar, ICTS


class TestSpaceTimeAStar(unittest.TestCase):
    """
    pytest tests/mapf/test_space_time_a_star.py::TestSpaceTimeAStar
    """

    def test_reuse_after_grid_edits(self):
        grid = Grid([[1, -1, 1]])
        start, goal = (0, 0), (2, 0)
        planner = SpaceTimeAStar(grid)
        self.assertEqual(planner.find_path(start, goal), [])

        grid.remove_obstacle((1, 0))
        self.assertEqual(planner.find_path(start, goal), [start, (1, 0), goal])

        grid.add_obstacle((1, 0))
        self.assertEqual(planner.find_path(start, goal), [])

    def test_reuse_after_graph_edits(self):
        graph = Graph(2, directed=True)
        planner = SpaceTimeAStar(graph)
        self.assertEqual(planner.find_path(0, 1), [])

        graph.add_edges([(0, 1)])
        self.assertEqual(planner.find_path(0, 1), [0, 1])

        graph.reverse(inplace=True)
        self.assertEqual(planner.find_path(0, 1), [])

    def test_future_permanent_goal_reservation(self):
        grid = Grid(width=2, height=1)
        goal = (1, 0)
        rt = ReservationTable(grid)
        rt.add_vertex_constraint(time=3, node=goal, permanent=True)
        planner = SpaceTimeAStar(grid)

        for start in ((0, 0), goal):
            with self.subTest(start=start):
                self.assertEqual(planner.find_path(start, goal, reservation_table=rt), [])

        self.assertEqual(
            planner.find_path_with_length_limit(
                (0, 0), goal, max_length=6, stay_at_goal=False, reservation_table=rt
            ),
            [(0, 0), goal],
        )
        self.assertEqual(
            planner.find_path_with_exact_length((0, 0), goal, length=1, reservation_table=rt),
            [(0, 0), goal],
        )
        self.assertEqual(
            planner.find_path_with_exact_length((0, 0), goal, length=3, reservation_table=rt),
            [],
        )

    def test_goal_safety_with_other_reservations(self):
        grid = Grid(width=2, height=1)
        start, goal = (0, 0), (1, 0)
        planner = SpaceTimeAStar(grid)
        rt = ReservationTable(grid)
        rt.add_vertex_constraint(time=3, node=start, permanent=True)
        self.assertEqual(planner.find_path(start, goal, reservation_table=rt), [start, goal])

        rt = ReservationTable(grid)
        rt.add_vertex_constraint(time=3, node=goal)
        path = planner.find_path(start, goal, reservation_table=rt)
        self.assertEqual(len(path), 5)
        self.assertEqual(path[-1], goal)
        self.assertFalse(any(rt.is_reserved(t, n) for t, n in enumerate(path)))

    def test_depth_limit_with_future_permanent_goal_reservation(self):
        grid = Grid(width=2, height=1)
        goal = (1, 0)
        rt = ReservationTable(grid)
        rt.add_vertex_constraint(time=3, node=goal, permanent=True)
        planner = SpaceTimeAStar(grid)

        for start in ((0, 0), goal):
            for depth in (0, 2, 4):
                with self.subTest(start=start, depth=depth):
                    path = planner.find_path_with_depth_limit(
                        start, goal, search_depth=depth, reservation_table=rt
                    )
                    self.assertEqual(len(path), depth + 1)
                    self.assertTrue(grid.is_valid_path(path))
                    self.assertFalse(any(rt.is_reserved(t, n) for t, n in enumerate(path)))

        self.assertEqual(
            planner.find_path_with_depth_limit(
                (0, 0), goal, search_depth=4, stay_at_goal=False, reservation_table=rt
            ),
            [(0, 0), goal],
        )

    def test_with_directed_graph(self):
        graph = Graph(3, edges=[[0, 0], [0, 1], [1, 2]])
        rt = ReservationTable(graph)
        rt.add_path([1, 1, 1])

        a = SpaceTimeAStar(graph)
        path = a.find_path(0, 2, reservation_table=rt)
        self.assertListEqual(path, [0, 0, 0, 1, 2])

    def test_with_directed_weighted_graph(self):
        graph = Graph(5, edges=[[0, 1, 100], [0, 4, 1], [1, 2, 100], [2, 3, 100]])

        a = SpaceTimeAStar(graph)
        path = a.find_path(0, 3)
        self.assertListEqual(path, [0, 1, 2, 3])

    def test_with_grid(self):
        weights = [[1, 1, 1], [1, 1, 1]]
        grid = Grid(weights=weights)
        rt = ReservationTable(grid)
        rt.add_path([(1, 0), (1, 0), (1, 0), (1, 0)])

        a = SpaceTimeAStar(grid)
        path = a.find_path((0, 0), (2, 0), reservation_table=rt)
        self.assertListEqual(path, [(0, 0), (0, 1), (1, 1), (2, 1), (2, 0)])

    def test_3x4_with_two_agents(self):
        """
        + -  -  -  - +
        | s        # |
        |    #     # |
        |       e2 e1|
        + -  -  -  - +
        """
        weights = [[1, 2, 0.9, -1], [1, -1, 0.9, -1], [1, 1, 1, 1]]
        grid = Grid(weights=weights, diagonal_movement=DiagonalMovement.never)

        a = SpaceTimeAStar(grid)

        path1 = a.find_path((0, 0), (3, 2))
        self.assertListEqual(path1, [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2), (3, 2)])

        rt = ReservationTable(grid)
        rt.add_path(path1)

        grid.pause_weights = 5
        path2 = a.find_path((0, 0), (2, 2), reservation_table=rt)
        self.assertListEqual(
            path2, [(0, 0), (1, 0), (2, 0), (2, 1), (2, 0), (2, 1), (2, 2)]
        )

        grid.pause_weights = 0.1
        path2 = a.find_path((0, 0), (2, 2), reservation_table=rt)
        self.assertListEqual(path2, [(0, 0), (0, 0), (0, 1), (0, 2), (1, 2), (2, 2)])

    def test_search_depth(self):
        grid = Grid(width=5, height=5)
        start, end = (0, 0), (4, 0)

        a = SpaceTimeAStar(grid)
        for d in range(8):
            with self.subTest(f"search_depth={d}"):
                path = a.find_path_with_depth_limit(start, end, search_depth=d)
                path = path[1:]  # ignore start
                self.assertEqual(len(path), min(d, 4))

    def test_search_depth_with_dynamic_obstacles(self):
        grid = Grid(width=4, height=4, edge_collision=True)
        start, end = (0, 0), (3, 0)

        rt = ReservationTable(grid)
        obstacle_path = [(2, 0), (2, 0), (2, 0), (3, 0), (3, 0), (3, 1), (3, 1)]
        rt.add_path(obstacle_path)

        a = SpaceTimeAStar(grid)
        for d in range(8):
            with self.subTest(f"search_depth={d}"):
                path = a.find_path_with_depth_limit(
                    start, end, search_depth=d, reservation_table=rt
                )
                path = path[1:]  # ignore start
                self.assertEqual(len(path), min(d, 5))

    def test_search_depth_2(self):
        """
        + - - - - - - +
        | s x         |
        | # x     #   |
        | x x   #     |
        | x # #     # |
        | x x x   # # |
        |     #     e |
        + - - - - - - +
        """
        weights = [
            [1, 1, 1, 1, 1, 1],
            [-1, 1, 1, 1, -1, 1],
            [1, 1, 1, -1, 1, 1],
            [1, -1, -1, 1, 1, -1],
            [1, 1, 1, 1, -1, -1],
            [1, 1, -1, 1, 1, 1],
        ]
        start, end = (0, 0), (5, 5)

        grid = Grid(weights=weights, diagonal_movement=DiagonalMovement.never)

        a = SpaceTimeAStar(grid)
        path = a.find_path_with_depth_limit(start, end, search_depth=8)
        self.assertEqual(len(path), 9)
        self.assertListEqual(
            path,
            [(0, 0), (1, 0), (1, 1), (1, 2), (0, 2), (0, 3), (0, 4), (1, 4), (2, 4)],
        )

    def test_grid_path_with_exact_length(self):
        """
        + -  -  - +
        | #     # |
        | s     e |
        |         |
        + -  -  - +
        """
        grid = Grid(
            weights=[[-1, 1, -1], [1, 1, 1], [1, 1, 1]],
            pause_weights=[[1, 0.1, 1], [1, 1, 1], [1, 1, 1]],
        )

        a = SpaceTimeAStar(grid)
        path = a.find_path_with_exact_length((0, 1), (2, 1), length=5)

        # The direct path [(0,1), (1,1), (2,1)] has length 3 and cost 2.
        # Extending it naively to length 5 by pausing at (2,1) results in:
        #  - [(0,1), (1,1), (2,1), (2,1), (2,1)] with cost = 5.
        # A better path uses the cheaper pause cost at (1,0), giving:
        #  - [(0,1), (1,1), (1,0), (1,0), (1,1), (2,1)] with cost = 4.1.
        self.assertEqual(path, [(0, 1), (1, 1), (1, 0), (1, 0), (1, 1), (2, 1)])
        self.assertEqual(grid.calculate_cost(path), 4.1)

    def test_graph_path_with_exact_length(self):
        graph = Graph(4, edges=[[0, 1], [1, 2], [1, 3], [3, 1]])

        a = SpaceTimeAStar(graph)

        path = a.find_path_with_exact_length(0, 2, length=2)
        self.assertEqual(path, [0, 1, 2])

        path = a.find_path_with_exact_length(0, 2, length=3)
        self.assertEqual(path, [])

        path = a.find_path_with_exact_length(0, 2, length=4)
        self.assertEqual(path, [0, 1, 3, 1, 2])
