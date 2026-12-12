import unittest
from collections import defaultdict
from w9_pathfinding import mapf
from w9_pathfinding.envs import DiagonalMovement, Grid, Graph
from w9_pathfinding.mapf import ReservationTable
from tests.factory import GridFactory

MAPF_ALGORITHMS = [
    {
        "name": "CBS(disjoint_splitting=False)",
        "class": mapf.CBS,
        "params": {"disjoint_splitting": False},
        "optimal": True,
    },
    {
        "name": "CBS(disjoint_splitting=True)",
        "class": mapf.CBS,
        "params": {"disjoint_splitting": True},
        "optimal": True,
    },
    {
        "name": "ICTS(ict_pruning=False)",
        "class": mapf.ICTS,
        "params": {"ict_pruning": False},
        "optimal": True,
    },
    {
        "name": "ICTS(ict_pruning=True)",
        "class": mapf.ICTS,
        "params": {"ict_pruning": True},
        "optimal": True,
    },
    {
        "name": "A*(od=False)",
        "class": mapf.MultiAgentAStar,
        "params": {"operator_decomposition": False},
        "optimal": True,
    },
    {
        "name": "A*(od=True)",
        "class": mapf.MultiAgentAStar,
        "params": {"operator_decomposition": True},
        "optimal": True,
    },
    {"name": "HCA*", "class": mapf.HCAStar, "optimal": False},
    {"name": "WHCA*", "class": mapf.WHCAStar, "optimal": False},
    {
        "name": "GCBS(disjoint_splitting=False)",
        "class": mapf.GCBS,
        "params": {"disjoint_splitting": False},
        "optimal": False,
    },
    {
        "name": "GCBS(disjoint_splitting=True)",
        "class": mapf.GCBS,
        "params": {"disjoint_splitting": True},
        "optimal": False,
    },
]


def check_paths(graph, paths):
    if not paths:
        return True

    longest_path = max(len(path) for path in paths)

    time = 0
    while time < longest_path:
        positions = defaultdict(list)
        for agent_id, path in enumerate(paths):
            p = path[time] if time < len(path) else path[-1]
            positions[p].append(agent_id)

        if not positions:
            break

        for p, agent_ids in positions.items():
            if len(agent_ids) > 1:
                print(f"Collision at {time}: node = {p}, agents = {agent_ids}")
                return False

        if graph.edge_collision and time > 0:
            edges = defaultdict(list)
            for agent_id, path in enumerate(paths):
                if time < len(path):
                    p1, p2 = path[time - 1], path[time]
                    if p1 == p2:
                        continue
                    edges[(p1, p2)].append(agent_id)
                    edges[(p2, p1)].append(agent_id)

            for edge, agent_ids in edges.items():
                if len(agent_ids) > 1:
                    print(f"Collision at {time}: edge = {edge}, agents = {agent_ids}")
                    return False

        time += 1

    return True


class TestGraphMAPF(unittest.TestCase):
    """
    pytest tests/mapf/test_mapf.py::TestGraphMAPF
    """

    def test_without_self_loops(self):
        graph = Graph(5, edges=[[0, 2], [1, 2], [2, 3], [2, 4]])
        starts = [0, 1]
        goals = [3, 4]

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(len(paths), 0, msg=paths)

    def test_with_self_loops(self):
        graph = Graph(5, edges=[[0, 2], [1, 2], [2, 3], [2, 4]])
        # Allow waits at the starts and goals.
        graph.add_edges([[0, 0, 0.5], [1, 1, 1], [3, 3, 1], [4, 4, 1]])
        starts = [0, 1]
        goals = [3, 4]

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(len(paths), 2)

                if a["optimal"]:
                    # Optimal algorithms should find the optimal solution
                    self.assertEqual(paths[0], [0, 0, 2, 3])
                    self.assertEqual(paths[1], [1, 2, 4])
                else:
                    # The others should find some solution
                    self.assertIn(
                        paths, ([[0, 0, 2, 3], [1, 2, 4]], [[0, 2, 3], [1, 1, 2, 4]])
                    )

    def test_2(self):
        graph = Graph(3, edges=[[0, 1], [1, 2], [2, 0]])
        starts = [1, 0]
        goals = [1, 2]

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(len(paths), 2)
                self.assertEqual(paths[0], [1, 2, 0, 1])
                self.assertEqual(paths[1], [0, 1, 2])

    def test_3(self):
        graph = Graph(4, edges=[[0, 1], [1, 2], [2, 3], [3, 0]])
        starts = [1, 2, 3]
        goals = [0, 2, 3]

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](graph).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(len(paths), 3)
                self.assertEqual(
                    paths, [[1, 2, 3, 0], [2, 3, 0, 1, 2], [3, 0, 1, 2, 3]]
                )



class TestGridMAPF(unittest.TestCase):
    """
    pytest tests/mapf/test_grid_mapf.py::TestGridMAPF
    """

    def test_switch_env(self):
        graph_factory = GridFactory(width=4, height=4)

        g1 = graph_factory()
        g2 = graph_factory()

        finder = mapf.CBS(env=g1)
        with self.assertRaises(AttributeError):
            finder.env = g2  # error: the attribute 'env' is read-only

    def test_without_agents(self):
        grid = Grid(width=5, height=5)

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf([], [], **a.get("params", {}))
                self.assertEqual(paths, [])

    def test_with_grid(self):
        """
        + -  -  - +
        | #  s1 # |
        | s2    g1|
        | #  g2 # |
        + -  -  - +
        """
        grid = Grid([[-1, 1, -1], [1, 1, 1], [-1, 1, -1]])
        starts = [(1, 0), (0, 1)]
        goals = [(2, 1), (1, 2)]

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(starts, goals, **a.get("params", {}))

                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 4)
                    self.assertEqual(path[-1], goal)

    def test_edge_collision(self):
        """
        + -  -  -  - +
        | s1 g2 g1 s2|
        | #        # |
        + -  -  -  - +
        """
        grid = Grid([[1, 1, 1, 1], [-1, 1, 1, -1]], edge_collision=True)
        starts = [(0, 0), (3, 0)]
        goals = [(2, 0), (1, 0)]

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(starts, goals, **a.get("params", {}))

                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 5)
                    self.assertEqual(path[-1], goal)

    def test_grid_with_dynamic_obstacles(self):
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

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(len(paths), len(starts))
                self.assertTrue(check_paths(grid, paths + [reserved_path]))
                if a["optimal"]:
                    for path, goal in zip(paths, goals):
                        self.assertLessEqual(len(path), 6)
                        self.assertEqual(path[-1], goal)

    def test_diagonal_with_permanent_reservation(self):
        grid = Grid(
            [[1, 1, -1], [-1, 1, 1]],
            diagonal_movement=DiagonalMovement.if_at_most_one_obstacle,
        )
        starts = [(2, 1)]
        goals = [(0, 0)]

        rt = ReservationTable(grid)
        rt.add_vertex_constraint(0, (1, 0), permanent=True)

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [[(2, 1), (1, 1), (0, 0)]])

    def test_grid_with_dynamic_obstacles_that_block_the_path(self):
        grid = Grid(width=4, height=2, edge_collision=True)
        starts = [(0, 0), (3, 1)]
        goals = [(3, 0), (0, 1)]
        reserved_paths = [[(1, 0), (2, 0), (3, 0)], [(1, 1), (2, 1), (3, 1)]]

        rt = ReservationTable(grid)
        for path in reserved_paths:
            rt.add_path(path, reserve_destination=True)

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, reservation_table=rt, **a.get("params", {})
                )
                self.assertEqual(paths, [])

    def test_grid_with_dynamic_obstacles_that_moves_through(self):
        grid = Grid(width=4, height=4, edge_collision=True)
        start = (2, 1)
        goal = start
        reserved_path = [(0, 1), (1, 1), (2, 1), (3, 1)]

        rt = ReservationTable(grid)
        rt.add_path(reserved_path, reserve_destination=True)

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    [start], [goal], reservation_table=rt, **a.get("params", {})
                )
                self.assertGreater(len(paths[0]), 2)
                self.assertTrue(check_paths(grid, paths + [reserved_path]))

    def test_max_length(self):
        grid = Grid(width=5, height=5, edge_collision=True)
        starts = [(0, 0)]
        goals = [(4, 0)]

        for a in MAPF_ALGORITHMS:
            for d in range(8):
                with self.subTest(f"{a['name']}(max_length={d})"):
                    paths = a["class"](grid).mapf(starts, goals, max_length=d)
                    if d < 4:
                        self.assertEqual(len(paths), 0)
                    else:
                        self.assertEqual(len(paths), 1)
                        self.assertEqual(len(paths[0]), 5)
                        self.assertEqual(paths[0][-1], goals[0])

    def test_two_agents_with_the_same_goal(self):
        grid = Grid([[1, -1, 1], [1, 1, 1], [-1, 1, -1]])
        starts = [(0, 0), (2, 0)]
        goals = [(1, 1), (1, 1)]

        for a in MAPF_ALGORITHMS:
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(starts, goals, **a.get("params", {}))
                self.assertEqual(paths, [])

    def test_edge_collision(self):
        """
        + -  -  -  -  -  -  - +
        | s1 g2          g1 s2|
        | #  #  #     #  #  # |
        + -  -  -  -  -  -  - +
        """
        grid = Grid(
            [[1, 1, 1, 1, 1, 1, 1], [-1, -1, -1, 1, -1, -1, -1]],
            edge_collision=True,
        )
        starts = [(0, 0), (6, 0)]
        goals = [(5, 0), (1, 0)]

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(starts, goals, **a.get("params", {}))

                self.assertEqual(len(paths), 2)
                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 8)
                    self.assertEqual(path[-1], goal)

    def test_edge_collision_2(self):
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

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )

                self.assertEqual(len(paths), 2)
                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 8)
                    self.assertEqual(path[-1], goal)

    def test_edge_collision_3(self):
        """
        + -  -  -  -  -  - +
        | s1 g2 g1 s2      |
        | #  #  #  #     # |
        + -  -  -  -  -  - +
        """
        grid = Grid(
            [[1, 1, 1, 1, 1, 1], [-1, -1, -1, -1, 1, -1]],
            edge_collision=True,
        )
        starts = [(0, 0), (3, 0)]
        goals = [(2, 0), (1, 0)]

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )
                self.assertEqual(len(paths), 2)
                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 9)
                    self.assertEqual(path[-1], goal)

    def test_with_three_agents(self):
        """
        + -  -  -  +
        |          |
        | #        |
        + -  -  -  +
        """
        grid = Grid([[1, 1, 1], [-1, 1, 1]], edge_collision=True)
        starts, goals = ((2, 0), (0, 0), (1, 0)), ((0, 0), (2, 1), (1, 1))

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
            with self.subTest(a["name"]):
                paths = a["class"](grid).mapf(
                    starts, goals, max_time=10, **a.get("params", {})
                )

                self.assertEqual(len(paths), 3)
                self.assertTrue(check_paths(grid, paths))
                for path, goal in zip(paths, goals):
                    self.assertLessEqual(len(path), 5)
                    self.assertEqual(path[-1], goal)

    def test_optimal(self):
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

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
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

    def test_optimal_2(self):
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

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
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

    def test_optimal_3(self):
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

        for a in MAPF_ALGORITHMS:
            if not a["optimal"]:
                continue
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


class TestSeed(unittest.TestCase):
    """
    pytest tests/mapf/test_grid_mapf.py::TestSeed
    """

    ALGORITHMS = [
        {
            "name": "CBS(disjoint_splitting=True)",
            "class": mapf.CBS,
            "params": {"disjoint_splitting": True},
        },
        {
            "name": "GCBS(disjoint_splitting=True)",
            "class": mapf.GCBS,
            "params": {"disjoint_splitting": True},
        },
        {"name": "PIBT", "class": mapf.PIBT},
    ]

    def test_seed(self):
        """
        + -  -  -  -  -  - +
        |    s1    #  #  # |
        | s2       #     g1|
        |                g2|
        |          #     g3|
        |    s3    #  #  # |
        + -  -  -  -  -  - +
        """
        weights = [
            [1, 1, 1, -1, -1, -1],
            [1, 1, 1, -1, 1, 1],
            [1, 1, 1, 1, 1, 1],
            [1, 1, 1, -1, 1, 1],
            [1, 1, 1, -1, -1, -1],
        ]
        grid = Grid(weights=weights, edge_collision=True)
        starts = [(1, 0), (0, 1), (1, 4)]
        goals = [(5, 1), (5, 2), (5, 3)]

        # This problem has more than 100 optimal solutions.
        # Providing a seed should make the solver's behavior reproducible.

        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):

                def run(seed):
                    planer = a["class"](grid, seed=seed)
                    return (
                        planer.mapf(starts, goals, **a.get("params", {})),
                        planer.mapf(starts, goals, **a.get("params", {})),
                    )

                # Two solvers constructed with the same seed must produce
                # identical sequences of results.
                r11, r12 = run(42)
                r21, r22 = run(42)
                self.assertEqual(r11, r21)
                self.assertEqual(r12, r22)

                # Resetting the seed should restore the initial RNG state.
                planer = a["class"](grid, seed=10)
                r1 = planer.mapf(starts, goals, **a.get("params", {}))

                planer.set_seed(10)
                r2 = planer.mapf(starts, goals, **a.get("params", {}))

                self.assertEqual(r1, r2)
