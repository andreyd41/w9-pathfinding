import unittest
from w9_pathfinding import mapf
from w9_pathfinding.envs import Grid


class TestSeed(unittest.TestCase):
    """
    pytest tests/mapf/test_seed.py::TestSeed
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
        {"name": "LaCAM", "class": mapf.LaCAM},
    ]

    def test_invalid_seed(self):
        grid = Grid(width=2, height=1)
        for a in self.ALGORITHMS:
            with self.subTest(a["name"]):
                with self.assertRaises(ValueError):
                    a["class"](grid).set_seed(-1)
                with self.assertRaises(TypeError):
                    a["class"](grid, seed=1.5)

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
