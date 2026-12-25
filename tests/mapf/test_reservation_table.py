import unittest
from copy import copy
from w9_pathfinding.envs import Grid
from w9_pathfinding.mapf import ReservationTable


class TestReservationTable(unittest.TestCase):
    """
    pytest tests/mapf/test_reservation_table.py::TestReservationTable
    """

    def test_with_grid(self):
        grid = Grid(width=3, height=3)
        rt = ReservationTable(grid)

        self.assertFalse(rt.is_reserved(2, (0, 1)))
        rt.add_vertex_constraint(2, (0, 1))

        self.assertTrue(rt.is_reserved(2, (0, 1)))

        self.assertFalse(rt.is_edge_reserved(2, (0, 1), (1, 1)))
        rt.add_edge_constraint(2, (0, 1), (1, 1))
        self.assertTrue(rt.is_edge_reserved(2, (0, 1), (1, 1)))

    def test_reserve_permanently(self):
        grid = Grid(width=3, height=3)
        rt = ReservationTable(grid)

        rt.add_vertex_constraint(time=2, node=(0, 1), permanent=True)

        for time, reserved in (
            (0, False),
            (1, False),
            (2, True),
            (3, True),
            (100, True),
        ):
            self.assertEqual(rt.is_reserved(time, (0, 1)), reserved)

    def test_add_path_preserves_earlier_permanent_reservation(self):
        grid = Grid(width=2, height=1)
        rt = ReservationTable(grid)
        goal = (1, 0)
        rt.add_vertex_constraint(time=2, node=goal, permanent=True)
        self.assertTrue(rt.is_reserved(2, goal))

        rt.add_path([(0, 0), goal], start_time=4, reserve_destination=True)
        self.assertTrue(rt.is_reserved(2, goal))

    def test_copy(self):
        grid = Grid(width=3, height=3)
        rt = ReservationTable(grid)

        rt.add_vertex_constraint(time=2, node=(0, 1))

        rt_copy = copy(rt)
        rt_copy.add_vertex_constraint(3, node=(0, 1))

        self.assertEqual(id(rt.env), id(rt_copy.env))

        self.assertTrue(rt.is_reserved(2, (0, 1)))
        self.assertFalse(rt.is_reserved(3, (0, 1)))

        self.assertTrue(rt_copy.is_reserved(2, (0, 1)))
        self.assertTrue(rt_copy.is_reserved(3, (0, 1)))
