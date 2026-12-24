import unittest
from w9_pathfinding.envs import Graph, Grid
from w9_pathfinding.pf import ResumableBFS, ResumableDijkstra


class TestRS(unittest.TestCase):
    """
    pytest tests/pf/test_resumable_search.py::TestRS
    """

    def test_reuse_after_graph_edits(self):
        def run_search(search, node=1):
            return (search.distance(node), search.find_path(node))

        for algorithm in (ResumableBFS, ResumableDijkstra):
            with self.subTest(algorithm=algorithm):
                graph = Graph(2)
                search = algorithm(graph, 0)

                self.assertEqual(run_search(search), (float("inf"), []))

                graph.add_edges([(0, 1)])
                self.assertEqual(run_search(search), (1, [0, 1]))

                graph.reverse(inplace=True)
                self.assertEqual(run_search(search), (float("inf"), []))

    def test_reuse_after_grid_edits(self):
        start, goal = (0, 0), (2, 0)
        obstacle = (1, 0)

        def run_search(search, node=goal):
            return (search.distance(node), search.find_path(node))

        for algorithm in (ResumableBFS, ResumableDijkstra):
            with self.subTest(algorithm=algorithm):
                grid = Grid([[1, -1, 1]])
                search = algorithm(grid, start)

                self.assertEqual(run_search(search), (float("inf"), []))

                grid.remove_obstacle(obstacle)
                self.assertEqual(run_search(search), (2, [start, obstacle, goal]))

                grid.add_obstacle(obstacle)
                self.assertEqual(run_search(search), (float("inf"), []))

    def test_with_graph(self):
        graph = Graph(4, edges=[(0, 1), (1, 2), (2, 1)])
        inf = float("inf")

        for a in (ResumableBFS, ResumableDijkstra):
            with self.subTest(a.__name__):
                rs = a(graph, 0)
                for n, ans in [(0, 0), (1, 1), (2, 2), (3, inf)]:
                    self.assertEqual(rs.distance(n), ans)

                rs.start_node = 2
                for n, ans in [(0, inf), (1, 1), (2, 0), (3, inf)]:
                    self.assertEqual(rs.distance(n), ans)

    def test_with_grid(self):
        grid = Grid([[1, 1, 1], [-1, -1, 1], [1, 1, 1]])
        inf = float("inf")

        for a in (ResumableBFS, ResumableDijkstra):
            with self.subTest(a.__name__):
                rs = a(grid, (0, 0))
                for n, ans in [((0, 0), 0), ((0, 1), inf), ((0, 2), 6)]:
                    self.assertEqual(rs.distance(n), ans)

                rs.start_node = (2, 1)
                for n, ans in [((0, 0), 3), ((0, 1), inf), ((0, 2), 3)]:
                    self.assertEqual(rs.distance(n), ans)
