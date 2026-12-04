"""
Unit Tests for Depth-First Search (DFS) Algorithm.
Validates stack traversal, backtrack capability, path reconstruction,
handling of dead ends and cycles, and non-optimal route verification.
"""

import unittest
from algorithms import DFSAlgorithm, BFSAlgorithm
from config import AlgorithmType


class TestDFSAlgorithm(unittest.TestCase):

    def setUp(self):
        # Solvable 7x7 grid with branching dead ends
        self.grid = [
            [0, 0, 0, 0, 0, 0, 0],
            [1, 1, 0, 1, 1, 1, 0],
            [0, 0, 0, 0, 0, 1, 0],
            [0, 1, 1, 1, 0, 1, 0],
            [0, 0, 0, 1, 0, 0, 0],
            [1, 1, 0, 1, 1, 1, 0],
            [0, 0, 0, 0, 0, 0, 0],
        ]
        self.start = (0, 0)
        self.goal = (6, 6)

    def test_dfs_finds_valid_route(self):
        res = DFSAlgorithm.solve(self.grid, self.start, self.goal)
        self.assertTrue(res.success)
        self.assertEqual(res.algorithm, AlgorithmType.DFS)
        self.assertEqual(res.path[0], self.start)
        self.assertEqual(res.path[-1], self.goal)

        # Verify walkability and continuity
        for i in range(len(res.path) - 1):
            p1 = res.path[i]
            p2 = res.path[i + 1]
            dist = abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])
            self.assertEqual(dist, 1)
            self.assertEqual(self.grid[p1[1]][p1[0]], 0)
            self.assertEqual(self.grid[p2[1]][p2[0]], 0)

    def test_dfs_does_not_guarantee_shortest_path(self):
        """
        Construct a topology where DFS gets diverted down a longer branch
        and confirm that DFS path length is greater than or equal to BFS.
        """
        loop_grid = [
            [0, 0, 0, 0, 0],
            [0, 1, 1, 1, 0],
            [0, 1, 1, 1, 0],
            [0, 0, 0, 0, 0],
        ]
        start = (0, 0)
        goal = (4, 0)

        bfs_res = BFSAlgorithm.solve(loop_grid, start, goal)
        dfs_res = DFSAlgorithm.solve(loop_grid, start, goal)

        self.assertTrue(bfs_res.success)
        self.assertTrue(dfs_res.success)
        # BFS must always be <= DFS path length
        self.assertLessEqual(bfs_res.path_length, dfs_res.path_length)

    def test_dfs_unreachable_target(self):
        blocked = [
            [0, 1, 0],
            [1, 1, 0],
            [0, 0, 0]
        ]
        res = DFSAlgorithm.solve(blocked, (0, 0), (2, 0))
        self.assertFalse(res.success)
        self.assertEqual(len(res.path), 0)

    def test_dfs_step_generator(self):
        gen = DFSAlgorithm.step_generator(self.grid, self.start, self.goal)
        steps = list(gen)
        self.assertGreater(len(steps), 0)
        self.assertTrue(steps[-1].is_complete)
        self.assertTrue(steps[-1].success)
        self.assertEqual(steps[-1].final_path[0], self.start)
        self.assertEqual(steps[-1].final_path[-1], self.goal)


if __name__ == "__main__":
    unittest.main()
