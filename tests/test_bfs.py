"""
Unit Tests for Breadth-First Search (BFS) Algorithm.
Validates shortest path optimality, queue-based traversal, parent reconstruction,
failure detection on blocked mazes, and step generator execution.
"""

import unittest
from algorithms import BFSAlgorithm, SearchStep
from config import AlgorithmType


class TestBFSAlgorithm(unittest.TestCase):

    def setUp(self):
        # Known 5x5 test grid:
        # S . . . .
        # # # # # .
        # . . . . .
        # . # # # #
        # . . . . G
        self.grid_known = [
            [0, 0, 0, 0, 0],
            [1, 1, 1, 1, 0],
            [0, 0, 0, 0, 0],
            [0, 1, 1, 1, 1],
            [0, 0, 0, 0, 0],
        ]
        self.start = (0, 0)
        self.goal = (4, 4)

        # Blocked grid (completely walled off goal)
        self.grid_blocked = [
            [0, 0, 1, 0],
            [0, 0, 1, 0],
            [1, 1, 1, 1],
            [0, 0, 0, 0],
        ]

    def test_bfs_shortest_path_guarantee(self):
        # Test on a diamond grid with 2 paths:
        # Path A (short): (0, 1) -> (1, 1) -> (2, 1) -> (3, 1) -> (4, 1) length = 5
        # Path B (long detour): (0, 1) -> (0, 0) -> (1, 0) -> (2, 0) -> (3, 0) -> (4, 0) -> (4, 1) length = 7
        diamond_grid = [
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [1, 1, 1, 1, 1],
        ]
        res = BFSAlgorithm.solve(diamond_grid, (0, 1), (4, 1))
        self.assertTrue(res.success)
        self.assertEqual(res.algorithm, AlgorithmType.BFS)
        # Direct line from (0, 1) to (4, 1) has 5 cells (steps = 4)
        self.assertEqual(res.path_length, 5)
        self.assertEqual(res.path, [(0, 1), (1, 1), (2, 1), (3, 1), (4, 1)])

    def test_bfs_on_known_labyrinth(self):
        res = BFSAlgorithm.solve(self.grid_known, self.start, self.goal)
        self.assertTrue(res.success)
        self.assertEqual(res.path[0], self.start)
        self.assertEqual(res.path[-1], self.goal)

        # Verify all cells in path are valid and walkable
        for x, y in res.path:
            self.assertEqual(self.grid_known[y][x], 0, f"Cell ({x}, {y}) must be open")

        # Verify contiguous orthogonal steps
        for i in range(len(res.path) - 1):
            p1 = res.path[i]
            p2 = res.path[i + 1]
            dist = abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])
            self.assertEqual(dist, 1, f"Steps between {p1} and {p2} must be adjacent")

    def test_bfs_blocked_maze(self):
        res = BFSAlgorithm.solve(self.grid_blocked, (0, 0), (3, 3))
        self.assertFalse(res.success)
        self.assertEqual(len(res.path), 0)
        self.assertEqual(res.path_length, 0)

    def test_bfs_step_generator(self):
        gen = BFSAlgorithm.step_generator(self.grid_known, self.start, self.goal)
        steps = list(gen)
        self.assertGreater(len(steps), 0)

        # Last step should be complete and successful
        final_step = steps[-1]
        self.assertTrue(final_step.is_complete)
        self.assertTrue(final_step.success)
        self.assertEqual(final_step.final_path[0], self.start)
        self.assertEqual(final_step.final_path[-1], self.goal)


if __name__ == "__main__":
    unittest.main()
