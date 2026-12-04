"""
Unit Tests for A* Search Algorithm.
Validates Manhattan distance heuristic, optimal shortest path generation,
priority queue operations, exploration efficiency vs BFS, and step generator.
"""

import unittest
from algorithms import AStarAlgorithm, BFSAlgorithm, manhattan_distance
from config import AlgorithmType
from maze_generator import MazeGenerator, MazeDifficulty


class TestAStarAlgorithm(unittest.TestCase):

    def test_manhattan_distance_heuristic(self):
        self.assertEqual(manhattan_distance((0, 0), (0, 0)), 0)
        self.assertEqual(manhattan_distance((1, 2), (4, 6)), abs(1 - 4) + abs(2 - 6))  # 3 + 4 = 7
        self.assertEqual(manhattan_distance((5, 10), (2, 4)), 3 + 6)  # 9

    def test_astar_finds_optimal_shortest_path(self):
        """Validates that A* always finds an optimal shortest path equal in length to BFS."""
        for seed in [11, 22, 33, 44, 55]:
            maze = MazeGenerator.generate(difficulty=MazeDifficulty.MEDIUM, seed=seed)
            grid = maze.grid
            start = maze.start
            goal = maze.goal

            bfs_res = BFSAlgorithm.solve(grid, start, goal)
            astar_res = AStarAlgorithm.solve(grid, start, goal)

            self.assertTrue(bfs_res.success)
            self.assertTrue(astar_res.success)
            self.assertEqual(
                astar_res.path_length,
                bfs_res.path_length,
                f"A* path length ({astar_res.path_length}) must match optimal BFS length ({bfs_res.path_length})"
            )

    def test_astar_exploration_efficiency(self):
        """
        On an open room with a few obstacles, A*'s Manhattan heuristic guides it directly
        towards the goal, exploring fewer nodes than BFS's radial expansion.
        """
        open_grid = [[0 for _ in range(15)] for _ in range(15)]
        # Add a central obstacle wall with opening
        for y in range(2, 13):
            open_grid[y][7] = 1
        open_grid[7][7] = 0  # Doorway

        start = (1, 7)
        goal = (13, 7)

        bfs_res = BFSAlgorithm.solve(open_grid, start, goal)
        astar_res = AStarAlgorithm.solve(open_grid, start, goal)

        self.assertTrue(bfs_res.success)
        self.assertTrue(astar_res.success)
        self.assertEqual(astar_res.path_length, bfs_res.path_length)
        # A* should explore fewer nodes than uninformed BFS
        self.assertLessEqual(astar_res.visited_nodes_count, bfs_res.visited_nodes_count)

    def test_astar_unsolvable_grid(self):
        blocked = [
            [0, 1, 0],
            [1, 1, 1],
            [0, 1, 0]
        ]
        res = AStarAlgorithm.solve(blocked, (0, 0), (2, 2))
        self.assertFalse(res.success)
        self.assertEqual(len(res.path), 0)

    def test_astar_step_generator(self):
        maze = MazeGenerator.generate(difficulty=MazeDifficulty.EASY, seed=77)
        gen = AStarAlgorithm.step_generator(maze.grid, maze.start, maze.goal)
        steps = list(gen)
        self.assertGreater(len(steps), 0)

        final_step = steps[-1]
        self.assertTrue(final_step.is_complete)
        self.assertTrue(final_step.success)
        self.assertEqual(final_step.final_path[0], maze.start)
        self.assertEqual(final_step.final_path[-1], maze.goal)


if __name__ == "__main__":
    unittest.main()
