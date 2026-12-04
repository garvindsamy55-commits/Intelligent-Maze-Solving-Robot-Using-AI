"""
Unit Tests for Maze Generator.
Validates grid structure, connectivity, start/goal walkability,
solvability across all difficulty presets, and dynamic obstacle modifications.
"""

import unittest
from config import MazeDifficulty, DIFFICULTY_PRESETS
from maze_generator import MazeGenerator, MazeData
from algorithms import BFSAlgorithm


class TestMazeGenerator(unittest.TestCase):

    def test_dimensions_match_difficulty_presets(self):
        for diff in MazeDifficulty:
            preset = DIFFICULTY_PRESETS[diff]
            maze = MazeGenerator.generate(difficulty=diff, seed=42)
            self.assertEqual(maze.width, preset.width)
            self.assertEqual(maze.height, preset.height)
            self.assertEqual(len(maze.grid), preset.height)
            self.assertEqual(len(maze.grid[0]), preset.width)

    def test_start_and_goal_walkable(self):
        for diff in MazeDifficulty:
            maze = MazeGenerator.generate(difficulty=diff, seed=100)
            sx, sy = maze.start
            gx, gy = maze.goal

            self.assertTrue(maze.is_walkable(sx, sy), f"Start {maze.start} must be walkable")
            self.assertTrue(maze.is_walkable(gx, gy), f"Goal {maze.goal} must be walkable")
            self.assertEqual(maze.grid[sy][sx], 0)
            self.assertEqual(maze.grid[gy][gx], 0)

    def test_outer_boundaries_are_walls(self):
        maze = MazeGenerator.generate(difficulty=MazeDifficulty.MEDIUM, seed=200)
        # Check top and bottom rows
        for x in range(maze.width):
            self.assertEqual(maze.grid[0][x], 1, f"Top boundary at {x} should be wall")
            self.assertEqual(maze.grid[maze.height - 1][x], 1, f"Bottom boundary at {x} should be wall")
        # Check left and right columns
        for y in range(maze.height):
            self.assertEqual(maze.grid[y][0], 1, f"Left boundary at {y} should be wall")
            self.assertEqual(maze.grid[y][maze.width - 1], 1, f"Right boundary at {y} should be wall")

    def test_maze_guaranteed_solvable(self):
        """Validates that a path ALWAYS exists from start to goal in generated mazes."""
        for diff in MazeDifficulty:
            for seed in [1, 7, 42, 99]:
                maze = MazeGenerator.generate(difficulty=diff, seed=seed)
                result = BFSAlgorithm.solve(maze.grid, maze.start, maze.goal)
                self.assertTrue(
                    result.success,
                    f"Generated maze with difficulty {diff.value} and seed {seed} must be solvable!"
                )
                self.assertGreater(len(result.path), 0)
                self.assertEqual(result.path[0], maze.start)
                self.assertEqual(result.path[-1], maze.goal)

    def test_statistics_and_properties(self):
        maze = MazeGenerator.generate(difficulty=MazeDifficulty.EASY, seed=123)
        self.assertEqual(maze.total_cells, maze.width * maze.height)
        self.assertGreater(maze.walkable_cells_count, 0)
        self.assertGreater(maze.wall_cells_count, 0)
        self.assertEqual(maze.walkable_cells_count + maze.wall_cells_count, maze.total_cells)

    def test_dynamic_obstacle_manipulation(self):
        maze = MazeGenerator.generate(difficulty=MazeDifficulty.MEDIUM, seed=555)

        # Cannot block start or goal
        self.assertFalse(maze.add_obstacle(*maze.start))
        self.assertFalse(maze.add_obstacle(*maze.goal))

        # Find an open cell that is neither start nor goal
        target_cell = None
        for y in range(1, maze.height - 1):
            for x in range(1, maze.width - 1):
                if maze.grid[y][x] == 0 and (x, y) != maze.start and (x, y) != maze.goal:
                    target_cell = (x, y)
                    break
            if target_cell:
                break

        self.assertIsNotNone(target_cell)
        tx, ty = target_cell

        # Add obstacle
        added = maze.add_obstacle(tx, ty)
        self.assertTrue(added)
        self.assertFalse(maze.is_walkable(tx, ty))
        self.assertIn(target_cell, maze.dynamic_obstacles)

        # Remove obstacle
        removed = maze.remove_obstacle(tx, ty)
        self.assertTrue(removed)
        self.assertTrue(maze.is_walkable(tx, ty))
        self.assertNotIn(target_cell, maze.dynamic_obstacles)

    def test_one_to_two_paths_from_start_to_goal(self):
        """Validates that exactly 1 to 2 distinct paths exist from start to goal."""
        from config import DIRECTIONS

        def count_simple_paths(grid, width, height, start, goal, limit=5):
            count = 0
            visited = {start}

            def dfs(curr):
                nonlocal count
                if count >= limit:
                    return
                if curr == goal:
                    count += 1
                    return
                for dx, dy in DIRECTIONS:
                    nx, ny = curr[0] + dx, curr[1] + dy
                    if 0 <= nx < width and 0 <= ny < height and grid[ny][nx] == 0:
                        if (nx, ny) not in visited:
                            visited.add((nx, ny))
                            dfs((nx, ny))
                            visited.remove((nx, ny))

            dfs(start)
            return count

        for diff in MazeDifficulty:
            for seed in [1, 2, 3]:
                maze = MazeGenerator.generate(difficulty=diff, seed=seed)
                paths = count_simple_paths(maze.grid, maze.width, maze.height, maze.start, maze.goal)
                self.assertGreaterEqual(paths, 1, f"Must have at least 1 path for {diff} seed {seed}")
                self.assertLessEqual(paths, 2, f"Must have at most 2 paths for {diff} seed {seed}")


if __name__ == "__main__":
    unittest.main()
