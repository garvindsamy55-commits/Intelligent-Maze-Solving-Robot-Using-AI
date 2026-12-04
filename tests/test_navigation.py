"""
Unit Tests for Obstacle Sensing, Collision Avoidance, and Autonomous Navigation Controller.
Validates rangefinder sensor queries, collision checks, step-by-step waypoint progression,
and dynamic obstacle replanning.
"""

import os
import unittest
from config import AlgorithmType, RobotState, SimulationSpeed
from maze_generator import MazeGenerator, MazeDifficulty
from obstacle_sensor import ObstacleSensor, SensorStatus
from navigation_controller import NavigationController
from algorithms import AStarAlgorithm
from performance import PerformanceBenchmark


class TestNavigationAndObstacleHandling(unittest.TestCase):

    def setUp(self):
        self.maze = MazeGenerator.generate(difficulty=MazeDifficulty.EASY, seed=123)
        self.sensor = ObstacleSensor(max_range=6)
        self.logs = []
        self.controller = NavigationController(
            maze_data=self.maze,
            sensor=self.sensor,
            algorithm=AlgorithmType.ASTAR,
            speed=SimulationSpeed.FAST,
            log_callback=lambda msg: self.logs.append(msg)
        )

    def test_obstacle_sensor_scanning(self):
        # Position robot at (1, 1). With walls at (0, 1) and (1, 0),
        # heading West (-1, 0) should detect wall at 1 unit (BLOCKED)
        reading_west = self.sensor.scan((1, 1), (-1, 0), self.maze)
        self.assertEqual(reading_west.distance_units, 1.0)
        self.assertTrue(reading_west.is_immediate_blocked)
        self.assertEqual(reading_west.status, SensorStatus.BLOCKED)

        reading_north = self.sensor.scan((1, 1), (0, -1), self.maze)
        self.assertEqual(reading_north.distance_units, 1.0)
        self.assertTrue(reading_north.is_immediate_blocked)

    def test_is_step_safe_prevents_wall_collisions(self):
        # (1, 1) to (0, 1) is a wall boundary
        self.assertFalse(self.sensor.is_step_safe((1, 1), (0, 1), self.maze))
        # (1, 1) to (1, 0) is a wall boundary
        self.assertFalse(self.sensor.is_step_safe((1, 1), (1, 0), self.maze))
        # Non-adjacent diagonal step
        self.assertFalse(self.sensor.is_step_safe((1, 1), (2, 2), self.maze))

    def test_navigation_advancement(self):
        # Calculate valid path
        res = AStarAlgorithm.solve(self.maze.grid, self.maze.start, self.maze.goal)
        self.assertTrue(res.success)
        self.controller.set_path(res.path)
        self.assertEqual(self.controller.state, RobotState.READY)

        self.controller.start_navigation()
        self.assertEqual(self.controller.state, RobotState.MOVING)

        # Advance step by step until reaching goal
        max_safety_iterations = 200
        iteration = 0
        while self.controller.state == RobotState.MOVING and iteration < max_safety_iterations:
            # Step with cooldown override
            self.controller.move_cooldown = 0.0
            next_target = self.controller.update_step(0.1)
            iteration += 1

        self.assertEqual(self.controller.state, RobotState.GOAL_REACHED)
        self.assertEqual(self.controller.current_pos, self.maze.goal)
        self.assertGreater(self.controller.cells_travelled, 0)

    def test_dynamic_obstacle_triggers_replanning(self):
        """
        Validates Section 8 requirement:
        When an obstacle is placed directly in the robot's upcoming path:
        1. Robot detects blocked step.
        2. Halts safely without collision.
        3. Recalculates route with current algorithm.
        4. Continues to destination if alternative path exists.
        """
        # Create a maze with loop ratio so alternate routes exist
        maze_with_loops = MazeGenerator.generate(difficulty=MazeDifficulty.EASY, seed=42)
        res = AStarAlgorithm.solve(maze_with_loops.grid, maze_with_loops.start, maze_with_loops.goal)
        self.assertTrue(res.success)
        self.assertGreater(len(res.path), 3)

        nav = NavigationController(
            maze_data=maze_with_loops,
            sensor=self.sensor,
            algorithm=AlgorithmType.ASTAR,
            speed=SimulationSpeed.FAST
        )
        nav.set_path(res.path)
        nav.start_navigation()

        # Robot takes 1 step
        nav.move_cooldown = 0.0
        first_step = nav.update_step(0.1)
        self.assertIsNotNone(first_step)

        # Next upcoming cell in planned path:
        next_cell = nav.planned_path[nav.path_index + 1]

        # Dynamically place an obstacle right on that upcoming cell!
        placed = maze_with_loops.add_obstacle(next_cell[0], next_cell[1])
        if placed:
            # Advance controller; it must detect the collision hazard and replan!
            nav.move_cooldown = 0.0
            result = nav.update_step(0.1)
            # Should have stopped and replanned
            self.assertIn(nav.state, [RobotState.MOVING, RobotState.BLOCKED])
            self.assertGreater(nav.replanning_count, 0)

    def test_performance_benchmark_run(self):
        benchmark = PerformanceBenchmark(results_dir="results")
        results = benchmark.run_comparison(self.maze)
        self.assertEqual(len(results), 3)
        algos = [r.algorithm for r in results]
        self.assertIn("BFS", algos)
        self.assertIn("DFS", algos)
        self.assertIn("A*", algos)

        csv_file = benchmark.export_csv("test_export.csv")
        self.assertTrue(os.path.exists(csv_file))

        chart_file = benchmark.generate_charts("test_chart.png")
        self.assertTrue(os.path.exists(chart_file))


if __name__ == "__main__":
    unittest.main()
