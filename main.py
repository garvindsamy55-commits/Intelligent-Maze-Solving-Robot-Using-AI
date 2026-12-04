"""
Main Application Entry Point.
Intelligent Maze-Solving Robot Using AI.
Integrates 3D Ursina simulation, real-time pathfinding visualization,
autonomous mobile robot navigation, dynamic obstacle avoidance,
live telemetry dashboard, and algorithm performance benchmarking.
"""

import sys
import os
import tempfile
import time
from typing import Optional, List, Tuple, Generator

# Set writable cache directory for Matplotlib
os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "antigravity_mpl"))

from ursina import (
    Ursina,
    window,
    camera,
    mouse,
    held_keys,
    color,
    Vec3,
    destroy,
    invoke,
)

from config import (
    AlgorithmType,
    MazeDifficulty,
    SimulationSpeed,
    RobotState,
    SPEED_PRESETS,
    Colors,
)
from maze_generator import MazeGenerator, MazeData
from algorithms import (
    BFSAlgorithm,
    DFSAlgorithm,
    AStarAlgorithm,
    SearchStep,
    SearchResult,
)
from obstacle_sensor import ObstacleSensor
from robot import Robot3D
from navigation_controller import NavigationController
from visualization import MazeVisualizer3D, CameraController3D
from performance import PerformanceBenchmark
from dashboard import DashboardUI


class IntelligentMazeRobotApp:
    """
    Core Application Orchestrator for the Intelligent Maze-Solving Robot Simulation.
    """

    def __init__(self, headless: bool = False):
        self.headless = headless

        # 1. Initialize Ursina Engine
        self.app = Ursina(
            title="Intelligent Maze-Solving Robot Using AI",
            borderless=False,
            fullscreen=False,
            vsync=True,
            development_mode=False,
            headless=self.headless
        )

        window.color = color.rgba(*Colors.DARK_NAVY_BG)
        window.fps_counter.enabled = True
        window.exit_button.visible = False

        # 2. State & Parameters
        self.difficulty = MazeDifficulty.MEDIUM
        self.algorithm = AlgorithmType.ASTAR
        self.speed = SimulationSpeed.NORMAL
        self.dynamic_obstacle_mode = False

        # Benchmark
        self.benchmark = PerformanceBenchmark(results_dir="results")

        # 3. Virtual Obstacle Sensor
        self.sensor = ObstacleSensor(max_range=8)

        # 4. Generate Initial Maze
        self.maze_data: MazeData = MazeGenerator.generate(self.difficulty)

        # 5. Visualizer & Camera
        self.visualizer = MazeVisualizer3D(on_cell_clicked=self.on_cell_clicked)
        self.camera_ctrl = CameraController3D()

        # Build initial visual maze
        self.visualizer.build_maze(self.maze_data)
        self.camera_ctrl.setup_for_maze(self.maze_data.width, self.maze_data.height)

        # 6. 3D Robot
        ox = (self.maze_data.width - 1) / 2.0
        oz = (self.maze_data.height - 1) / 2.0
        self.robot = Robot3D(maze_origin_offset=(ox, oz))
        self.robot.set_grid_pos_instant(self.maze_data.start[0], self.maze_data.start[1], facing=(0, 1))

        # 7. Navigation Controller
        self.nav_controller = NavigationController(
            maze_data=self.maze_data,
            sensor=self.sensor,
            algorithm=self.algorithm,
            speed=self.speed,
            log_callback=self.on_log_message,
            path_update_callback=self.on_path_updated
        )

        # 8. Dashboard UI Overlay
        self.dashboard = DashboardUI(
            on_generate_maze=self.generate_new_maze,
            on_select_algorithm=self.select_algorithm,
            on_select_difficulty=self.select_difficulty,
            on_select_speed=self.select_speed,
            on_visualize_search=self.start_search_visualization,
            on_start_robot=self.start_robot_navigation,
            on_pause_robot=self.pause_robot_navigation,
            on_resume_robot=self.resume_robot_navigation,
            on_reset=self.reset_simulation,
            on_compare_algorithms=self.compare_all_algorithms,
            on_toggle_dynamic_obstacle=self.toggle_dynamic_obstacle_mode,
            on_change_camera_preset=self.camera_ctrl.set_preset
        )

        # Search visualization generator state
        self.search_generator: Optional[Generator[SearchStep, None, None]] = None
        self.is_search_visualizing = False
        self.search_timer = 0.0
        self.search_start_time = 0.0
        self.search_nodes_count = 0

        # Register Ursina loop callbacks
        self.app.update = self.update
        self.app.input = self.input

    # ========================================================
    # MAZE & SIMULATION MANAGEMENT
    # ========================================================
    def generate_new_maze(self):
        """Generates a fresh randomized solvable maze and resets all systems."""
        self.is_search_visualizing = False
        self.search_generator = None

        self.maze_data = MazeGenerator.generate(self.difficulty)

        # Update visualizer
        self.visualizer.build_maze(self.maze_data)
        self.camera_ctrl.setup_for_maze(self.maze_data.width, self.maze_data.height)

        # Update robot offset & position
        ox = (self.maze_data.width - 1) / 2.0
        oz = (self.maze_data.height - 1) / 2.0
        self.robot.set_origin_offset(ox, oz)
        self.robot.set_grid_pos_instant(self.maze_data.start[0], self.maze_data.start[1], facing=(0, 1))

        # Reset navigation controller
        self.nav_controller.maze_data = self.maze_data
        self.nav_controller.reset(self.maze_data.start)

        self.dashboard.update_robot_status(RobotState.IDLE)
        self.dashboard.update_search_metrics(0.0, 0, 0)
        self.dashboard.add_log_event(
            f"New {self.difficulty.value} maze generated ({self.maze_data.width}x{self.maze_data.height}). "
            f"Walkable: {self.maze_data.walkable_cells_count} | Walls: {self.maze_data.wall_cells_count}"
        )

    def select_algorithm(self, algo: AlgorithmType):
        self.algorithm = algo
        self.nav_controller.set_algorithm(algo)

    def select_difficulty(self, diff: MazeDifficulty):
        if self.difficulty != diff:
            self.difficulty = diff
            self.dashboard.add_log_event(f"Maze difficulty set to {diff.value}. Regenerating maze...")
            self.generate_new_maze()

    def select_speed(self, speed: SimulationSpeed):
        self.speed = speed
        self.nav_controller.set_speed(speed)

    def toggle_dynamic_obstacle_mode(self) -> bool:
        self.dynamic_obstacle_mode = not self.dynamic_obstacle_mode
        if self.dynamic_obstacle_mode:
            self.dashboard.add_log_event("[OBSTACLE MODE] Activated: Click on any maze cell to place/remove dynamic obstacle.")
        else:
            self.dashboard.add_log_event("[OBSTACLE MODE] Deactivated.")
        return self.dynamic_obstacle_mode

    # ========================================================
    # SEARCH VISUALIZATION
    # ========================================================
    def start_search_visualization(self):
        """Begins real-time animated search exploration using generator."""
        self.visualizer.clear_search_visuals()
        self.nav_controller.reset(self.maze_data.start)
        self.robot.set_grid_pos_instant(self.maze_data.start[0], self.maze_data.start[1], facing=(0, 1))

        self.dashboard.update_robot_status(RobotState.SEARCHING)
        self.dashboard.add_log_event(f"Starting real-time {self.algorithm.value} pathfinding search...")

        grid_copy = self.maze_data.copy_grid()
        start = self.maze_data.start
        goal = self.maze_data.goal

        if self.algorithm == AlgorithmType.BFS:
            self.search_generator = BFSAlgorithm.step_generator(grid_copy, start, goal)
        elif self.algorithm == AlgorithmType.DFS:
            self.search_generator = DFSAlgorithm.step_generator(grid_copy, start, goal)
        else:
            self.search_generator = AStarAlgorithm.step_generator(grid_copy, start, goal)

        self.is_search_visualizing = True
        self.search_timer = 0.0
        self.search_start_time = time.perf_counter()
        self.search_nodes_count = 0

    def step_search_visualization(self, dt: float):
        """Steps through search generator according to chosen speed preset."""
        if not self.is_search_visualizing or self.search_generator is None:
            return

        cfg = SPEED_PRESETS[self.speed]
        self.search_timer += dt

        if self.search_timer >= cfg.search_step_delay:
            self.search_timer = 0.0

            # Advance in batches for smooth performance
            for _ in range(cfg.search_batch_size):
                try:
                    step: SearchStep = next(self.search_generator)
                    self.search_nodes_count = len(step.visited_cells)

                    # Update 3D visualization
                    self.visualizer.add_explored_cell(step.current[0], step.current[1])
                    self.visualizer.set_current_examining_cell(step.current[0], step.current[1])

                    if step.is_complete:
                        elapsed_ms = (time.perf_counter() - self.search_start_time) * 1000.0
                        self.is_search_visualizing = False
                        self.search_generator = None
                        self.visualizer.hide_current_examining_cell()

                        if step.success and step.final_path:
                            self.visualizer.show_final_path(step.final_path)
                            self.nav_controller.set_path(step.final_path)
                            self.dashboard.update_robot_status(RobotState.READY)
                            self.dashboard.update_search_metrics(
                                elapsed_ms, self.search_nodes_count, len(step.final_path)
                            )
                            self.dashboard.add_log_event(
                                f"Search completed in {elapsed_ms:.2f} ms! Explored {self.search_nodes_count} nodes. "
                                f"Path length: {len(step.final_path)} steps."
                            )
                        else:
                            self.nav_controller.state = RobotState.BLOCKED
                            self.dashboard.update_robot_status(RobotState.BLOCKED)
                            self.dashboard.update_search_metrics(elapsed_ms, self.search_nodes_count, 0)
                            self.dashboard.add_log_event("[FAILED] Goal unreachable! No valid path exists.")
                        break

                except StopIteration:
                    self.is_search_visualizing = False
                    self.search_generator = None
                    self.visualizer.hide_current_examining_cell()
                    break

    # ========================================================
    # ROBOT NAVIGATION
    # ========================================================
    def start_robot_navigation(self):
        """Starts robot along planned path or calculates path instantly if not ready."""
        if self.is_search_visualizing:
            self.is_search_visualizing = False
            self.search_generator = None
            self.visualizer.hide_current_examining_cell()

        if not self.nav_controller.planned_path:
            # Instant solve to calculate path immediately
            self.dashboard.add_log_event(f"Computing instant path using {self.algorithm.value}...")
            grid_copy = self.maze_data.copy_grid()
            curr = self.nav_controller.current_pos
            goal = self.maze_data.goal

            if self.algorithm == AlgorithmType.BFS:
                res = BFSAlgorithm.solve(grid_copy, curr, goal)
            elif self.algorithm == AlgorithmType.DFS:
                res = DFSAlgorithm.solve(grid_copy, curr, goal)
            else:
                res = AStarAlgorithm.solve(grid_copy, curr, goal)

            if res.success and res.path:
                self.visualizer.show_final_path(res.path)
                self.nav_controller.set_path(res.path)
                self.dashboard.update_search_metrics(
                    res.execution_time_ms, res.visited_nodes_count, res.path_length
                )
            else:
                self.dashboard.add_log_event("[ERROR] Cannot navigate: Destination is blocked.")
                return

        self.nav_controller.start_navigation()
        self.dashboard.update_robot_status(RobotState.MOVING)

    def pause_robot_navigation(self):
        self.nav_controller.pause_navigation()
        self.dashboard.update_robot_status(RobotState.PAUSED)

    def resume_robot_navigation(self):
        self.nav_controller.resume_navigation()
        self.dashboard.update_robot_status(RobotState.MOVING)

    def reset_simulation(self):
        """Resets robot position, clears path visuals, and restores initial state."""
        self.is_search_visualizing = False
        self.search_generator = None
        self.visualizer.clear_search_visuals()
        self.robot.set_grid_pos_instant(self.maze_data.start[0], self.maze_data.start[1], facing=(0, 1))
        self.nav_controller.reset(self.maze_data.start)
        self.dashboard.update_robot_status(RobotState.IDLE)
        self.dashboard.update_search_metrics(0.0, 0, 0)
        self.dashboard.add_log_event("Simulation reset to start.")

    # ========================================================
    # BENCHMARK COMPARISON
    # ========================================================
    def compare_all_algorithms(self):
        """Runs BFS, DFS, and A* on identical maze configuration and displays comparison."""
        self.dashboard.add_log_event("Running comprehensive benchmark comparison (BFS vs DFS vs A*)...")
        results = self.benchmark.run_comparison(self.maze_data)
        csv_path = self.benchmark.export_csv()
        chart_path = self.benchmark.generate_charts()

        self.dashboard.show_comparison_results(results)
        self.dashboard.add_log_event(f"Benchmark chart saved: {os.path.basename(chart_path)}")
        self.dashboard.add_log_event(f"Metrics CSV exported: {os.path.basename(csv_path)}")

    # ========================================================
    # INTERACTION & CALLBACKS
    # ========================================================
    def on_cell_clicked(self, gx: int, gy: int):
        """Handles dynamic obstacle placement when user clicks on a maze cell."""
        if not self.dynamic_obstacle_mode:
            return

        res = self.maze_data.toggle_obstacle(gx, gy)
        if res == 1:
            self.visualizer.set_dynamic_obstacle(gx, gy, is_blocked=True)
            self.dashboard.add_log_event(f"[OBSTACLE PLACED] Dynamic obstacle introduced at ({gx}, {gy}).")
        elif res == 0:
            self.visualizer.set_dynamic_obstacle(gx, gy, is_blocked=False)
            self.dashboard.add_log_event(f"[OBSTACLE REMOVED] Dynamic obstacle removed at ({gx}, {gy}).")

    def on_log_message(self, message: str):
        self.dashboard.add_log_event(message)

    def on_path_updated(self, path: List[Tuple[int, int]]):
        self.visualizer.show_final_path(path)

    # ========================================================
    # MAIN UPDATE LOOP
    # ========================================================
    def update(self):
        dt = getattr(self.app, "dt", 0.016)

        # 1. Camera Input
        self.camera_ctrl.handle_mouse_input(dt)

        # 2. Advance Search Visualization if running
        if self.is_search_visualizing:
            self.step_search_visualization(dt)

        # 3. Advance Robot Navigation & Interpolation
        if self.nav_controller.state == RobotState.MOVING:
            next_step = self.nav_controller.update_step(dt)
            if next_step is not None:
                step_dur = SPEED_PRESETS[self.speed].robot_step_duration
                self.robot.start_move_to(next_step[0], next_step[1], step_dur)

        # Update smooth interpolation
        self.robot.update_lerp(dt)

        # Update follow camera
        if self.camera_ctrl.mode == "FOLLOW":
            self.camera_ctrl.update_follow(self.robot.root.position)

        # 4. Update Sensor Visual Beam
        reading = self.nav_controller.scan_environment()
        self.robot.update_sensor_beam(reading.distance_units, reading.is_immediate_blocked)

        # 5. Telemetry updates on UI
        self.dashboard.update_robot_status(self.nav_controller.state)
        self.dashboard.update_telemetry(
            grid_pos=self.nav_controller.current_pos,
            heading_name=self.robot.get_heading_name(),
            dist_goal=self.nav_controller.get_distance_to_goal(),
            cells_travelled=self.nav_controller.cells_travelled,
            sensor_dist=reading.distance_units,
            sensor_status=reading.status.value,
            is_blocked=reading.is_immediate_blocked
        )

    def input(self, key):
        # Keyboard Shortcuts
        if key == "space":
            if self.nav_controller.state == RobotState.MOVING:
                self.pause_robot_navigation()
            elif self.nav_controller.state == RobotState.PAUSED:
                self.resume_robot_navigation()
            else:
                self.start_robot_navigation()
        elif key == "r":
            self.reset_simulation()
        elif key == "g":
            self.generate_new_maze()
        elif key == "c":
            self.compare_all_algorithms()
        elif key == "v":
            self.start_search_visualization()
        elif key == "o":
            self.dashboard._toggle_dynamic_obstacle_mode()

        # Mouse click handling for dynamic obstacle placement
        if key == "left mouse down" and self.dynamic_obstacle_mode:
            hit = mouse.hovered_entity
            if hit and hasattr(hit, "grid_coord"):
                gx, gy = hit.grid_coord
                self.on_cell_clicked(gx, gy)

    def run(self):
        self.app.run()


if __name__ == "__main__":
    is_headless = "--headless" in sys.argv
    simulation = IntelligentMazeRobotApp(headless=is_headless)
    simulation.run()
