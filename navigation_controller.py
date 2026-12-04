"""
Autonomous Navigation Controller.
Coordinates the robot's physical movement along planned paths, queries the
virtual obstacle sensor before each step, and executes dynamic obstacle detection
with automatic route replanning when obstacles block the route.
"""

from typing import List, Tuple, Optional, Callable, Dict
from config import AlgorithmType, RobotState, SimulationSpeed, SPEED_PRESETS
from maze_generator import MazeData
from obstacle_sensor import ObstacleSensor, SensorReading, SensorStatus
from algorithms import BFSAlgorithm, DFSAlgorithm, AStarAlgorithm, SearchResult


class NavigationController:
    """
    High-level autonomous navigation controller for the maze robot.
    Operates as a robust state machine managing safe motion, sensor scanning,
    and adaptive replanning.
    """

    def __init__(
        self,
        maze_data: MazeData,
        sensor: ObstacleSensor,
        algorithm: AlgorithmType = AlgorithmType.ASTAR,
        speed: SimulationSpeed = SimulationSpeed.NORMAL,
        log_callback: Optional[Callable[[str], None]] = None,
        path_update_callback: Optional[Callable[[List[Tuple[int, int]]], None]] = None,
    ):
        self.maze_data = maze_data
        self.sensor = sensor
        self.selected_algorithm = algorithm
        self.speed = speed
        self.log_callback = log_callback
        self.path_update_callback = path_update_callback

        # State
        self.state = RobotState.IDLE
        self.planned_path: List[Tuple[int, int]] = []
        self.path_index: int = 0
        self.current_pos: Tuple[int, int] = maze_data.start
        self.goal_pos: Tuple[int, int] = maze_data.goal
        self.facing_dir: Tuple[int, int] = (0, 1)

        # Performance & telemetry metrics
        self.cells_travelled: int = 0
        self.replanning_count: int = 0
        self.last_sensor_reading: Optional[SensorReading] = None
        self.step_delay: float = SPEED_PRESETS[speed].robot_step_duration

        # Timing
        self.move_cooldown: float = 0.0

    def log(self, message: str):
        if self.log_callback:
            self.log_callback(message)

    def set_algorithm(self, algo: AlgorithmType):
        self.selected_algorithm = algo
        self.log(f"Selected navigation algorithm: {algo.value}")

    def set_speed(self, speed: SimulationSpeed):
        self.speed = speed
        self.step_delay = SPEED_PRESETS[speed].robot_step_duration
        self.log(f"Simulation speed set to {speed.value} (Step time: {self.step_delay:.2f}s)")

    def set_path(self, path: List[Tuple[int, int]]):
        """Sets a newly calculated path for the robot to follow."""
        self.planned_path = list(path)
        self.path_index = 0
        if path:
            self.state = RobotState.READY
            if self.path_update_callback:
                self.path_update_callback(self.planned_path)
            self.log(f"Calculated path with {len(path)} steps using {self.selected_algorithm.value}.")
        else:
            self.state = RobotState.BLOCKED
            self.log("No valid path exists to destination!")

    def start_navigation(self):
        """Begins moving the robot along the planned path."""
        if not self.planned_path:
            self.log("Cannot start: No path has been planned yet.")
            return

        if self.state in (RobotState.READY, RobotState.PAUSED):
            self.state = RobotState.MOVING
            self.log("Robot autonomous navigation initiated.")

    def pause_navigation(self):
        if self.state == RobotState.MOVING:
            self.state = RobotState.PAUSED
            self.log("Simulation paused.")

    def resume_navigation(self):
        if self.state == RobotState.PAUSED:
            self.state = RobotState.MOVING
            self.log("Simulation resumed.")

    def reset(self, start_pos: Optional[Tuple[int, int]] = None):
        """Resets robot to starting position."""
        self.state = RobotState.IDLE
        self.current_pos = start_pos if start_pos is not None else self.maze_data.start
        self.planned_path = []
        self.path_index = 0
        self.cells_travelled = 0
        self.replanning_count = 0
        self.facing_dir = (0, 1)
        self.move_cooldown = 0.0
        self.log("Simulation reset to start position.")

    def get_distance_to_goal(self) -> int:
        """Calculates Manhattan distance from current robot position to goal."""
        return abs(self.current_pos[0] - self.goal_pos[0]) + abs(self.current_pos[1] - self.goal_pos[1])

    def scan_environment(self) -> SensorReading:
        """Performs a real-time sensor sweep in the robot's current heading."""
        reading = self.sensor.scan(self.current_pos, self.facing_dir, self.maze_data)
        self.last_sensor_reading = reading
        return reading

    def update_step(self, dt: float) -> Optional[Tuple[int, int]]:
        """
        Processes navigation logic each frame.
        If ready to take a step, validates collision safety and returns target (x, y)
        for the 3D entity to interpolate towards.
        """
        if self.state != RobotState.MOVING:
            return None

        # Check if already at goal
        if self.current_pos == self.goal_pos:
            self.state = RobotState.GOAL_REACHED
            self.log("Destination reached successfully! Navigation complete.")
            return None

        self.move_cooldown -= dt
        if self.move_cooldown > 0:
            return None

        # Determine next planned waypoint
        if self.path_index + 1 >= len(self.planned_path):
            if self.current_pos == self.goal_pos:
                self.state = RobotState.GOAL_REACHED
                self.log("Destination reached successfully!")
            else:
                self.state = RobotState.BLOCKED
                self.log("End of path reached without reaching goal.")
            return None

        next_target = self.planned_path[self.path_index + 1]

        # Calculate heading towards next cell
        dx = next_target[0] - self.current_pos[0]
        dy = next_target[1] - self.current_pos[1]
        self.facing_dir = (dx, dy)

        # 1. OBSTACLE SENSING AND COLLISION AVOIDANCE
        sensor_read = self.scan_environment()

        # Check if the intended next cell has become blocked by an obstacle
        is_safe = self.sensor.is_step_safe(self.current_pos, next_target, self.maze_data)

        if not is_safe:
            # Dynamic obstacle detected right in the path!
            self.log(f"[WARNING] Obstacle detected at {next_target}! Stopping robot safely.")
            self.state = RobotState.REPLANNING
            self.replanning_count += 1

            # Execute automatic route recalculation
            self.replan_route()
            return None

        # 2. SAFE ADVANCEMENT
        self.path_index += 1
        self.current_pos = next_target
        self.cells_travelled += 1
        self.move_cooldown = self.step_delay

        if self.current_pos == self.goal_pos:
            self.state = RobotState.GOAL_REACHED
            self.log(f"Destination reached! Total cells travelled: {self.cells_travelled}")

        return next_target

    def replan_route(self) -> bool:
        """
        Recalculates a new collision-free path from the robot's current position
        to the destination using the currently selected algorithm.
        """
        self.log(f"Recalculating route from {self.current_pos} to {self.goal_pos} using {self.selected_algorithm.value}...")

        # Run selected search algorithm
        grid_copy = self.maze_data.copy_grid()
        if self.selected_algorithm == AlgorithmType.BFS:
            result = BFSAlgorithm.solve(grid_copy, self.current_pos, self.goal_pos)
        elif self.selected_algorithm == AlgorithmType.DFS:
            result = DFSAlgorithm.solve(grid_copy, self.current_pos, self.goal_pos)
        else:
            result = AStarAlgorithm.solve(grid_copy, self.current_pos, self.goal_pos)

        if result.success and result.path:
            self.planned_path = result.path
            self.path_index = 0
            self.state = RobotState.MOVING
            if self.path_update_callback:
                self.path_update_callback(self.planned_path)
            self.log(f"New route found! {len(result.path)} steps. Resuming navigation.")
            return True
        else:
            self.state = RobotState.BLOCKED
            self.planned_path = []
            if self.path_update_callback:
                self.path_update_callback([])
            self.log("[ERROR] Destination is unreachable! All possible pathways are blocked.")
            return False
