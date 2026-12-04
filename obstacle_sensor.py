"""
Virtual Obstacle Sensor Module for Autonomous Mobile Robot.
Simulates a forward-facing distance sensor (LiDAR / Ultrasonic) that scans
in the robot's heading direction, detects walls and dynamic obstacles,
and warns the navigation controller of impending collisions.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Tuple, List, Optional
from maze_generator import MazeData


class SensorStatus(str, Enum):
    CLEAR = "CLEAR"          # Path ahead open (> 2 units)
    CAUTION = "CAUTION"      # Obstacle approaching (1 - 2 units)
    BLOCKED = "BLOCKED"      # Direct wall or obstacle immediately adjacent (< 1 unit)


@dataclass
class SensorReading:
    forward_direction: Tuple[int, int]  # (dx, dy)
    distance_units: float               # Grid units to nearest obstacle
    status: SensorStatus                # CLEAR / CAUTION / BLOCKED
    nearest_obstacle_pos: Optional[Tuple[int, int]]  # (x, y) of detected obstacle
    is_immediate_blocked: bool          # True if next step (1 unit ahead) is impassable


class ObstacleSensor:
    """
    Virtual forward-facing rangefinder sensor.
    Casts a directional ray across the grid to measure distance to the nearest obstacle.
    """

    def __init__(self, max_range: int = 10):
        self.max_range = max_range

    def scan(
        self,
        robot_pos: Tuple[int, int],
        facing_dir: Tuple[int, int],
        maze_data: MazeData
    ) -> SensorReading:
        """
        Scans in facing_dir from robot_pos up to max_range units.
        Returns distance to nearest wall or dynamic obstacle.
        """
        rx, ry = robot_pos
        dx, dy = facing_dir

        # If robot has no direction (stopped), default to scanning forward
        if dx == 0 and dy == 0:
            dx, dy = (0, 1)

        distance = 0.0
        nearest_obstacle: Optional[Tuple[int, int]] = None
        immediate_blocked = False

        for step in range(1, self.max_range + 1):
            check_x = rx + dx * step
            check_y = ry + dy * step

            if not maze_data.is_inside(check_x, check_y) or not maze_data.is_walkable(check_x, check_y):
                distance = float(step)
                nearest_obstacle = (check_x, check_y)
                if step == 1:
                    immediate_blocked = True
                break
        else:
            # Nothing detected within max_range
            distance = float(self.max_range)

        # Categorize status
        if distance <= 1.0:
            status = SensorStatus.BLOCKED
        elif distance <= 2.0:
            status = SensorStatus.CAUTION
        else:
            status = SensorStatus.CLEAR

        return SensorReading(
            forward_direction=(dx, dy),
            distance_units=distance,
            status=status,
            nearest_obstacle_pos=nearest_obstacle,
            is_immediate_blocked=immediate_blocked
        )

    def is_step_safe(
        self,
        current_pos: Tuple[int, int],
        target_pos: Tuple[int, int],
        maze_data: MazeData
    ) -> bool:
        """
        Validates if moving from current_pos to target_pos is safe and collision-free.
        """
        tx, ty = target_pos
        if not maze_data.is_inside(tx, ty):
            return False
        if not maze_data.is_walkable(tx, ty):
            return False

        # Verify target is an orthogonal neighbor
        cx, cy = current_pos
        dist = abs(tx - cx) + abs(ty - cy)
        return dist == 1
