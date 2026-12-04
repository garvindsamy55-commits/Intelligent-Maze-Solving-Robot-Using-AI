"""
Configuration and constants for the Intelligent Maze-Solving Robot.
Defines UI theme, colors, maze difficulties, speed presets, and simulation parameters.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Tuple


class AlgorithmType(str, Enum):
    BFS = "BFS"
    DFS = "DFS"
    ASTAR = "A*"


class MazeDifficulty(str, Enum):
    EASY = "Easy"
    MEDIUM = "Medium"
    HARD = "Hard"
    EXPERT = "Expert"


class SimulationSpeed(str, Enum):
    SLOW = "Slow"
    NORMAL = "Normal"
    FAST = "Fast"


class RobotState(str, Enum):
    IDLE = "IDLE"
    SEARCHING = "SEARCHING"
    READY = "PATH READY"
    MOVING = "NAVIGATING"
    PAUSED = "PAUSED"
    REPLANNING = "REPLANNING"
    GOAL_REACHED = "DESTINATION REACHED"
    BLOCKED = "BLOCKED / TRAPPED"


@dataclass(frozen=True)
class DifficultyConfig:
    width: int
    height: int
    loop_ratio: float  # Fraction of additional connections to carve (reduces dead ends for easy)
    description: str


DIFFICULTY_PRESETS = {
    MazeDifficulty.EASY: DifficultyConfig(
        width=11,
        height=11,
        loop_ratio=0.15,
        description="Compact 11x11 grid with multiple pathways and fewer dead ends."
    ),
    MazeDifficulty.MEDIUM: DifficultyConfig(
        width=19,
        height=19,
        loop_ratio=0.08,
        description="Balanced 19x19 grid with moderate branching and strategic paths."
    ),
    MazeDifficulty.HARD: DifficultyConfig(
        width=27,
        height=27,
        loop_ratio=0.03,
        description="Complex 27x27 labyrinth with extensive dead ends and deceptive branches."
    ),
    MazeDifficulty.EXPERT: DifficultyConfig(
        width=35,
        height=35,
        loop_ratio=0.0,
        description="Massive 35x35 single-solution maze demanding optimal search efficiency."
    ),
}


@dataclass(frozen=True)
class SpeedConfig:
    search_step_delay: float  # Seconds between algorithm exploration steps
    robot_step_duration: float  # Seconds for robot to traverse one grid cell
    search_batch_size: int  # Number of nodes processed per frame for high performance


SPEED_PRESETS = {
    SimulationSpeed.SLOW: SpeedConfig(
        search_step_delay=0.05,
        robot_step_duration=0.35,
        search_batch_size=1
    ),
    SimulationSpeed.NORMAL: SpeedConfig(
        search_step_delay=0.015,
        robot_step_duration=0.16,
        search_batch_size=2
    ),
    SimulationSpeed.FAST: SpeedConfig(
        search_step_delay=0.002,
        robot_step_duration=0.06,
        search_batch_size=5
    ),
}

# 4-Directional orthogonal movement offsets (dx, dy) where x is col, y is row
DIRECTIONS = [
    (0, -1),  # North / Up
    (1, 0),   # East / Right
    (0, 1),   # South / Down
    (-1, 0),  # West / Left
]

DIRECTION_NAMES = {
    (0, -1): "NORTH",
    (1, 0): "EAST",
    (0, 1): "SOUTH",
    (-1, 0): "WEST",
}

# Visual Colors (Hex format and normalized RGBA tuple for 3D/2D rendering)
# Requirement: Dark navy and charcoal background, electric blue and cyan accents
class Colors:
    DARK_NAVY_BG = (0.04, 0.06, 0.10, 1.0)       # #0a0f1a
    PANEL_BG = (0.07, 0.10, 0.16, 0.92)           # #121a29 with 92% opacity
    PANEL_HEADER = (0.09, 0.14, 0.22, 1.0)        # #172438
    PANEL_BORDER = (0.15, 0.28, 0.42, 1.0)        # #26476b
    
    ELECTRIC_BLUE = (0.0, 0.85, 1.0, 1.0)         # #00d9ff - primary accent
    NEON_CYAN = (0.22, 0.74, 0.97, 1.0)           # #38bdf8 - secondary accent
    TEXT_PRIMARY = (0.94, 0.96, 0.98, 1.0)        # #f0f5fa
    TEXT_MUTED = (0.58, 0.65, 0.75, 1.0)          # #94a6bf
    
    # Maze element colors (matches requirements section 7):
    WALL_GREY = (0.24, 0.27, 0.32, 1.0)           # Grey: Maze walls (#3d4552)
    FLOOR_CHARCOAL = (0.09, 0.11, 0.15, 1.0)      # Dark charcoal: Unexplored floor (#171c26)
    START_GREEN = (0.10, 0.82, 0.45, 1.0)         # Green: Starting point (#1ab273)
    DESTINATION_RED = (0.94, 0.27, 0.27, 1.0)     # Red: Destination (#f04545)
    EXPLORED_BLUE = (0.23, 0.51, 0.96, 0.80)      # Blue: Explored cells (#3b82f6)
    PATH_YELLOW = (0.98, 0.78, 0.15, 1.0)         # Yellow: Final calculated path (#fbbf24)
    ROBOT_ORANGE = (0.98, 0.45, 0.08, 1.0)        # Orange: Autonomous robot (#f97316)
    CURRENT_CYAN = (0.02, 0.92, 0.95, 1.0)        # Cyan: Current cell being examined (#06ebf2)
    
    DYNAMIC_OBSTACLE = (0.88, 0.12, 0.30, 1.0)    # Crimson red for user-placed dynamic obstacle
    SENSOR_RAY = (1.0, 0.2, 0.2, 0.6)             # Semi-transparent red ray for sensor
