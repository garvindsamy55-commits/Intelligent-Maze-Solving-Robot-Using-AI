"""
Randomized Maze Generation System.
Uses randomized Depth-First Search with recursive backtracking to carve perfect mazes,
with configurable difficulty, dimensions, and optional braiding (loop carving).
Guarantees a valid, solvable path between start and destination.
"""

import random
from dataclasses import dataclass, field
from typing import List, Tuple, Set, Dict, Optional
from config import MazeDifficulty, DIFFICULTY_PRESETS, DIRECTIONS


@dataclass
class MazeData:
    width: int
    height: int
    difficulty: MazeDifficulty
    grid: List[List[int]]  # 0 = open walkable cell, 1 = wall
    start: Tuple[int, int]  # (x, y)
    goal: Tuple[int, int]   # (x, y)
    seed: Optional[int] = None
    dynamic_obstacles: Set[Tuple[int, int]] = field(default_factory=set)

    @property
    def total_cells(self) -> int:
        return self.width * self.height

    @property
    def walkable_cells_count(self) -> int:
        return sum(row.count(0) for row in self.grid)

    @property
    def wall_cells_count(self) -> int:
        return sum(row.count(1) for row in self.grid)

    def is_inside(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height

    def is_walkable(self, x: int, y: int) -> bool:
        if not self.is_inside(x, y):
            return False
        return self.grid[y][x] == 0

    def add_obstacle(self, x: int, y: int) -> bool:
        """Add a dynamic obstacle at (x, y). Start and goal cannot be blocked."""
        if not self.is_inside(x, y):
            return False
        if (x, y) == self.start or (x, y) == self.goal:
            return False
        if self.grid[y][x] == 0:
            self.grid[y][x] = 1
            self.dynamic_obstacles.add((x, y))
            return True
        return False

    def remove_obstacle(self, x: int, y: int) -> bool:
        """Remove a dynamic obstacle at (x, y)."""
        if (x, y) in self.dynamic_obstacles:
            self.grid[y][x] = 0
            self.dynamic_obstacles.remove((x, y))
            return True
        return False

    def toggle_obstacle(self, x: int, y: int) -> Optional[int]:
        """
        Toggles obstacle at (x, y) if not start/goal.
        Returns 1 if cell became a wall, 0 if it became open, or None if invalid.
        """
        if not self.is_inside(x, y) or (x, y) == self.start or (x, y) == self.goal:
            return None
        if self.grid[y][x] == 0:
            self.grid[y][x] = 1
            self.dynamic_obstacles.add((x, y))
            return 1
        else:
            self.grid[y][x] = 0
            self.dynamic_obstacles.discard((x, y))
            return 0

    def get_dead_ends(self) -> List[Tuple[int, int]]:
        """Return all open cells that have exactly one open neighbor (dead ends)."""
        dead_ends = []
        for y in range(1, self.height - 1):
            for x in range(1, self.width - 1):
                if self.grid[y][x] == 0 and (x, y) != self.start and (x, y) != self.goal:
                    open_neighbors = sum(
                        1 for dx, dy in DIRECTIONS if self.is_walkable(x + dx, y + dy)
                    )
                    if open_neighbors <= 1:
                        dead_ends.append((x, y))
        return dead_ends

    def copy_grid(self) -> List[List[int]]:
        """Return a deep copy of the grid for safe algorithm manipulation."""
        return [row[:] for row in self.grid]


class MazeGenerator:
    """Generates randomized solvable mazes using Depth-First Carving."""

    @staticmethod
    def generate(
        difficulty: MazeDifficulty = MazeDifficulty.MEDIUM,
        seed: Optional[int] = None
    ) -> MazeData:
        preset = DIFFICULTY_PRESETS[difficulty]
        width, height = preset.width, preset.height
        loop_ratio = preset.loop_ratio

        if seed is not None:
            random.seed(seed)

        # Initialize entire grid as solid walls (1)
        grid = [[1 for _ in range(width)] for _ in range(height)]

        # Start and Goal positions (always on odd coordinates inside boundary)
        start = (1, 1)
        goal = (width - 2, height - 2)

        # Depth-First Carving with stack
        stack = [start]
        grid[start[1]][start[0]] = 0
        visited = {start}

        while stack:
            cx, cy = stack[-1]

            # Find unvisited neighbors at step 2
            unvisited_neighbors = []
            for dx, dy in DIRECTIONS:
                nx, ny = cx + dx * 2, cy + dy * 2
                if 1 <= nx < width - 1 and 1 <= ny < height - 1:
                    if (nx, ny) not in visited:
                        unvisited_neighbors.append((nx, ny, cx + dx, cy + dy))

            if unvisited_neighbors:
                # Randomly pick an unvisited neighbor
                nx, ny, wall_x, wall_y = random.choice(unvisited_neighbors)
                # Carve through wall and neighbor
                grid[wall_y][wall_x] = 0
                grid[ny][nx] = 0
                visited.add((nx, ny))
                stack.append((nx, ny))
            else:
                stack.pop()

        # Ensure goal is open
        grid[goal[1]][goal[0]] = 0

        # If goal was isolated by parity edge case, connect to nearest walkable cell
        open_neighbors_goal = [
            (goal[0] + dx, goal[1] + dy)
            for dx, dy in DIRECTIONS
            if 0 <= goal[0] + dx < width and 0 <= goal[1] + dy < height and grid[goal[1] + dy][goal[0] + dx] == 0
        ]
        if not open_neighbors_goal:
            # Carve one adjacent wall towards interior
            for dx, dy in [(-1, 0), (0, -1)]:
                ax, ay = goal[0] + dx, goal[1] + dy
                if 1 <= ax < width - 1 and 1 <= ay < height - 1:
                    grid[ay][ax] = 0
                    break

        # Ensure 1 to 2 distinct paths exist from start point to ending point
        MazeGenerator._ensure_one_to_two_paths(grid, width, height, start, goal)

        maze_data = MazeData(
            width=width,
            height=height,
            difficulty=difficulty,
            grid=grid,
            start=start,
            goal=goal,
            seed=seed
        )

        return maze_data

    @staticmethod
    def _count_paths_to_goal(
        grid: List[List[int]],
        width: int,
        height: int,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        limit: int = 3
    ) -> int:
        """Counts the number of distinct simple paths from start to goal up to limit."""
        paths_count = 0
        visited = {start}

        def dfs(curr: Tuple[int, int]):
            nonlocal paths_count
            if paths_count >= limit:
                return
            if curr == goal:
                paths_count += 1
                return
            for dx, dy in DIRECTIONS:
                nx, ny = curr[0] + dx, curr[1] + dy
                if 0 <= nx < width and 0 <= ny < height and grid[ny][nx] == 0:
                    if (nx, ny) not in visited:
                        visited.add((nx, ny))
                        dfs((nx, ny))
                        visited.remove((nx, ny))

        dfs(start)
        return paths_count

    @staticmethod
    def _ensure_one_to_two_paths(
        grid: List[List[int]],
        width: int,
        height: int,
        start: Tuple[int, int],
        goal: Tuple[int, int]
    ):
        """
        Ensures there are 1 to 2 distinct paths from the start point to the ending point.
        If only 1 path exists, carves an intentional single wall that opens a second alternative route.
        """
        initial_paths = MazeGenerator._count_paths_to_goal(grid, width, height, start, goal, limit=3)
        if initial_paths >= 2:
            return

        candidates = []
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                if grid[y][x] == 1:
                    for dx, dy in [(1, 0), (0, 1)]:
                        c1 = (x - dx, y - dy)
                        c2 = (x + dx, y + dy)
                        if 0 <= c1[0] < width and 0 <= c1[1] < height and 0 <= c2[0] < width and 0 <= c2[1] < height:
                            if grid[c1[1]][c1[0]] == 0 and grid[c2[1]][c2[0]] == 0:
                                grid[y][x] = 0
                                count = MazeGenerator._count_paths_to_goal(grid, width, height, start, goal, limit=3)
                                grid[y][x] = 1
                                if count == 2:
                                    candidates.append((x, y))
                                    break

        if candidates:
            chosen = random.choice(candidates)
            grid[chosen[1]][chosen[0]] = 0

    @staticmethod
    def _apply_braiding(grid: List[List[int]], width: int, height: int, loop_ratio: float):
        """Removes a proportion of dead ends by carving walls to adjacent open paths."""
        dead_ends = []
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                if grid[y][x] == 0:
                    open_count = sum(
                        1 for dx, dy in DIRECTIONS
                        if 0 <= x + dx < width and 0 <= y + dy < height and grid[y + dy][x + dx] == 0
                    )
                    if open_count == 1:
                        dead_ends.append((x, y))

        # Sample dead ends to connect
        num_to_connect = int(len(dead_ends) * loop_ratio)
        if num_to_connect > 0:
            selected = random.sample(dead_ends, min(num_to_connect, len(dead_ends)))
            for x, y in selected:
                # Find closed walls that lead to another open path
                candidates = []
                for dx, dy in DIRECTIONS:
                    wx, wy = x + dx, y + dy
                    nx, ny = x + dx * 2, y + dy * 2
                    if 1 <= nx < width - 1 and 1 <= ny < height - 1:
                        if grid[wy][wx] == 1 and grid[ny][nx] == 0:
                            candidates.append((wx, wy))
                if candidates:
                    chosen_wall = random.choice(candidates)
                    grid[chosen_wall[1]][chosen_wall[0]] = 0
