"""
Artificial Intelligence Search Algorithms for Autonomous Maze Navigation.
Implements:
1. Breadth-First Search (BFS) - Guaranteed shortest path, level-by-level exploration.
2. Depth-First Search (DFS) - Deep recursive/stack exploration, does not guarantee shortest path.
3. A* Search (A-Star) - Heuristic-guided priority exploration, optimal shortest path via Manhattan Distance.

Provides both instant benchmark execution and generator-based step-by-step visualization.
"""

import time
import heapq
from collections import deque
from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Set, Optional, Generator
from config import AlgorithmType, DIRECTIONS


@dataclass
class SearchResult:
    algorithm: AlgorithmType
    success: bool
    path: List[Tuple[int, int]]  # Ordered list of (x, y) coordinates from start to goal
    visited_order: List[Tuple[int, int]]  # Order of exploration
    execution_time_ms: float
    visited_nodes_count: int
    path_length: int
    path_cost: float


@dataclass
class SearchStep:
    current: Tuple[int, int]
    visited_cells: Set[Tuple[int, int]]
    frontier_cells: Set[Tuple[int, int]]
    is_complete: bool
    success: bool
    final_path: List[Tuple[int, int]] = field(default_factory=list)


def manhattan_distance(p1: Tuple[int, int], p2: Tuple[int, int]) -> int:
    """Calculates Manhattan distance h(n) between two grid points."""
    return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])


def reconstruct_path(
    parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]],
    start: Tuple[int, int],
    goal: Tuple[int, int]
) -> List[Tuple[int, int]]:
    """Reconstructs the path from start to goal using parent pointers."""
    if goal not in parent:
        return []
    path = []
    curr: Optional[Tuple[int, int]] = goal
    while curr is not None:
        path.append(curr)
        curr = parent.get(curr)
    path.reverse()
    return path if path and path[0] == start else []


# ==========================================
# 1. BREADTH-FIRST SEARCH (BFS)
# ==========================================
class BFSAlgorithm:
    """
    Breadth-First Search:
    Explores nodes level-by-level using a FIFO queue.
    Guarantees the shortest path in an unweighted grid graph.
    """

    @staticmethod
    def solve(grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]) -> SearchResult:
        t0 = time.perf_counter()
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        queue: deque = deque([start])
        visited_set: Set[Tuple[int, int]] = {start}
        visited_order: List[Tuple[int, int]] = []
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}

        found = False
        while queue:
            curr = queue.popleft()
            visited_order.append(curr)

            if curr == goal:
                found = True
                break

            for dx, dy in DIRECTIONS:
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)
                if 0 <= nx < width and 0 <= ny < height:
                    if grid[ny][nx] == 0 and neighbor not in visited_set:
                        visited_set.add(neighbor)
                        parent[neighbor] = curr
                        queue.append(neighbor)

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        final_path = reconstruct_path(parent, start, goal) if found else []

        return SearchResult(
            algorithm=AlgorithmType.BFS,
            success=found,
            path=final_path,
            visited_order=visited_order,
            execution_time_ms=elapsed_ms,
            visited_nodes_count=len(visited_order),
            path_length=len(final_path),
            path_cost=float(max(0, len(final_path) - 1))
        )

    @staticmethod
    def step_generator(
        grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]
    ) -> Generator[SearchStep, None, None]:
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        queue: deque = deque([start])
        visited_set: Set[Tuple[int, int]] = {start}
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
        explored_set: Set[Tuple[int, int]] = set()

        while queue:
            curr = queue.popleft()
            explored_set.add(curr)

            frontier_set = set(queue)

            if curr == goal:
                final_path = reconstruct_path(parent, start, goal)
                yield SearchStep(
                    current=curr,
                    visited_cells=set(explored_set),
                    frontier_cells=frontier_set,
                    is_complete=True,
                    success=True,
                    final_path=final_path
                )
                return

            for dx, dy in DIRECTIONS:
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)
                if 0 <= nx < width and 0 <= ny < height:
                    if grid[ny][nx] == 0 and neighbor not in visited_set:
                        visited_set.add(neighbor)
                        parent[neighbor] = curr
                        queue.append(neighbor)

            yield SearchStep(
                current=curr,
                visited_cells=set(explored_set),
                frontier_cells=set(queue),
                is_complete=False,
                success=False,
                final_path=[]
            )

        # Queue exhausted without reaching goal
        yield SearchStep(
            current=start,
            visited_cells=set(explored_set),
            frontier_cells=set(),
            is_complete=True,
            success=False,
            final_path=[]
        )


# ==========================================
# 2. DEPTH-FIRST SEARCH (DFS)
# ==========================================
class DFSAlgorithm:
    """
    Depth-First Search:
    Explores one path as deeply as possible before backtracking using a LIFO stack.
    Does NOT guarantee the shortest path.
    """

    @staticmethod
    def solve(grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]) -> SearchResult:
        t0 = time.perf_counter()
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        stack: List[Tuple[int, int]] = [start]
        visited_set: Set[Tuple[int, int]] = {start}
        visited_order: List[Tuple[int, int]] = []
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}

        found = False
        while stack:
            curr = stack.pop()
            visited_order.append(curr)

            if curr == goal:
                found = True
                break

            # Explore neighbors in reverse so standard traversal order proceeds intuitively
            for dx, dy in reversed(DIRECTIONS):
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)
                if 0 <= nx < width and 0 <= ny < height:
                    if grid[ny][nx] == 0 and neighbor not in visited_set:
                        visited_set.add(neighbor)
                        parent[neighbor] = curr
                        stack.append(neighbor)

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        final_path = reconstruct_path(parent, start, goal) if found else []

        return SearchResult(
            algorithm=AlgorithmType.DFS,
            success=found,
            path=final_path,
            visited_order=visited_order,
            execution_time_ms=elapsed_ms,
            visited_nodes_count=len(visited_order),
            path_length=len(final_path),
            path_cost=float(max(0, len(final_path) - 1))
        )

    @staticmethod
    def step_generator(
        grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]
    ) -> Generator[SearchStep, None, None]:
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        stack: List[Tuple[int, int]] = [start]
        visited_set: Set[Tuple[int, int]] = {start}
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
        explored_set: Set[Tuple[int, int]] = set()

        while stack:
            curr = stack.pop()
            explored_set.add(curr)

            frontier_set = set(stack)

            if curr == goal:
                final_path = reconstruct_path(parent, start, goal)
                yield SearchStep(
                    current=curr,
                    visited_cells=set(explored_set),
                    frontier_cells=frontier_set,
                    is_complete=True,
                    success=True,
                    final_path=final_path
                )
                return

            for dx, dy in reversed(DIRECTIONS):
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)
                if 0 <= nx < width and 0 <= ny < height:
                    if grid[ny][nx] == 0 and neighbor not in visited_set:
                        visited_set.add(neighbor)
                        parent[neighbor] = curr
                        stack.append(neighbor)

            yield SearchStep(
                current=curr,
                visited_cells=set(explored_set),
                frontier_cells=set(stack),
                is_complete=False,
                success=False,
                final_path=[]
            )

        yield SearchStep(
            current=start,
            visited_cells=set(explored_set),
            frontier_cells=set(),
            is_complete=True,
            success=False,
            final_path=[]
        )


# ==========================================
# 3. A* SEARCH ALGORITHM
# ==========================================
class AStarAlgorithm:
    """
    A* Search:
    Informed heuristic search using evaluation function:
    f(n) = g(n) + h(n)
    where g(n) = cost from start to current node
          h(n) = Manhattan distance heuristic to goal
    Maintains a min-priority queue.
    Guarantees an optimal shortest path with an admissible heuristic.
    """

    @staticmethod
    def solve(grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]) -> SearchResult:
        t0 = time.perf_counter()
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        # Priority queue item: (f_score, tie_breaker_counter, (x, y))
        counter = 0
        open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
        heapq.heappush(open_heap, (manhattan_distance(start, goal), counter, start))

        g_score: Dict[Tuple[int, int], float] = {start: 0.0}
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
        visited_order: List[Tuple[int, int]] = []
        closed_set: Set[Tuple[int, int]] = set()

        found = False
        while open_heap:
            f, _, curr = heapq.heappop(open_heap)

            if curr in closed_set:
                continue

            closed_set.add(curr)
            visited_order.append(curr)

            if curr == goal:
                found = True
                break

            curr_g = g_score[curr]

            for dx, dy in DIRECTIONS:
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)

                if 0 <= nx < width and 0 <= ny < height and grid[ny][nx] == 0:
                    tentative_g = curr_g + 1.0  # Unit cost
                    if neighbor not in g_score or tentative_g < g_score[neighbor]:
                        g_score[neighbor] = tentative_g
                        h = manhattan_distance(neighbor, goal)
                        f_score = tentative_g + h
                        parent[neighbor] = curr
                        counter += 1
                        heapq.heappush(open_heap, (f_score, counter, neighbor))

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        final_path = reconstruct_path(parent, start, goal) if found else []

        return SearchResult(
            algorithm=AlgorithmType.ASTAR,
            success=found,
            path=final_path,
            visited_order=visited_order,
            execution_time_ms=elapsed_ms,
            visited_nodes_count=len(visited_order),
            path_length=len(final_path),
            path_cost=float(max(0, len(final_path) - 1))
        )

    @staticmethod
    def step_generator(
        grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]
    ) -> Generator[SearchStep, None, None]:
        height = len(grid)
        width = len(grid[0]) if height > 0 else 0

        counter = 0
        open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
        heapq.heappush(open_heap, (manhattan_distance(start, goal), counter, start))

        g_score: Dict[Tuple[int, int], float] = {start: 0.0}
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
        closed_set: Set[Tuple[int, int]] = set()
        open_set_items: Set[Tuple[int, int]] = {start}

        while open_heap:
            f, _, curr = heapq.heappop(open_heap)
            open_set_items.discard(curr)

            if curr in closed_set:
                continue

            closed_set.add(curr)

            if curr == goal:
                final_path = reconstruct_path(parent, start, goal)
                yield SearchStep(
                    current=curr,
                    visited_cells=set(closed_set),
                    frontier_cells=set(open_set_items),
                    is_complete=True,
                    success=True,
                    final_path=final_path
                )
                return

            curr_g = g_score[curr]

            for dx, dy in DIRECTIONS:
                nx, ny = curr[0] + dx, curr[1] + dy
                neighbor = (nx, ny)

                if 0 <= nx < width and 0 <= ny < height and grid[ny][nx] == 0:
                    tentative_g = curr_g + 1.0
                    if neighbor not in g_score or tentative_g < g_score[neighbor]:
                        g_score[neighbor] = tentative_g
                        h = manhattan_distance(neighbor, goal)
                        f_score = tentative_g + h
                        parent[neighbor] = curr
                        counter += 1
                        heapq.heappush(open_heap, (f_score, counter, neighbor))
                        open_set_items.add(neighbor)

            yield SearchStep(
                current=curr,
                visited_cells=set(closed_set),
                frontier_cells=set(open_set_items),
                is_complete=False,
                success=False,
                final_path=[]
            )

        yield SearchStep(
            current=start,
            visited_cells=set(closed_set),
            frontier_cells=set(),
            is_complete=True,
            success=False,
            final_path=[]
        )


# ==========================================
# ALGORITHM EXPLANATION METADATA
# ==========================================
ALGORITHM_INFO = {
    AlgorithmType.BFS: {
        "name": "Breadth-First Search (BFS)",
        "summary": "Explores the search tree level-by-level, systematically expanding all shallow nodes before deeper ones.",
        "data_structure": "FIFO Queue (collections.deque)",
        "shortest_path": "YES (Guaranteed for unweighted grids)",
        "time_complexity": "O(V + E) where V = nodes, E = edges",
        "space_complexity": "O(V) (Stores complete frontier levels)",
        "advantages": [
            "Always finds the shortest, most optimal path in step count.",
            "Complete: Will always find a solution if one exists.",
            "Intuitive, ripple-like search pattern.",
        ],
        "limitations": [
            "High memory usage as frontier expands radially.",
            "Uninformed: Explores equally in all directions, even away from goal.",
        ]
    },
    AlgorithmType.DFS: {
        "name": "Depth-First Search (DFS)",
        "summary": "Dives deep along a single path until hitting a dead end, then backtracks to previous decision points.",
        "data_structure": "LIFO Stack (Call stack / List)",
        "shortest_path": "NO (Finds ANY reachable path, often winding and suboptimal)",
        "time_complexity": "O(V + E) where V = nodes, E = edges",
        "space_complexity": "O(Depth) (Memory proportional to maximum branch depth)",
        "advantages": [
            "Low memory consumption compared to BFS.",
            "Can find target quickly if lucky branch leads towards goal.",
            "Well suited for maze generation and topology analysis.",
        ],
        "limitations": [
            "Does not find shortest path; can produce very long zigzagging routes.",
            "Can get stuck exploring deep dead ends far from target.",
        ]
    },
    AlgorithmType.ASTAR: {
        "name": "A* Search Algorithm",
        "summary": "Best-First heuristic search balancing actual path cost g(n) and estimated goal distance h(n): f(n) = g(n) + h(n).",
        "data_structure": "Min-Priority Queue (Binary Min-Heap)",
        "shortest_path": "YES (Guaranteed optimal with admissible Manhattan heuristic)",
        "time_complexity": "O(E log V) in worst case, significantly faster in practice",
        "space_complexity": "O(V) (Maintains open set priority queue and closed set)",
        "advantages": [
            "Highly focused search directly towards the destination.",
            "Explores far fewer nodes than BFS while guaranteeing optimal path.",
            "Industry standard for autonomous robotics and video game navigation.",
        ],
        "limitations": [
            "Slightly higher per-node computation due to priority queue heap operations.",
            "Heuristic must be admissible (never overestimate) to guarantee optimality.",
        ]
    }
}
