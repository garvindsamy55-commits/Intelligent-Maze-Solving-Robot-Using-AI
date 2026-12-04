"""
Performance Analysis, Algorithm Benchmarking, and Data Export.
Executes BFS, DFS, and A* on identical maze configurations, calculates
real-world performance metrics, generates Matplotlib visual comparison charts,
and exports results to CSV.
"""

import os
import csv
import time
import tempfile
from dataclasses import dataclass, asdict
from typing import List, Dict, Tuple, Optional

# Ensure Matplotlib uses a valid writable directory in sandboxed/Windows environments
os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "antigravity_mpl"))

# Guard against Windows Application Control blocking pyexpat DLL in AppData
import sys
import types
try:
    import xml.parsers.expat
except Exception:
    _expat = types.ModuleType("xml.parsers.expat")
    _expat.ParserCreate = None
    _expat.ErrorString = None
    _expat.errors = types.ModuleType("errors")
    sys.modules["xml.parsers.expat"] = _expat

import matplotlib
matplotlib.use("Agg")  # Non-interactive backend to generate charts reliably
import matplotlib.pyplot as plt

from config import AlgorithmType
from algorithms import BFSAlgorithm, DFSAlgorithm, AStarAlgorithm, SearchResult
from maze_generator import MazeData


@dataclass
class AlgorithmComparisonData:
    algorithm: str
    execution_time_ms: float
    visited_nodes: int
    path_length: int
    path_cost: float
    success: bool
    status: str


class PerformanceBenchmark:
    """
    Executes all three AI search algorithms on the exact same maze topology,
    records execution telemetry, generates comparative bar charts, and exports CSV.
    """

    def __init__(self, results_dir: str = "results"):
        self.results_dir = results_dir
        os.makedirs(self.results_dir, exist_ok=True)
        self.last_results: List[AlgorithmComparisonData] = []
        self.last_chart_path: Optional[str] = None
        self.last_csv_path: Optional[str] = None

    def run_comparison(self, maze_data: MazeData) -> List[AlgorithmComparisonData]:
        """
        Runs BFS, DFS, and A* sequentially on the exact same maze, start, and goal.
        Measures real runtime, visited nodes, and path length.
        """
        start = maze_data.start
        goal = maze_data.goal
        grid_copy = maze_data.copy_grid()

        # Run BFS
        bfs_res = BFSAlgorithm.solve(grid_copy, start, goal)

        # Run DFS
        dfs_res = DFSAlgorithm.solve(grid_copy, start, goal)

        # Run A*
        astar_res = AStarAlgorithm.solve(grid_copy, start, goal)

        results = [
            self._to_comparison_data(bfs_res),
            self._to_comparison_data(dfs_res),
            self._to_comparison_data(astar_res),
        ]

        self.last_results = results
        return results

    def _to_comparison_data(self, res: SearchResult) -> AlgorithmComparisonData:
        return AlgorithmComparisonData(
            algorithm=res.algorithm.value,
            execution_time_ms=round(res.execution_time_ms, 3),
            visited_nodes=res.visited_nodes_count,
            path_length=res.path_length,
            path_cost=res.path_cost,
            success=res.success,
            status="Success" if res.success else "Failure"
        )

    def export_csv(self, filename: str = "algorithm_comparison.csv") -> str:
        """Exports the latest comparison metrics into a structured CSV file."""
        if not self.last_results:
            raise ValueError("No comparison results available to export. Run comparison first.")

        filepath = os.path.join(self.results_dir, filename)
        fieldnames = [
            "algorithm",
            "execution_time_ms",
            "visited_nodes",
            "path_length",
            "path_cost",
            "success",
            "status",
        ]

        with open(filepath, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row in self.last_results:
                writer.writerow(asdict(row))

        self.last_csv_path = os.path.abspath(filepath)
        return self.last_csv_path

    def generate_charts(self, filename: str = "algorithm_comparison.png") -> str:
        """
        Creates a publication-quality 3-panel comparative bar chart:
        1. Execution Time (ms)
        2. Visited Nodes (Search Efficiency)
        3. Path Length (Path Optimality)
        """
        if not self.last_results:
            raise ValueError("No comparison results available. Run comparison first.")

        algorithms = [r.algorithm for r in self.last_results]
        exec_times = [r.execution_time_ms for r in self.last_results]
        visited_nodes = [r.visited_nodes for r in self.last_results]
        path_lengths = [r.path_length for r in self.last_results]

        # Dark futuristic theme matching application UI
        bg_color = "#0a0f1a"
        card_color = "#121a29"
        text_color = "#e2e8f0"
        grid_color = "#223147"
        colors = ["#3b82f6", "#f97316", "#00d9ff"]  # BFS: Blue, DFS: Orange, A*: Cyan

        plt.style.use("dark_background")
        fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15, 5.5), facecolor=bg_color)
        fig.suptitle(
            "AI Search Algorithms Performance Comparison\n(Breadth-First Search vs Depth-First Search vs A* Search)",
            fontsize=14,
            fontweight="bold",
            color="#00d9ff",
            y=0.98
        )

        for ax in (ax1, ax2, ax3):
            ax.set_facecolor(card_color)
            ax.grid(axis="y", linestyle="--", alpha=0.35, color=grid_color)
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            ax.spines["left"].set_color("#334155")
            ax.spines["bottom"].set_color("#334155")
            ax.tick_params(colors=text_color, labelsize=10)

        # 1. Execution Time
        bars1 = ax1.bar(algorithms, exec_times, color=colors, width=0.55, edgecolor="#ffffff", linewidth=0.8)
        ax1.set_title("Execution Time (ms)\n[Lower is faster]", fontsize=11, fontweight="bold", color=text_color)
        ax1.set_ylabel("Milliseconds (ms)", color=text_color, fontsize=10)
        for bar in bars1:
            h = bar.get_height()
            ax1.text(bar.get_x() + bar.get_width() / 2.0, h + (max(exec_times) * 0.02 + 0.02),
                     f"{h:.2f} ms", ha="center", va="bottom", color=text_color, fontsize=9, fontweight="bold")

        # 2. Visited Nodes
        bars2 = ax2.bar(algorithms, visited_nodes, color=colors, width=0.55, edgecolor="#ffffff", linewidth=0.8)
        ax2.set_title("Visited Nodes (Search Space)\n[Lower explores less]", fontsize=11, fontweight="bold", color=text_color)
        ax2.set_ylabel("Total Nodes Explored", color=text_color, fontsize=10)
        for bar in bars2:
            h = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2.0, h + (max(visited_nodes) * 0.02 + 1),
                     f"{int(h)}", ha="center", va="bottom", color=text_color, fontsize=9, fontweight="bold")

        # 3. Path Length
        bars3 = ax3.bar(algorithms, path_lengths, color=colors, width=0.55, edgecolor="#ffffff", linewidth=0.8)
        ax3.set_title("Final Path Length\n[Lower is shorter/optimal]", fontsize=11, fontweight="bold", color=text_color)
        ax3.set_ylabel("Steps / Cells", color=text_color, fontsize=10)
        for bar in bars3:
            h = bar.get_height()
            ax3.text(bar.get_x() + bar.get_width() / 2.0, h + (max(path_lengths) * 0.02 + 1),
                     f"{int(h)} steps", ha="center", va="bottom", color=text_color, fontsize=9, fontweight="bold")

        plt.tight_layout(rect=[0, 0.03, 1, 0.93])
        filepath = os.path.join(self.results_dir, filename)
        plt.savefig(filepath, dpi=160, facecolor=fig.get_facecolor(), edgecolor="none")
        plt.close(fig)

        self.last_chart_path = os.path.abspath(filepath)
        return self.last_chart_path
