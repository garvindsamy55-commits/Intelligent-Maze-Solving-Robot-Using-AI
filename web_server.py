"""
Lightweight High-Performance Web Server for Intelligent Maze Robot.
Serves the 3D WebGL / Three.js browser simulation and provides real-time
REST APIs for maze generation, BFS/DFS/A* solving, dynamic replanning,
Matplotlib chart generation, and CSV download.
"""

import os
import sys
import json
import tempfile
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

# Ensure Matplotlib temp directory is set
os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "antigravity_mpl"))

from config import AlgorithmType, MazeDifficulty
from maze_generator import MazeGenerator, MazeData
from algorithms import BFSAlgorithm, DFSAlgorithm, AStarAlgorithm
from performance import PerformanceBenchmark

PORT = 5000
BENCHMARK = PerformanceBenchmark(results_dir="results")


class MazeRobotHTTPHandler(BaseHTTPRequestHandler):

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path in ("/", "/index.html"):
            self._serve_file("web/index.html", "text/html; charset=utf-8")
        elif path == "/api/chart":
            chart_path = os.path.join("results", "algorithm_comparison.png")
            if os.path.exists(chart_path):
                self._serve_file(chart_path, "image/png")
            else:
                self.send_error(404, "Chart not generated yet.")
        elif path == "/api/csv":
            csv_path = os.path.join("results", "algorithm_comparison.csv")
            if os.path.exists(csv_path):
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="algorithm_comparison.csv"')
                with open(csv_path, "rb") as f:
                    data = f.read()
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404, "CSV not generated yet.")
        else:
            # Check if static file in web/
            local_path = os.path.join("web", path.lstrip("/"))
            if os.path.exists(local_path) and os.path.isfile(local_path):
                ext = os.path.splitext(local_path)[1].lower()
                content_types = {
                    ".js": "application/javascript",
                    ".css": "text/css",
                    ".png": "image/png",
                    ".jpg": "image/jpeg",
                    ".svg": "image/svg+xml",
                    ".ico": "image/x-icon"
                }
                ctype = content_types.get(ext, "application/octet-stream")
                self._serve_file(local_path, ctype)
            else:
                self.send_error(404, "File Not Found")

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path

        try:
            length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(length) if length > 0 else b"{}"
            payload = json.loads(body.decode("utf-8"))
        except Exception as e:
            self._send_json({"error": f"Invalid JSON payload: {str(e)}"}, status=400)
            return

        if path == "/api/generate":
            diff_str = payload.get("difficulty", "Medium")
            try:
                diff = MazeDifficulty(diff_str)
            except ValueError:
                diff = MazeDifficulty.MEDIUM

            maze = MazeGenerator.generate(difficulty=diff)
            response = {
                "width": maze.width,
                "height": maze.height,
                "difficulty": maze.difficulty.value,
                "grid": maze.grid,
                "start": maze.start,
                "goal": maze.goal,
                "total_cells": maze.total_cells,
                "walkable_cells": maze.walkable_cells_count,
                "wall_cells": maze.wall_cells_count
            }
            self._send_json(response)

        elif path == "/api/solve":
            grid = payload.get("grid")
            start = tuple(payload.get("start", [1, 1]))
            goal = tuple(payload.get("goal", [len(grid[0]) - 2, len(grid) - 2]))
            algo_str = payload.get("algorithm", "A*")

            if not grid:
                self._send_json({"error": "Grid is required"}, status=400)
                return

            if algo_str == "BFS":
                res = BFSAlgorithm.solve(grid, start, goal)
            elif algo_str == "DFS":
                res = DFSAlgorithm.solve(grid, start, goal)
            else:
                res = AStarAlgorithm.solve(grid, start, goal)

            response = {
                "algorithm": res.algorithm.value,
                "success": res.success,
                "path": res.path,
                "visited_order": res.visited_order,
                "execution_time_ms": round(res.execution_time_ms, 3),
                "visited_nodes_count": res.visited_nodes_count,
                "path_length": res.path_length,
                "path_cost": res.path_cost
            }
            self._send_json(response)

        elif path == "/api/compare":
            grid = payload.get("grid")
            start = tuple(payload.get("start", [1, 1]))
            goal = tuple(payload.get("goal", [len(grid[0]) - 2, len(grid) - 2]))
            diff_str = payload.get("difficulty", "Medium")
            diff = MazeDifficulty(diff_str) if diff_str in [d.value for d in MazeDifficulty] else MazeDifficulty.MEDIUM

            maze_data = MazeData(
                width=len(grid[0]),
                height=len(grid),
                difficulty=diff,
                grid=grid,
                start=start,
                goal=goal
            )

            results = BENCHMARK.run_comparison(maze_data)
            BENCHMARK.export_csv()
            BENCHMARK.generate_charts()

            res_list = [
                {
                    "algorithm": r.algorithm,
                    "execution_time_ms": r.execution_time_ms,
                    "visited_nodes": r.visited_nodes,
                    "path_length": r.path_length,
                    "path_cost": r.path_cost,
                    "success": r.success,
                    "status": r.status
                }
                for r in results
            ]
            self._send_json({"results": res_list, "chart_url": "/api/chart", "csv_url": "/api/csv"})

        else:
            self.send_error(404, "Endpoint Not Found")

    def _serve_file(self, filepath: str, content_type: str):
        if not os.path.exists(filepath):
            self.send_error(404, "File not found")
            return
        with open(filepath, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _send_json(self, data: dict, status: int = 200):
        body = json.dumps(data).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        # Clean terminal logging
        pass


def run_server(port: int = PORT):
    candidate_ports = [port] if len(sys.argv) > 1 else [port, 8000, 8080, 5050]
    server = None
    for cp in candidate_ports:
        try:
            server = ThreadingHTTPServer(("127.0.0.1", cp), MazeRobotHTTPHandler)
            port = cp
            break
        except OSError:
            if len(sys.argv) > 1:
                raise
            continue

    if server is None:
        print(f"Error: Could not bind server to ports: {candidate_ports}")
        return

    print(f"================================================================")
    print(f" Intelligent Maze-Solving Robot - Web Server Online")
    print(f" Local URL: http://localhost:{port} (or http://127.0.0.1:{port})")
    print(f"================================================================")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down server.")
        server.server_close()


if __name__ == "__main__":
    p = int(sys.argv[1]) if len(sys.argv) > 1 else PORT
    run_server(p)
