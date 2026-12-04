# Intelligent Maze-Solving Robot Using AI

[![Live Demo](https://img.shields.io/badge/Live%20Demo-Vercel-00d9ff?style=for-the-badge&logo=vercel)](https://intel-sepia.vercel.app/)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11+-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![Ursina Engine](https://img.shields.io/badge/3D%20Engine-Ursina%20%26%20Three.js-f97316?style=for-the-badge)](https://www.ursinaengine.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-10b981?style=for-the-badge)](LICENSE)

> **An advanced, software-only autonomous robotics simulation built with Python, Ursina Engine, Three.js, NumPy, and Matplotlib. Demonstrates intelligent path planning, real-time search visualization, virtual LiDAR rangefinding, dynamic obstacle avoidance, and algorithmic benchmarking.**

🌐 **Live Interactive 3D Web Demo:** **[https://intel-sepia.vercel.app/](https://intel-sepia.vercel.app/)**

---

## Screenshots & Video Demo

### Video Walkthrough
<video src="assets/media/demo_video.mp4" controls width="100%"></video>

> If the video player does not render in your browser, [watch or download `demo_video.mp4` directly](assets/media/demo_video.mp4).

### 1. 3D Autonomous Robotics Lab (Orbit View)
<img src="assets/media/screenshot_1_3d_maze.jpg" alt="3D Autonomous Robotics Lab" width="100%" />

### 2. Depth-First Search (DFS) Navigation — Top-Down View
<img src="assets/media/screenshot_2_dfs_topdown.jpg" alt="DFS Top-Down Navigation" width="100%" />

### 3. A* Search Optimal Pathfinding & Explored Nodes
<img src="assets/media/screenshot_3_astar_path.jpg" alt="A* Search Optimal Pathfinding" width="100%" />

### 4. Dynamic Obstacle Placement & Adaptive Replanning
<img src="assets/media/screenshot_4_dynamic_obstacles.jpg" alt="Dynamic Obstacle Placement" width="100%" />

---

## 1. Project Overview

The **Intelligent Maze-Solving Robot** is a 3D autonomous robotics simulation that navigates through randomly generated mazes, detects obstacles, calculates optimal paths, and reaches targets without human intervention.

Designed to simulate a futuristic robotics laboratory or autonomous vehicle control station, the system features:
- **Interactive 3D Simulation**: High-fidelity 3D maze environment with dynamic lighting, floor tiles, wall bevels, and holographic start/goal beacons.
- **3D Autonomous Mobile Robot**: Modeled with realistic proportions, rectangular/cylindrical chassis, four visible drive wheels, top rotating LiDAR dome, ultrasonic rangefinder sensor eyes, directional indicator, and forward-facing laser beam.
- **Three Search Algorithms**: Independent implementations of Breadth-First Search (BFS), Depth-First Search (DFS), and A* Search ($f(n) = g(n) + h(n)$ with Manhattan distance heuristic).
- **Real-Time Step-by-Step Visualization**: Non-blocking generator-based search animation displaying node expansions in real time.
- **Virtual Obstacle Sensor & Collision Avoidance**: Raycasting rangefinder measuring forward distances and categorizing them into `CLEAR`, `CAUTION`, and `BLOCKED`.
- **Dynamic Obstacle Handling & Adaptive Replanning**: Interactive obstacle placement where the robot halts safely before an impending collision, updates its environment map, automatically replans a route, and resumes navigation.
- **Comparative Performance Benchmark**: Instant head-to-head execution of all three algorithms on the exact same maze, generating a comparison table, publication-quality 3-panel Matplotlib charts, and downloadable CSV records.

---

## 2. System Architecture

The project follows a clean, modular architecture:

```
Intelligent_Maze_Robot/
│
├── main.py                     # Main application entry point & event orchestrator
├── config.py                   # Global constants, UI themes, color palettes, presets
├── maze_generator.py           # Randomized DFS maze generator with difficulty & braiding
├── algorithms.py               # BFS, DFS, and A* Search implementations & step generators
├── obstacle_sensor.py          # Virtual forward-facing distance sensor & collision validation
├── robot.py                    # 3D robot entity, wheels, LiDAR turret, LEDs, smooth lerping
├── navigation_controller.py    # Autonomous navigation state machine & dynamic replanning
├── visualization.py            # 3D scene builder, beacons, path overlays, multi-mode camera
├── performance.py              # Benchmark comparisons, Matplotlib charting, CSV export
├── dashboard.py                # Futuristic dark-navy HUD overlay & UI controls
├── requirements.txt            # Python dependencies (ursina, numpy, matplotlib)
├── README.md                   # Complete documentation & viva presentation guide
│
├── assets/
│   ├── textures/               # Custom textures directory
│   ├── models/                 # Custom 3D models directory
│   └── sounds/                 # Simulation audio effects directory
│
├── results/
│   ├── algorithm_comparison.csv # Exported benchmark data
│   └── algorithm_comparison.png # 3-Panel Matplotlib comparative bar chart
│
└── tests/
    ├── __init__.py             # Unit test package initializer
    ├── test_maze.py            # Maze connectivity, solvability, dimensions tests
    ├── test_bfs.py             # BFS shortest path optimality and queue tests
    ├── test_dfs.py             # DFS stack traversal, backtracks, and cycle tests
    ├── test_astar.py           # A* Manhattan heuristic, priority queue, optimality tests
    └── test_navigation.py      # Obstacle sensor, collision checks, dynamic replanning tests
```

---

## 3. Technology Stack

- **Python 3.11+**
- **Ursina Engine 7.0+** (3D OpenGL real-time simulation)
- **NumPy 2.0+** (Numerical calculations)
- **Matplotlib 3.9+** (Performance comparison charts)
- **Standard Library**: `heapq`, `collections.deque`, `time.perf_counter`, `csv`, `dataclasses`, `unittest`

---

## 4. Artificial Intelligence Search Algorithms

### A. Breadth-First Search (BFS)
- **Data Structure**: FIFO Queue (`collections.deque`)
- **Search Strategy**: Explores nodes level-by-level in concentric rings from the start cell.
- **Shortest Path Guarantee**: **YES** (Provably finds the shortest path in unweighted graphs).
- **Time Complexity**: $\mathcal{O}(V + E)$
- **Space Complexity**: $\mathcal{O}(V)$
- **Characteristics**: Reliable and complete; memory usage grows as search radius increases.

### B. Depth-First Search (DFS)
- **Data Structure**: LIFO Stack (`list` / recursive structure)
- **Search Strategy**: Explores deeply along one branch until hitting a dead end, then backtracks.
- **Shortest Path Guarantee**: **NO** (Finds any valid route, frequently producing winding paths).
- **Time Complexity**: $\mathcal{O}(V + E)$
- **Space Complexity**: $\mathcal{O}(\text{Max Depth})$
- **Characteristics**: Low memory footprint; highly prone to long suboptimal detours in mazes.

### C. A* Search (A-Star)
- **Data Structure**: Min-Priority Queue (`heapq` binary min-heap)
- **Evaluation Function**:
  $$f(n) = g(n) + h(n)$$
  - $g(n)$: Exact path cost from starting cell to current cell $n$ ($1.0$ per orthogonal step).
  - $h(n)$: Estimated heuristic cost from current cell $n$ to goal cell:
    $$h(n) = |x_n - x_{\text{goal}}| + |y_n - y_{\text{goal}}| \quad \text{(Manhattan Distance)}$$
- **Shortest Path Guarantee**: **YES** (Heuristic is admissible and monotonic for 4-directional unit grid movement).
- **Time Complexity**: $\mathcal{O}(E \log V)$ in worst case, significantly faster in practice.
- **Characteristics**: Guides exploration directly toward the target, visiting substantially fewer nodes than BFS while guaranteeing path optimality.

---

## 5. Visual Color Palette

The visual design follows a futuristic robotics laboratory aesthetic:

| Element | Color | Description |
|---|---|---|
| **Background** | Dark Navy / Charcoal (`#0a0f1a`) | Laboratory command environment |
| **Maze Walls** | Slate Grey (`#3d4552`) | 3D beveled barrier blocks |
| **Floor Tiles** | Dark Charcoal (`#171c26`) | Unexplored walkable grid surface |
| **Starting Point** | Emerald Green (`#1ab273`) | Illuminated launch pad with vertical beacon |
| **Destination** | Vivid Red (`#f04545`) | Target destination with holographic rings |
| **Explored Cells** | Electric Blue (`#3b82f6`) | Active algorithm search frontier wave |
| **Current Cell** | Glowing Cyan (`#06ebf2`) | Node currently being examined |
| **Calculated Route** | Golden Yellow (`#fbbf24`) | Optimal path trajectory with waypoint nodes |
| **Autonomous Robot** | Robotics Orange (`#f97316`) | Mobile robot chassis with glowing blue LEDs |
| **Dynamic Obstacles** | Crimson Red (`#dc2626`) | User-placed barriers with hazard markings |

---

## 6. Installation & Execution

### Prerequisites
- Python 3.11 or higher
- PowerShell, Command Prompt, or Terminal

### Step 1: Clone or Navigate to the Project Directory
```powershell
git clone https://github.com/garvindsamy55-commits/Intelligent-Maze-Solving-Robot-Using-AI.git
cd Intelligent-Maze-Solving-Robot-Using-AI
```

### Step 2: Activate the Virtual Environment
On Windows:
```powershell
.venv\Scripts\activate
```

*(If creating a new virtual environment from scratch)*:
```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

### Step 3: Run the 3D Simulation
```powershell
python main.py
```

### Step 4: Run the Automated Unit Test Suite
```powershell
python -m unittest discover tests
```
*All 24 automated unit tests will execute and validate the core modules in under 2 seconds.*

---

## 7. Controls & Keyboard Shortcuts

| Control | Action |
|---|---|
| **Spacebar** | Start Robot Navigation / Pause / Resume |
| **V** | Start Step-by-Step Search Visualization |
| **G** | Generate a New Solvable Maze |
| **R** | Reset Robot to Start Position |
| **C** | Open Algorithm Performance Comparison Benchmark |
| **O** | Toggle Dynamic Obstacle Placement Mode |
| **Right Mouse Drag** | Orbit 3D Camera around Maze |
| **Mouse Scroll** | Zoom Camera In / Out |
| **Q / E** | Pan Camera Left / Right |
| **Left Click (in Obstacle Mode)** | Place or Remove Dynamic Obstacle on any Maze Cell |

---

## 8. College Presentation & Viva Demonstration Guide

For university semester evaluations, viva voce, and project demonstrations, showcase the system in the following order:

1. **Maze Generation Demonstration**:
   - Show **Easy** (11x11), **Medium** (19x19), **Hard** (27x27), and **Expert** (35x35) difficulties.
   - Explain how randomized Depth-First Carving ensures every generated maze is guaranteed solvable.

2. **Algorithm Search Behavior (Visual Comparison)**:
   - Select **BFS**: Click **"Visualize Search"**. Observe the concentric circular expansion across all corridors. Note that it finds the shortest path.
   - Select **DFS**: Click **"Visualize Search"**. Observe how it explores one corridor to its very end, backtracks, and creates a longer path.
   - Select **A\***: Click **"Visualize Search"**. Observe how the Manhattan heuristic directly steers the search cone toward the destination beacon, minimizing wasted exploration.

3. **Autonomous Robot Motion**:
   - Click **"Start Robot"**.
   - Watch the 3D mobile robot smoothly interpolate between cells, turn its chassis, rotate its top LiDAR dome, and project its front sensor beam.

4. **Dynamic Obstacle & Autonomous Replanning (High-Impact Demo)**:
   - Click **"Dynamic Obstacle: OFF (Click)"** to turn it **ON**.
   - Start the robot. While the robot is moving along the yellow path, click on a cell 2–3 tiles ahead of it.
   - Observe:
     1. The virtual distance sensor detects the blocked cell (`SENSOR: BLOCKED`).
     2. The robot safely stops immediately before collision.
     3. The system logs an obstacle warning and triggers dynamic replanning.
     4. A new route is calculated using the active algorithm.
     5. The robot resumes navigation along the alternative route to the goal!

5. **Performance Comparison & Data Export**:
   - Click **"Compare All 3 Algorithms"**.
   - Review the modal comparison table displaying execution time (ms), visited nodes, and path lengths.
   - Point out the generated Matplotlib chart at `results/algorithm_comparison.png` and the exported CSV at `results/algorithm_comparison.csv`.
