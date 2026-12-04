"""
Futuristic Robotics Laboratory Dashboard and HUD Interface.
Provides interactive controls, live telemetry, search metrics,
algorithm explanation card, real-time event log, and comparison dialog.
"""

from typing import Callable, Optional, Dict, List
from datetime import datetime
from config import (
    Colors,
    AlgorithmType,
    MazeDifficulty,
    SimulationSpeed,
    RobotState,
    DIFFICULTY_PRESETS,
)
from algorithms import ALGORITHM_INFO
from performance import AlgorithmComparisonData


class DashboardUI:
    """
    Constructs the futuristic 2D overlay inside Ursina (parent=camera.ui).
    Maintains clean separation between UI state and simulation controller.
    """

    def __init__(
        self,
        on_generate_maze: Callable[[], None],
        on_select_algorithm: Callable[[AlgorithmType], None],
        on_select_difficulty: Callable[[MazeDifficulty], None],
        on_select_speed: Callable[[SimulationSpeed], None],
        on_visualize_search: Callable[[], None],
        on_start_robot: Callable[[], None],
        on_pause_robot: Callable[[], None],
        on_resume_robot: Callable[[], None],
        on_reset: Callable[[], None],
        on_compare_algorithms: Callable[[], None],
        on_toggle_dynamic_obstacle: Callable[[], bool],
        on_change_camera_preset: Callable[[str], None],
    ):
        from ursina import Entity, Text, Button, color, camera

        self.on_generate_maze = on_generate_maze
        self.on_select_algorithm = on_select_algorithm
        self.on_select_difficulty = on_select_difficulty
        self.on_select_speed = on_select_speed
        self.on_visualize_search = on_visualize_search
        self.on_start_robot = on_start_robot
        self.on_pause_robot = on_pause_robot
        self.on_resume_robot = on_resume_robot
        self.on_reset = on_reset
        self.on_compare_algorithms = on_compare_algorithms
        self.on_toggle_dynamic_obstacle = on_toggle_dynamic_obstacle
        self.on_change_camera_preset = on_change_camera_preset

        # Root UI container
        self.root = Entity(parent=camera.ui, name="Dashboard_UI_Root")

        # Color definitions
        self.c_bg = color.rgba(*Colors.PANEL_BG)
        self.c_header = color.rgba(*Colors.PANEL_HEADER)
        self.c_border = color.rgba(*Colors.PANEL_BORDER)
        self.c_accent = color.rgba(*Colors.ELECTRIC_BLUE)
        self.c_cyan = color.rgba(*Colors.CURRENT_CYAN)
        self.c_orange = color.rgba(*Colors.ROBOT_ORANGE)
        self.c_text = color.rgba(*Colors.TEXT_PRIMARY)
        self.c_muted = color.rgba(*Colors.TEXT_MUTED)

        # State tracking
        self.current_algo = AlgorithmType.ASTAR
        self.current_diff = MazeDifficulty.MEDIUM
        self.current_speed = SimulationSpeed.NORMAL
        self.is_paused = False
        self.is_obstacle_mode_active = False

        # Event log storage
        self.log_messages: List[str] = []

        # Interactive button references for active state highlighting
        self.algo_buttons: Dict[AlgorithmType, Button] = {}
        self.diff_buttons: Dict[MazeDifficulty, Button] = {}
        self.speed_buttons: Dict[SimulationSpeed, Button] = {}
        self.cam_buttons: Dict[str, Button] = {}
        self.btn_pause: Optional[Button] = None
        self.btn_obstacle: Optional[Button] = None

        # Build UI components
        self._build_header()
        self._build_left_control_panel()
        self._build_right_telemetry_panel()
        self._build_comparison_modal()

        # Initial visual highlights
        self.update_active_algo_buttons(self.current_algo)
        self.update_active_diff_buttons(self.current_diff)
        self.update_active_speed_buttons(self.current_speed)
        self.update_algorithm_info_display(self.current_algo)

        self.add_log_event("Autonomous Navigation System Initialized.")
        self.add_log_event("Select an algorithm and click 'Visualize Search' or 'Start Robot'.")

    # ========================================================
    # 1. HEADER BAR
    # ========================================================
    def _build_header(self):
        from ursina import Entity, Text, color, Vec2

        # Header bar background spanning top of screen
        self.header_bg = Entity(
            parent=self.root,
            model="quad",
            scale=(1.76, 0.08),
            position=(0, 0.46, 0),
            color=self.c_header
        )
        # Header bottom cyan accent line
        Entity(
            parent=self.header_bg,
            model="quad",
            scale=(1.0, 0.04),
            position=(0, -0.48, -0.01),
            color=self.c_accent
        )

        # Title and Subtitle
        self.txt_title = Text(
            parent=self.root,
            text="INTELLIGENT MAZE-SOLVING ROBOT",
            position=(-0.84, 0.485, -0.02),
            scale=1.15,
            color=self.c_cyan
        )
        self.txt_subtitle = Text(
            parent=self.root,
            text="AI-Powered Autonomous Navigation & Dynamic Obstacle Avoidance",
            position=(-0.84, 0.455, -0.02),
            scale=0.72,
            color=self.c_muted
        )

        # Header Status Badges (Right side)
        self.badge_status = Text(
            parent=self.root,
            text="STATUS: IDLE",
            position=(0.28, 0.47, -0.02),
            scale=0.82,
            color=self.c_accent
        )
        self.badge_algo = Text(
            parent=self.root,
            text="ALGO: A* SEARCH",
            position=(0.58, 0.47, -0.02),
            scale=0.82,
            color=self.c_cyan
        )

    # ========================================================
    # 2. LEFT CONTROL PANEL
    # ========================================================
    def _build_left_control_panel(self):
        from ursina import Entity, Text, Button, color, Vec2

        panel_w = 0.38
        panel_h = 0.88
        panel_x = -0.68
        panel_y = -0.03

        # Background card
        self.left_panel = Entity(
            parent=self.root,
            model="quad",
            scale=(panel_w, panel_h),
            position=(panel_x, panel_y, 0),
            color=self.c_bg
        )
        # Subtle border outline
        Entity(
            parent=self.left_panel,
            model="wireframe_quad" if False else "quad",
            scale=(0.995, 0.995),
            position=(0, 0, 0.01),
            color=self.c_border
        )

        start_y = 0.39
        px = panel_x

        # Group 1: Maze Generation
        Text(parent=self.root, text="MAZE GENERATION", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.04

        # Difficulty Buttons (Row of 4)
        diff_items = [
            (MazeDifficulty.EASY, "Easy", -0.13),
            (MazeDifficulty.MEDIUM, "Med", -0.045),
            (MazeDifficulty.HARD, "Hard", 0.04),
            (MazeDifficulty.EXPERT, "Exp", 0.125),
        ]
        for diff_val, label, x_offset in diff_items:
            btn = Button(
                parent=self.root,
                text=label,
                scale=(0.08, 0.032),
                position=(px + x_offset, start_y, -0.02),
                color=self.c_header,
                highlight_color=self.c_accent,
                text_color=self.c_text
            )
            btn.text_entity.scale = 0.72
            btn.on_click = lambda d=diff_val: self._on_diff_clicked(d)
            self.diff_buttons[diff_val] = btn

        start_y -= 0.042
        btn_gen = Button(
            parent=self.root,
            text="GENERATE NEW MAZE",
            scale=(0.34, 0.036),
            position=(px, start_y, -0.02),
            color=color.rgba(0.12, 0.32, 0.55, 1.0),
            highlight_color=self.c_accent,
            text_color=self.c_text
        )
        btn_gen.text_entity.scale = 0.75
        btn_gen.on_click = self.on_generate_maze

        start_y -= 0.055

        # Group 2: AI Algorithm Selection
        Text(parent=self.root, text="SELECT AI SEARCH ALGORITHM", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.04

        algo_items = [
            (AlgorithmType.BFS, "BFS", -0.11),
            (AlgorithmType.DFS, "DFS", 0.0),
            (AlgorithmType.ASTAR, "A* Search", 0.11),
        ]
        for algo_val, label, x_offset in algo_items:
            btn = Button(
                parent=self.root,
                text=label,
                scale=(0.10, 0.034),
                position=(px + x_offset, start_y, -0.02),
                color=self.c_header,
                highlight_color=self.c_accent,
                text_color=self.c_text
            )
            btn.text_entity.scale = 0.75
            btn.on_click = lambda a=algo_val: self._on_algo_clicked(a)
            self.algo_buttons[algo_val] = btn

        start_y -= 0.055

        # Group 3: Simulation Controls
        Text(parent=self.root, text="SIMULATION EXECUTION", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.04

        # "Visualize Search" & "Start Robot"
        btn_vis = Button(
            parent=self.root,
            text="VISUALIZE SEARCH",
            scale=(0.165, 0.036),
            position=(px - 0.085, start_y, -0.02),
            color=color.rgba(0.15, 0.40, 0.70, 1.0),
            highlight_color=self.c_accent,
            text_color=self.c_text
        )
        btn_vis.text_entity.scale = 0.68
        btn_vis.on_click = self.on_visualize_search

        btn_start = Button(
            parent=self.root,
            text="START ROBOT",
            scale=(0.165, 0.036),
            position=(px + 0.085, start_y, -0.02),
            color=color.rgba(0.10, 0.58, 0.35, 1.0),
            highlight_color=color.rgba(0.2, 0.8, 0.4, 1.0),
            text_color=self.c_text
        )
        btn_start.text_entity.scale = 0.72
        btn_start.on_click = self.on_start_robot

        start_y -= 0.042

        # "Pause / Resume" & "Reset"
        self.btn_pause = Button(
            parent=self.root,
            text="PAUSE",
            scale=(0.165, 0.034),
            position=(px - 0.085, start_y, -0.02),
            color=self.c_header,
            highlight_color=self.c_accent,
            text_color=self.c_text
        )
        self.btn_pause.text_entity.scale = 0.72
        self.btn_pause.on_click = self._toggle_pause_resume

        btn_reset = Button(
            parent=self.root,
            text="RESET",
            scale=(0.165, 0.034),
            position=(px + 0.085, start_y, -0.02),
            color=color.rgba(0.45, 0.15, 0.20, 1.0),
            highlight_color=color.rgba(0.7, 0.2, 0.25, 1.0),
            text_color=self.c_text
        )
        btn_reset.text_entity.scale = 0.72
        btn_reset.on_click = self.on_reset

        start_y -= 0.055

        # Group 4: Simulation Speed
        Text(parent=self.root, text="SIMULATION SPEED", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.038

        speeds = [
            (SimulationSpeed.SLOW, "Slow", -0.11),
            (SimulationSpeed.NORMAL, "Normal", 0.0),
            (SimulationSpeed.FAST, "Fast", 0.11),
        ]
        for spd_val, label, x_offset in speeds:
            btn = Button(
                parent=self.root,
                text=label,
                scale=(0.10, 0.032),
                position=(px + x_offset, start_y, -0.02),
                color=self.c_header,
                highlight_color=self.c_accent,
                text_color=self.c_text
            )
            btn.text_entity.scale = 0.72
            btn.on_click = lambda s=spd_val: self._on_speed_clicked(s)
            self.speed_buttons[spd_val] = btn

        start_y -= 0.055

        # Group 5: Advanced Robotics Tools
        Text(parent=self.root, text="ROBOTICS & BENCHMARK TOOLS", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.04

        btn_compare = Button(
            parent=self.root,
            text="COMPARE ALL 3 ALGORITHMS",
            scale=(0.34, 0.036),
            position=(px, start_y, -0.02),
            color=color.rgba(0.40, 0.18, 0.65, 1.0),
            highlight_color=color.rgba(0.55, 0.25, 0.85, 1.0),
            text_color=self.c_text
        )
        btn_compare.text_entity.scale = 0.75
        btn_compare.on_click = self.on_compare_algorithms

        start_y -= 0.042

        # Dynamic Obstacle Placement Mode Toggle
        self.btn_obstacle = Button(
            parent=self.root,
            text="DYNAMIC OBSTACLE: OFF (CLICK)",
            scale=(0.34, 0.034),
            position=(px, start_y, -0.02),
            color=self.c_header,
            highlight_color=self.c_orange,
            text_color=self.c_text
        )
        self.btn_obstacle.text_entity.scale = 0.70
        self.btn_obstacle.on_click = self._toggle_dynamic_obstacle_mode

        start_y -= 0.055

        # Group 6: Camera View Controls
        Text(parent=self.root, text="CAMERA PERSPECTIVE", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.038

        cams = [
            ("ORBIT", "3D Orbit", -0.11),
            ("TOP_DOWN", "Top-Down", 0.0),
            ("FOLLOW", "Follow Bot", 0.11),
        ]
        for mode_key, label, x_offset in cams:
            btn = Button(
                parent=self.root,
                text=label,
                scale=(0.10, 0.032),
                position=(px + x_offset, start_y, -0.02),
                color=self.c_header,
                highlight_color=self.c_accent,
                text_color=self.c_text
            )
            btn.text_entity.scale = 0.70
            btn.on_click = lambda m=mode_key: self._on_cam_clicked(m)
            self.cam_buttons[mode_key] = btn

    # ========================================================
    # 3. RIGHT TELEMETRY & METRICS PANEL
    # ========================================================
    def _build_right_telemetry_panel(self):
        from ursina import Entity, Text, color

        panel_w = 0.38
        panel_h = 0.88
        panel_x = 0.68
        panel_y = -0.03

        # Background card
        self.right_panel = Entity(
            parent=self.root,
            model="quad",
            scale=(panel_w, panel_h),
            position=(panel_x, panel_y, 0),
            color=self.c_bg
        )

        px = panel_x
        start_y = 0.39

        # Card 1: Live Robot Telemetry & Forward Sensor
        Text(parent=self.root, text="LIVE ROBOT TELEMETRY", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.032

        self.txt_robot_pos = Text(parent=self.root, text="Grid Position: (1, 1)", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.025
        self.txt_robot_heading = Text(parent=self.root, text="Heading: SOUTH", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.025
        self.txt_dist_goal = Text(parent=self.root, text="Distance to Goal: --", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.025
        self.txt_cells_travelled = Text(parent=self.root, text="Cells Travelled: 0", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.028

        # Obstacle Sensor Status Readout
        self.txt_sensor_status = Text(
            parent=self.root,
            text="SENSOR: CLEAR | Dist: 4.0 u",
            position=(px - 0.17, start_y, -0.02),
            scale=0.75,
            color=self.c_cyan
        )
        start_y -= 0.045

        # Card 2: Algorithm Performance Metrics
        Text(parent=self.root, text="SEARCH PERFORMANCE METRICS", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.032

        self.txt_exec_time = Text(parent=self.root, text="Execution Time: -- ms", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.025
        self.txt_nodes_explored = Text(parent=self.root, text="Visited Nodes: 0", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.025
        self.txt_path_length = Text(parent=self.root, text="Final Path Length: -- steps", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_text)
        start_y -= 0.045

        # Card 3: Algorithm Explanation
        Text(parent=self.root, text="ALGORITHM CHARACTERISTICS", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.030

        self.txt_algo_name = Text(parent=self.root, text="A* Search Algorithm", position=(px - 0.17, start_y, -0.02), scale=0.72, color=self.c_cyan)
        start_y -= 0.024
        self.txt_algo_ds = Text(parent=self.root, text="Data Structure: Min-Priority Queue", position=(px - 0.17, start_y, -0.02), scale=0.68, color=self.c_muted)
        start_y -= 0.022
        self.txt_algo_guarantee = Text(parent=self.root, text="Shortest Path: YES (Optimal)", position=(px - 0.17, start_y, -0.02), scale=0.68, color=color.rgba(0.2, 0.9, 0.4, 1.0))
        start_y -= 0.022
        self.txt_algo_complexity = Text(parent=self.root, text="Time: O(E log V) | Space: O(V)", position=(px - 0.17, start_y, -0.02), scale=0.68, color=self.c_muted)
        start_y -= 0.045

        # Card 4: Live Simulation Event Log
        Text(parent=self.root, text="SIMULATION EVENT LOG", position=(px - 0.17, start_y, -0.02), scale=0.8, color=self.c_accent)
        start_y -= 0.032

        self.log_text_entities: List[Text] = []
        for i in range(5):
            te = Text(
                parent=self.root,
                text="--",
                position=(px - 0.17, start_y, -0.02),
                scale=0.65,
                color=self.c_muted
            )
            self.log_text_entities.append(te)
            start_y -= 0.024

    # ========================================================
    # 4. COMPARISON MODAL POPUP
    # ========================================================
    def _build_comparison_modal(self):
        from ursina import Entity, Text, Button, color

        # Centered pop-up dialog (initially disabled/hidden)
        self.modal_root = Entity(parent=self.root, name="Comparison_Modal_Root", enabled=False)

        # Dark overlay
        self.modal_overlay = Entity(
            parent=self.modal_root,
            model="quad",
            scale=(2.0, 2.0),
            position=(0, 0, -0.1),
            color=color.rgba(0.02, 0.04, 0.08, 0.75)
        )

        # Dialog Box
        self.modal_box = Entity(
            parent=self.modal_root,
            model="quad",
            scale=(1.05, 0.72),
            position=(0, 0, -0.12),
            color=color.rgba(0.07, 0.11, 0.18, 0.98)
        )
        # Header bar on dialog
        Entity(
            parent=self.modal_box,
            model="quad",
            scale=(1.0, 0.14),
            position=(0, 0.43, -0.01),
            color=self.c_header
        )
        # Accent line
        Entity(
            parent=self.modal_box,
            model="quad",
            scale=(1.0, 0.015),
            position=(0, 0.36, -0.012),
            color=self.c_accent
        )

        Text(
            parent=self.modal_root,
            text="AI SEARCH ALGORITHMS COMPARISON BENCHMARK",
            position=(-0.44, 0.31, -0.14),
            scale=1.0,
            color=self.c_cyan
        )

        # Comparison Table Header
        header_str = f"{'Algorithm':<12} | {'Time (ms)':<10} | {'Visited Nodes':<14} | {'Path Length':<12} | {'Optimality':<10}"
        self.txt_modal_table_header = Text(
            parent=self.modal_root,
            text=header_str,
            position=(-0.46, 0.22, -0.14),
            scale=0.82,
            color=self.c_accent
        )

        # Divider line
        Text(
            parent=self.modal_root,
            text="-" * 75,
            position=(-0.46, 0.19, -0.14),
            scale=0.80,
            color=self.c_border
        )

        # Table rows for BFS, DFS, A*
        self.txt_modal_rows = []
        row_y = 0.15
        for _ in range(3):
            tr = Text(
                parent=self.modal_root,
                text="",
                position=(-0.46, row_y, -0.14),
                scale=0.80,
                color=self.c_text
            )
            self.txt_modal_rows.append(tr)
            row_y -= 0.04

        # Insights summary
        self.txt_modal_insights = Text(
            parent=self.modal_root,
            text="Insights: A* explores significantly fewer nodes than BFS while guaranteeing the optimal shortest path.\nDFS explores deeply and rarely finds the shortest path in mazes.",
            position=(-0.46, -0.03, -0.14),
            scale=0.72,
            color=self.c_muted
        )

        self.txt_modal_export_notice = Text(
            parent=self.modal_root,
            text="Results exported to results/algorithm_comparison.csv & results/algorithm_comparison.png",
            position=(-0.46, -0.12, -0.14),
            scale=0.70,
            color=self.c_cyan
        )

        # Close button
        btn_close = Button(
            parent=self.modal_root,
            text="CLOSE BENCHMARK",
            scale=(0.30, 0.045),
            position=(0, -0.25, -0.14),
            color=color.rgba(0.12, 0.35, 0.65, 1.0),
            highlight_color=self.c_accent,
            text_color=self.c_text
        )
        btn_close.text_entity.scale = 0.8
        btn_close.on_click = self.hide_comparison_modal

    # ========================================================
    # EVENT HANDLERS & UPDATERS
    # ========================================================
    def _on_algo_clicked(self, algo: AlgorithmType):
        self.current_algo = algo
        self.update_active_algo_buttons(algo)
        self.badge_algo.text = f"ALGO: {algo.value}"
        self.update_algorithm_info_display(algo)
        self.on_select_algorithm(algo)

    def _on_diff_clicked(self, diff: MazeDifficulty):
        self.current_diff = diff
        self.update_active_diff_buttons(diff)
        self.on_select_difficulty(diff)

    def _on_speed_clicked(self, speed: SimulationSpeed):
        self.current_speed = speed
        self.update_active_speed_buttons(speed)
        self.on_select_speed(speed)

    def _on_cam_clicked(self, mode: str):
        self.on_change_camera_preset(mode)
        for m, btn in self.cam_buttons.items():
            btn.color = self.c_accent if m == mode else self.c_header

    def _toggle_pause_resume(self):
        if not self.is_paused:
            self.is_paused = True
            if self.btn_pause:
                self.btn_pause.text = "RESUME"
                self.btn_pause.color = self.c_orange
            self.on_pause_robot()
        else:
            self.is_paused = False
            if self.btn_pause:
                self.btn_pause.text = "PAUSE"
                self.btn_pause.color = self.c_header
            self.on_resume_robot()

    def _toggle_dynamic_obstacle_mode(self):
        active = self.on_toggle_dynamic_obstacle()
        self.is_obstacle_mode_active = active
        if self.btn_obstacle:
            if active:
                self.btn_obstacle.text = "OBSTACLE MODE: ON (CLICK MAZE)"
                self.btn_obstacle.color = self.c_orange
            else:
                self.btn_obstacle.text = "DYNAMIC OBSTACLE: OFF (CLICK)"
                self.btn_obstacle.color = self.c_header

    def update_active_algo_buttons(self, active_algo: AlgorithmType):
        for algo, btn in self.algo_buttons.items():
            if algo == active_algo:
                btn.color = self.c_accent
                btn.text_color = self.c_header
            else:
                btn.color = self.c_header
                btn.text_color = self.c_text

    def update_active_diff_buttons(self, active_diff: MazeDifficulty):
        for diff, btn in self.diff_buttons.items():
            if diff == active_diff:
                btn.color = self.c_accent
                btn.text_color = self.c_header
            else:
                btn.color = self.c_header
                btn.text_color = self.c_text

    def update_active_speed_buttons(self, active_speed: SimulationSpeed):
        for spd, btn in self.speed_buttons.items():
            if spd == active_speed:
                btn.color = self.c_accent
                btn.text_color = self.c_header
            else:
                btn.color = self.c_header
                btn.text_color = self.c_text

    def update_algorithm_info_display(self, algo: AlgorithmType):
        info = ALGORITHM_INFO[algo]
        self.txt_algo_name.text = info["name"]
        self.txt_algo_ds.text = f"Data Structure: {info['data_structure']}"
        self.txt_algo_guarantee.text = f"Shortest Path: {info['shortest_path']}"
        self.txt_algo_complexity.text = f"Complexity: {info['time_complexity']}"

    def update_robot_status(self, state: RobotState):
        from ursina import color
        self.badge_status.text = f"STATUS: {state.value}"
        if state == RobotState.MOVING:
            self.badge_status.color = color.rgba(0.2, 0.9, 0.4, 1.0)
        elif state == RobotState.SEARCHING:
            self.badge_status.color = self.c_cyan
        elif state == RobotState.REPLANNING:
            self.badge_status.color = self.c_orange
        elif state == RobotState.BLOCKED:
            self.badge_status.color = color.rgba(0.95, 0.2, 0.2, 1.0)
        elif state == RobotState.GOAL_REACHED:
            self.badge_status.color = color.rgba(0.1, 0.95, 0.5, 1.0)
        else:
            self.badge_status.color = self.c_accent

    def update_telemetry(
        self,
        grid_pos: tuple,
        heading_name: str,
        dist_goal: int,
        cells_travelled: int,
        sensor_dist: float,
        sensor_status: str,
        is_blocked: bool
    ):
        from ursina import color
        self.txt_robot_pos.text = f"Grid Position: {grid_pos}"
        self.txt_robot_heading.text = f"Heading: {heading_name}"
        self.txt_dist_goal.text = f"Distance to Goal: {dist_goal} units"
        self.txt_cells_travelled.text = f"Cells Travelled: {cells_travelled}"

        status_str = f"SENSOR: {sensor_status} | Dist: {sensor_dist:.1f} u"
        self.txt_sensor_status.text = status_str
        if is_blocked or sensor_status == "BLOCKED":
            self.txt_sensor_status.color = color.rgba(0.95, 0.2, 0.2, 1.0)
        elif sensor_status == "CAUTION":
            self.txt_sensor_status.color = self.c_orange
        else:
            self.txt_sensor_status.color = self.c_cyan

    def update_search_metrics(self, exec_time_ms: float, visited_count: int, path_length: int):
        self.txt_exec_time.text = f"Execution Time: {exec_time_ms:.2f} ms"
        self.txt_nodes_explored.text = f"Visited Nodes: {visited_count}"
        self.txt_path_length.text = f"Final Path Length: {path_length} steps"

    def add_log_event(self, message: str):
        timestamp = datetime.now().strftime("%H:%M:%S")
        formatted = f"[{timestamp}] {message}"
        self.log_messages.append(formatted)
        if len(self.log_messages) > 10:
            self.log_messages.pop(0)

        # Refresh display with latest 5 events
        recent = self.log_messages[-5:]
        for i, te in enumerate(self.log_text_entities):
            if i < len(recent):
                te.text = recent[len(recent) - 1 - i]
            else:
                te.text = "--"

    def show_comparison_results(self, data: List[AlgorithmComparisonData]):
        """Populates and opens the comparison benchmark modal dialog."""
        for i, row in enumerate(data):
            if i < len(self.txt_modal_rows):
                optimality = "Shortest" if row.algorithm in ("BFS", "A*") else "Suboptimal"
                row_str = f"{row.algorithm:<12} | {row.execution_time_ms:>8.2f} ms | {row.visited_nodes:>14} | {row.path_length:>9} stp | {optimality:<10}"
                self.txt_modal_rows[i].text = row_str

        self.modal_root.enabled = True
        self.add_log_event("Comparison benchmark complete. Bar charts and CSV generated.")

    def hide_comparison_modal(self):
        self.modal_root.enabled = False
