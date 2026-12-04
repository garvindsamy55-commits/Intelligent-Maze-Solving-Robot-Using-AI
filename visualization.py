"""
3D Visualization and Scene Management.
Renders the 3D maze, floor tiles, start/goal beacons, exploration wave,
final path ribbon, dynamic obstacle blocks, and multi-mode camera controller.
"""

from typing import List, Tuple, Dict, Set, Optional, Callable
from config import Colors, MazeDifficulty
from maze_generator import MazeData


_cylinder_model = None

def get_cylinder_model():
    global _cylinder_model
    if _cylinder_model is None:
        from ursina.models.procedural.cylinder import Cylinder
        _cylinder_model = Cylinder(resolution=12)
    return _cylinder_model


class MazeVisualizer3D:
    """
    Renders and manages the complete 3D environment:
    - Base laboratory floor and perimeter
    - 3D Wall blocks
    - Start & Destination holographic beacons
    - Explored nodes (Blue tiles)
    - Calculated path (Golden Yellow markers)
    - Dynamic obstacle markers
    """

    def __init__(self, on_cell_clicked: Optional[Callable[[int, int], None]] = None):
        from ursina import Entity, Vec3, color, camera, DirectionalLight, AmbientLight

        self.on_cell_clicked = on_cell_clicked

        # Root containers
        self.root = Entity(name="Maze_Visualizer_Root")
        self.wall_parent = Entity(name="Walls_Container", parent=self.root)
        self.floor_parent = Entity(name="Floor_Container", parent=self.root)
        self.explored_parent = Entity(name="Explored_Container", parent=self.root)
        self.path_parent = Entity(name="Path_Container", parent=self.root)
        self.obstacle_parent = Entity(name="Obstacle_Container", parent=self.root)

        # Entity tracking dictionaries
        self.wall_entities: Dict[Tuple[int, int], Entity] = {}
        self.floor_entities: Dict[Tuple[int, int], Entity] = {}
        self.explored_entities: Dict[Tuple[int, int], Entity] = {}
        self.path_entities: Dict[Tuple[int, int], Entity] = {}
        self.obstacle_entities: Dict[Tuple[int, int], Entity] = {}

        self.start_marker: Optional[Entity] = None
        self.goal_marker: Optional[Entity] = None
        self.current_scan_marker: Optional[Entity] = None

        # Grid offsets for centering at (0, 0, 0)
        self.offset_x = 0.0
        self.offset_z = 0.0
        self.maze_width = 0
        self.maze_height = 0

        # Setup scene lighting
        self._setup_lighting()

    def _setup_lighting(self):
        from ursina import DirectionalLight, AmbientLight, Vec3, color
        # Clean futuristic lighting
        self.dir_light = DirectionalLight(
            parent=self.root,
            y=20,
            z=-15,
            x=10,
            shadows=False,
            rotation=(50, -30, 0)
        )
        self.ambient_light = AmbientLight(
            parent=self.root,
            color=color.rgba(0.4, 0.45, 0.55, 1.0)
        )

    def grid_to_world(self, x: int, y: int):
        from ursina import Vec3
        return Vec3((x - self.offset_x) * 1.0, 0.0, (y - self.offset_z) * 1.0)

    def build_maze(self, maze_data: MazeData):
        """Constructs 3D walls, floor, start beacon, and goal beacon."""
        from ursina import Entity, Vec3, color, destroy

        self.clear_all()

        self.maze_width = maze_data.width
        self.maze_height = maze_data.height
        self.offset_x = (maze_data.width - 1) / 2.0
        self.offset_z = (maze_data.height - 1) / 2.0

        wall_col = color.rgba(*Colors.WALL_GREY)
        floor_col = color.rgba(*Colors.FLOOR_CHARCOAL)
        grid_border_col = color.rgba(*Colors.PANEL_BORDER)

        # Base platform under the maze
        platform_width = maze_data.width + 3.0
        platform_height = maze_data.height + 3.0
        self.lab_platform = Entity(
            parent=self.floor_parent,
            model="cube",
            scale=(platform_width, 0.2, platform_height),
            position=(0, -0.15, 0),
            color=color.rgba(*Colors.DARK_NAVY_BG)
        )

        # Construct floor and walls
        for y in range(maze_data.height):
            for x in range(maze_data.width):
                w_pos = self.grid_to_world(x, y)
                cell_type = maze_data.grid[y][x]

                if cell_type == 1:
                    # Wall block
                    wall = Entity(
                        parent=self.wall_parent,
                        model="cube",
                        scale=(0.96, 1.0, 0.96),
                        position=Vec3(w_pos.x, 0.5, w_pos.z),
                        color=wall_col
                    )
                    # Add top rim accent for high-tech aesthetic
                    Entity(
                        parent=wall,
                        model="cube",
                        scale=(1.02, 0.08, 1.02),
                        position=(0, 0.48, 0),
                        color=color.rgba(*Colors.PANEL_HEADER)
                    )
                    self.wall_entities[(x, y)] = wall
                else:
                    # Walkable floor tile (Clickable for dynamic obstacle placement)
                    floor_tile = Entity(
                        parent=self.floor_parent,
                        model="cube",
                        scale=(0.94, 0.06, 0.94),
                        position=Vec3(w_pos.x, 0.0, w_pos.z),
                        color=floor_col,
                        collider="box"
                    )
                    # Attach grid coordinate data to tile
                    floor_tile.grid_coord = (x, y)
                    self.floor_entities[(x, y)] = floor_tile

        # Build Start and Goal Beacons
        self._build_beacons(maze_data.start, maze_data.goal)

        # Build current scan indicator
        self.current_scan_marker = Entity(
            parent=self.root,
            model="cube",
            scale=(0.88, 0.12, 0.88),
            position=Vec3(0, -10, 0),  # hidden initially
            color=color.rgba(*Colors.CURRENT_CYAN)
        )

    def _build_beacons(self, start: Tuple[int, int], goal: Tuple[int, int]):
        from ursina import Entity, Vec3, color

        # Start Beacon (Emerald Green)
        sp = self.grid_to_world(start[0], start[1])
        self.start_marker = Entity(
            parent=self.root,
            model="cube",
            scale=(0.92, 0.08, 0.92),
            position=Vec3(sp.x, 0.04, sp.z),
            color=color.rgba(*Colors.START_GREEN)
        )
        # Glowing vertical start beacon pillar
        Entity(
            parent=self.start_marker,
            model=get_cylinder_model(),
            scale=(0.14, 8.0, 0.14),
            position=(0, 4.0, 0),
            color=color.rgba(0.1, 0.9, 0.4, 0.35)
        )

        # Destination Beacon (Vivid Red Target)
        gp = self.grid_to_world(goal[0], goal[1])
        self.goal_marker = Entity(
            parent=self.root,
            model="cube",
            scale=(0.92, 0.08, 0.92),
            position=Vec3(gp.x, 0.04, gp.z),
            color=color.rgba(*Colors.DESTINATION_RED)
        )
        # Goal beacon holographic target rings
        Entity(
            parent=self.goal_marker,
            model=get_cylinder_model(),
            scale=(0.14, 8.0, 0.14),
            position=(0, 4.0, 0),
            color=color.rgba(0.95, 0.2, 0.2, 0.35)
        )
        Entity(
            parent=self.goal_marker,
            model="sphere",
            scale=(0.3, 0.3, 0.3),
            position=(0, 0.8, 0),
            color=color.rgba(*Colors.DESTINATION_RED)
        )

    def add_explored_cell(self, x: int, y: int):
        """Displays visual blue glow on explored grid cell."""
        from ursina import Entity, Vec3, color

        if (x, y) in self.explored_entities:
            return

        pos = self.grid_to_world(x, y)
        tile = Entity(
            parent=self.explored_parent,
            model="cube",
            scale=(0.90, 0.07, 0.90),
            position=Vec3(pos.x, 0.035, pos.z),
            color=color.rgba(*Colors.EXPLORED_BLUE)
        )
        self.explored_entities[(x, y)] = tile

    def set_current_examining_cell(self, x: int, y: int):
        """Moves the glowing cyan scanning marker to the cell currently being analyzed."""
        from ursina import Vec3
        if self.current_scan_marker:
            pos = self.grid_to_world(x, y)
            self.current_scan_marker.position = Vec3(pos.x, 0.08, pos.z)

    def hide_current_examining_cell(self):
        from ursina import Vec3
        if self.current_scan_marker:
            self.current_scan_marker.position = Vec3(0, -10, 0)

    def show_final_path(self, path: List[Tuple[int, int]]):
        """Renders the golden yellow final calculated path strip."""
        from ursina import Entity, Vec3, color, destroy

        self.clear_path()

        yellow_col = color.rgba(*Colors.PATH_YELLOW)
        for i, (x, y) in enumerate(path):
            pos = self.grid_to_world(x, y)
            tile = Entity(
                parent=self.path_parent,
                model="cube",
                scale=(0.78, 0.09, 0.78),
                position=Vec3(pos.x, 0.05, pos.z),
                color=yellow_col
            )
            # Center path node dot
            Entity(
                parent=tile,
                model=get_cylinder_model(),
                scale=(0.3, 0.2, 0.3),
                position=(0, 0.1, 0),
                color=color.rgba(1.0, 1.0, 1.0, 0.8)
            )
            self.path_entities[(x, y)] = tile

    def set_dynamic_obstacle(self, x: int, y: int, is_blocked: bool):
        """Visually adds or removes a dynamic obstacle at (x, y)."""
        from ursina import Entity, Vec3, color, destroy

        if is_blocked:
            if (x, y) not in self.obstacle_entities:
                pos = self.grid_to_world(x, y)
                obstacle = Entity(
                    parent=self.obstacle_parent,
                    model="cube",
                    scale=(0.95, 1.05, 0.95),
                    position=Vec3(pos.x, 0.525, pos.z),
                    color=color.rgba(*Colors.DYNAMIC_OBSTACLE)
                )
                # Warning striped top plate
                Entity(
                    parent=obstacle,
                    model="cube",
                    scale=(1.0, 0.08, 1.0),
                    position=(0, 0.5, 0),
                    color=color.rgba(1.0, 0.9, 0.1, 1.0)
                )
                self.obstacle_entities[(x, y)] = obstacle
        else:
            if (x, y) in self.obstacle_entities:
                destroy(self.obstacle_entities[(x, y)])
                del self.obstacle_entities[(x, y)]

    def clear_search_visuals(self):
        """Clears explored cells and final path while preserving maze structure."""
        from ursina import destroy
        for tile in self.explored_entities.values():
            destroy(tile)
        self.explored_entities.clear()

        self.clear_path()
        self.hide_current_examining_cell()

    def clear_path(self):
        from ursina import destroy
        for tile in self.path_entities.values():
            destroy(tile)
        self.path_entities.clear()

    def clear_all(self):
        """Completely purges all entities from the scene."""
        from ursina import destroy
        for w in self.wall_entities.values():
            destroy(w)
        self.wall_entities.clear()

        for f in self.floor_entities.values():
            destroy(f)
        self.floor_entities.clear()

        for o in self.obstacle_entities.values():
            destroy(o)
        self.obstacle_entities.clear()

        self.clear_search_visuals()

        if self.start_marker:
            destroy(self.start_marker)
            self.start_marker = None
        if self.goal_marker:
            destroy(self.goal_marker)
            self.goal_marker = None
        if self.current_scan_marker:
            destroy(self.current_scan_marker)
            self.current_scan_marker = None


class CameraController3D:
    """
    Advanced camera controller supporting:
    - Orbit view (Mouse drag + wheel zoom)
    - Top-Down 2D Tactical View
    - Third-Person Robot Tracking View
    """

    def __init__(self):
        from ursina import camera, Vec3
        self.mode = "ORBIT"  # "ORBIT", "TOP_DOWN", "FOLLOW"
        self.camera_pivot = camera
        self.distance = 25.0
        self.target_position = Vec3(0, 0, 0)
        self.pitch = 50.0
        self.yaw = 0.0

    def setup_for_maze(self, width: int, height: int):
        from ursina import camera, Vec3
        # Adjust camera distance dynamically according to maze dimensions
        max_dim = max(width, height)
        self.distance = max_dim * 1.45 + 5.0
        self.target_position = Vec3(0, 0, 0)
        self.set_preset("ORBIT")

    def set_preset(self, preset_name: str):
        from ursina import camera, Vec3
        self.mode = preset_name

        if preset_name == "ORBIT":
            self.pitch = 50.0
            self.yaw = 0.0
            camera.orthographic = False
            self.apply_orbit_transform()
        elif preset_name == "TOP_DOWN":
            self.pitch = 89.9
            self.yaw = 0.0
            camera.orthographic = False
            self.apply_orbit_transform()
        elif preset_name == "FOLLOW":
            self.pitch = 35.0
            camera.orthographic = False

    def apply_orbit_transform(self):
        import math
        from ursina import camera, Vec3

        rad_pitch = math.radians(self.pitch)
        rad_yaw = math.radians(self.yaw)

        # Spherical coordinates
        cx = self.target_position.x + self.distance * math.sin(rad_yaw) * math.cos(rad_pitch)
        cy = self.target_position.y + self.distance * math.sin(rad_pitch)
        cz = self.target_position.z - self.distance * math.cos(rad_yaw) * math.cos(rad_pitch)

        camera.position = Vec3(cx, cy, cz)
        camera.look_at(self.target_position)

    def update_follow(self, robot_world_pos):
        from ursina import camera, Vec3, lerp
        if self.mode == "FOLLOW" and robot_world_pos is not None:
            offset_dist = 6.0
            offset_height = 4.0
            target_cam_pos = Vec3(
                robot_world_pos.x,
                robot_world_pos.y + offset_height,
                robot_world_pos.z - offset_dist
            )
            camera.position = lerp(camera.position, target_cam_pos, 0.1)
            camera.look_at(robot_world_pos + Vec3(0, 0.5, 0))

    def handle_mouse_input(self, dt: float):
        """Allows mouse interaction for camera orbiting and zooming."""
        from ursina import mouse, held_keys

        # Orbit with right mouse button or middle mouse button
        if mouse.right:
            self.yaw += mouse.velocity[0] * 180.0
            self.pitch = max(15.0, min(89.0, self.pitch - mouse.velocity[1] * 120.0))
            if self.mode != "FOLLOW":
                self.apply_orbit_transform()

        # Keyboard camera pan
        pan_speed = self.distance * 0.8 * dt
        if held_keys['q']:
            self.yaw -= 60.0 * dt
            if self.mode != "FOLLOW":
                self.apply_orbit_transform()
        if held_keys['e']:
            self.yaw += 60.0 * dt
            if self.mode != "FOLLOW":
                self.apply_orbit_transform()
