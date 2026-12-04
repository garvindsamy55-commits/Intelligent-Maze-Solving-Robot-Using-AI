"""
3D Autonomous Mobile Robot Entity.
Built with Ursina primitives featuring:
- Sleek robotic chassis with metallic accents
- 4 visible independent wheels
- Front-facing LiDAR/Ultrasonic rangefinder sensor
- Top rotating sensor dome / camera turret
- Glowing blue/cyan LED status indicators
- Directional indicator arrow and dynamic sensor projection ray
- Smooth position and rotation interpolation
"""

import math
from typing import Tuple, Optional
from config import Colors, RobotState, DIRECTION_NAMES


_cylinder_model = None

def get_cylinder_model():
    global _cylinder_model
    if _cylinder_model is None:
        from ursina.models.procedural.cylinder import Cylinder
        _cylinder_model = Cylinder(resolution=12)
    return _cylinder_model


class Robot3D:
    """
    Constructs and controls the 3D autonomous robot in Ursina.
    Provides smooth positional interpolation, heading alignment,
    and dynamic visual sensor feedback.
    """

    def __init__(self, maze_origin_offset: Tuple[float, float] = (0.0, 0.0)):
        # Lazy import ursina so tests can run without full 3D engine if necessary
        from ursina import Entity, Vec3, color

        self.offset_x, self.offset_z = maze_origin_offset
        self.grid_x = 1
        self.grid_y = 1
        self.facing_dir: Tuple[int, int] = (0, 1)  # Default heading South
        self.current_angle_y = 180.0
        self.is_interpolating = False
        self.lerp_timer = 0.0
        self.lerp_duration = 0.15
        self.start_pos_3d = Vec3(0, 0, 0)
        self.target_pos_3d = Vec3(0, 0, 0)
        self.start_angle_y = 0.0
        self.target_angle_y = 0.0

        # Root entity
        self.root = Entity(name="Robot_Root", position=Vec3(0, 0, 0))

        # Main lower chassis (Robotic orange / slate base)
        orange_col = color.rgba(*Colors.ROBOT_ORANGE)
        dark_chassis_col = color.rgba(*Colors.WALL_GREY)
        cyan_col = color.rgba(*Colors.CURRENT_CYAN)
        blue_col = color.rgba(*Colors.ELECTRIC_BLUE)

        self.chassis_base = Entity(
            parent=self.root,
            model="cube",
            scale=(0.74, 0.22, 0.82),
            position=(0, 0.16, 0),
            color=orange_col
        )

        # Upper electronics bay
        self.chassis_top = Entity(
            parent=self.root,
            model="cube",
            scale=(0.56, 0.14, 0.62),
            position=(0, 0.32, -0.04),
            color=dark_chassis_col
        )

        # 4 Visible Wheels
        wheel_col = color.rgba(0.12, 0.14, 0.18, 1.0)
        hub_col = color.rgba(*Colors.NEON_CYAN)

        self.wheels = []
        wheel_positions = [
            (-0.39, 0.14, 0.24),   # Front Left
            (0.39, 0.14, 0.24),    # Front Right
            (-0.39, 0.14, -0.24),  # Rear Left
            (0.39, 0.14, -0.24),   # Rear Right
        ]

        for wx, wy, wz in wheel_positions:
            w = Entity(
                parent=self.root,
                model=get_cylinder_model(),
                scale=(0.14, 0.09, 0.14),
                rotation_z=90,
                position=(wx, wy, wz),
                color=wheel_col
            )
            # Center hubcap
            Entity(
                parent=w,
                model=get_cylinder_model(),
                scale=(0.4, 1.05, 0.4),
                color=hub_col
            )
            self.wheels.append(w)

        # Front Sensor Array (Ultrasonic / LiDAR optics)
        self.sensor_housing = Entity(
            parent=self.root,
            model="cube",
            scale=(0.34, 0.10, 0.12),
            position=(0, 0.22, 0.42),
            color=dark_chassis_col
        )
        self.sensor_eye_left = Entity(
            parent=self.root,
            model=get_cylinder_model(),
            scale=(0.07, 0.08, 0.07),
            rotation_x=90,
            position=(-0.10, 0.22, 0.46),
            color=cyan_col
        )
        self.sensor_eye_right = Entity(
            parent=self.root,
            model=get_cylinder_model(),
            scale=(0.07, 0.08, 0.07),
            rotation_x=90,
            position=(0.10, 0.22, 0.46),
            color=cyan_col
        )

        # Top LiDAR Scanner Dome (Rotates during simulation)
        self.lidar_mount = Entity(
            parent=self.root,
            model=get_cylinder_model(),
            scale=(0.20, 0.08, 0.20),
            position=(0, 0.42, 0),
            color=dark_chassis_col
        )
        self.lidar_turret = Entity(
            parent=self.root,
            model=get_cylinder_model(),
            scale=(0.16, 0.07, 0.16),
            position=(0, 0.48, 0),
            color=blue_col
        )
        self.lidar_lens = Entity(
            parent=self.lidar_turret,
            model="cube",
            scale=(0.06, 0.05, 0.09),
            position=(0, 0, 0.07),
            color=cyan_col
        )

        # Directional Arrow on Roof
        self.direction_arrow = Entity(
            parent=self.root,
            model="quad",
            scale=(0.26, 0.26, 1.0),
            rotation_x=90,
            position=(0, 0.40, 0.15),
            color=cyan_col
        )

        # 4 Corner LED Status Indicators
        self.leds = []
        led_offsets = [
            (-0.32, 0.26, 0.36),
            (0.32, 0.26, 0.36),
            (-0.32, 0.26, -0.36),
            (0.32, 0.26, -0.36),
        ]
        for lx, ly, lz in led_offsets:
            led = Entity(
                parent=self.root,
                model="cube",
                scale=(0.06, 0.06, 0.06),
                position=(lx, ly, lz),
                color=cyan_col
            )
            self.leds.append(led)

        # Forward Sensor Distance Beam (Dynamic line showing laser range)
        self.sensor_beam = Entity(
            parent=self.root,
            model="cube",
            scale=(0.03, 0.03, 1.0),
            position=(0, 0.22, 0.5),
            color=color.rgba(0.0, 0.95, 1.0, 0.45)
        )

    def grid_to_world(self, gx: int, gy: int):
        from ursina import Vec3
        # Grid X maps to 3D X, Grid Y maps to 3D Z
        wx = (gx - self.offset_x) * 1.0
        wz = (gy - self.offset_z) * 1.0
        return Vec3(wx, 0.0, wz)

    def set_origin_offset(self, ox: float, oz: float):
        self.offset_x = ox
        self.offset_z = oz

    def set_grid_pos_instant(self, gx: int, gy: int, facing: Optional[Tuple[int, int]] = None):
        """Immediately teleports robot to specified grid cell without lerping."""
        from ursina import Vec3
        self.grid_x = gx
        self.grid_y = gy
        w_pos = self.grid_to_world(gx, gy)
        self.root.position = w_pos

        if facing is not None:
            self.facing_dir = facing
            self.current_angle_y = self._dir_to_angle(facing)
            self.root.rotation_y = self.current_angle_y

        self.is_interpolating = False

    def start_move_to(self, target_gx: int, target_gy: int, duration: float):
        """Begins smooth positional and rotational lerp to adjacent grid cell."""
        self.is_interpolating = True
        self.lerp_timer = 0.0
        self.lerp_duration = max(0.01, duration)

        # Heading vector
        dx = target_gx - self.grid_x
        dy = target_gy - self.grid_y
        if dx != 0 or dy != 0:
            self.facing_dir = (dx, dy)
            target_rot = self._dir_to_angle(self.facing_dir)
        else:
            target_rot = self.current_angle_y

        self.start_pos_3d = self.root.position
        self.target_pos_3d = self.grid_to_world(target_gx, target_gy)

        self.start_angle_y = self.current_angle_y
        # Normalize angular difference for shortest rotation
        diff = (target_rot - self.start_angle_y + 180) % 360 - 180
        self.target_angle_y = self.start_angle_y + diff

        self.grid_x = target_gx
        self.grid_y = target_gy

    def update_lerp(self, dt: float) -> bool:
        """
        Updates positional interpolation each frame.
        Returns True when interpolation step has finished.
        """
        from ursina import lerp

        # Rotate top LiDAR turret continuously for alive robotic effect
        if hasattr(self, "lidar_turret"):
            self.lidar_turret.rotation_y = (self.lidar_turret.rotation_y + 360 * dt * 2.5) % 360

        if not self.is_interpolating:
            return True

        self.lerp_timer += dt
        t = min(1.0, self.lerp_timer / self.lerp_duration)
        # Smooth ease-in-out curve
        smooth_t = t * t * (3.0 - 2.0 * t)

        # Lerp position and rotation
        self.root.position = lerp(self.start_pos_3d, self.target_pos_3d, smooth_t)
        self.current_angle_y = lerp(self.start_angle_y, self.target_angle_y, smooth_t)
        self.root.rotation_y = self.current_angle_y

        if t >= 1.0:
            self.is_interpolating = False
            self.current_angle_y = self.target_angle_y % 360
            self.root.rotation_y = self.current_angle_y
            return True

        return False

    def update_sensor_beam(self, distance_units: float, is_blocked: bool):
        """Updates the visual forward laser ray representing obstacle detection distance."""
        from ursina import color
        # Clamp beam length between 0.3 and 6.0 units
        beam_len = max(0.2, min(float(distance_units), 6.0))
        self.sensor_beam.scale_z = beam_len
        self.sensor_beam.position_z = 0.42 + (beam_len / 2.0)

        if is_blocked:
            self.sensor_beam.color = color.rgba(1.0, 0.1, 0.1, 0.85)  # Bright Red
            self.set_led_color(color.rgba(1.0, 0.2, 0.2, 1.0))
        elif distance_units <= 2.0:
            self.sensor_beam.color = color.rgba(1.0, 0.7, 0.1, 0.65)  # Warning Amber
            self.set_led_color(color.rgba(1.0, 0.8, 0.2, 1.0))
        else:
            self.sensor_beam.color = color.rgba(0.0, 0.95, 1.0, 0.45)  # Safe Cyan
            self.set_led_color(color.rgba(*Colors.CURRENT_CYAN))

    def set_led_color(self, c):
        for led in self.leds:
            led.color = c

    def get_heading_name(self) -> str:
        return DIRECTION_NAMES.get(self.facing_dir, "SOUTH")

    def _dir_to_angle(self, d: Tuple[int, int]) -> float:
        """Converts (dx, dy) direction to Ursina Y-axis rotation in degrees."""
        dx, dy = d
        if dx == 0 and dy == -1:
            return 0.0     # North (-Z)
        elif dx == 1 and dy == 0:
            return 90.0    # East (+X)
        elif dx == 0 and dy == 1:
            return 180.0   # South (+Z)
        elif dx == -1 and dy == 0:
            return 270.0   # West (-X)
        return 180.0

    def destroy(self):
        from ursina import destroy
        destroy(self.root)
