"""Fixed base-YZ path. Units at this boundary are metres and radians.

The A-group controller-executed MoveL path is reused: one interior blend,
one terminal stop. The virtual intersection B is NOT the arc entry point.
Actual straight lengths L1/L2 and radius r yield B=(L1+r,0), C=(L1+r,L2+r).
Identical commands define the nominal path; measured controller targets and
actual trajectories remain data, never replaced with this nominal geometry.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

MAX_TCP_SPEED_MM_S = 5.0
MAX_TCP_ACCEL_MM_S2 = 100.0
MAX_OBSERVED_TCP_SPEED_MM_S = 20.0
# Ordered J1..J6. Path observation/preflight ceilings doubled by user approval;
# TCP command speed and the fixed 20 mm workspace boundary remain unchanged.
MAX_OBSERVED_JOINT_SPEEDS_DEG_S = (10.0, 10.0, 10.0, 20.0, 10.0, 10.0)


@dataclass
class PathSpeedConfig:
    first_straight_mm: float = 5.0
    second_straight_mm: float = 5.0
    radius_mm: float = 2.0
    y_sign: int = 1
    z_sign: int = 1
    accel_mm_s2: float = 20.0
    return_speed_mm_s: float = 1.0
    pre_hold_s: float = 1.0
    post_hold_s: float = 5.0
    start_tolerance_mm: float = 1.0
    payload_note: str = "沿用示教器当前负载/重心；六次中不更换工具、负载或TCP"

    def validate(self) -> None:
        for name in ("first_straight_mm", "second_straight_mm", "radius_mm",
                     "accel_mm_s2", "return_speed_mm_s", "pre_hold_s", "post_hold_s",
                     "start_tolerance_mm"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"path_speed.{name} 必须是有限正数")
        if self.y_sign not in (-1, 1) or self.z_sign not in (-1, 1):
            raise ValueError("YZ方向只能填写 +1 或 -1")
        if self.accel_mm_s2 > MAX_TCP_ACCEL_MM_S2:
            raise ValueError("路径加速度不可超过100 mm/s²")
        if self.return_speed_mm_s > MAX_TCP_SPEED_MM_S:
            raise ValueError("路径速度不可超过5 mm/s")
        if self.start_tolerance_mm > 2:
            raise ValueError("共同起点允许偏差不可超过2 mm")
        if max(self.first_straight_mm, self.second_straight_mm, self.radius_mm) > 15:
            raise ValueError("路径尺寸过大；各长度不可超过15 mm，且整条路径须通过20 mm检查")
        if max(self.pre_hold_s, self.post_hold_s) > 60:
            raise ValueError("单个静止记录窗口不可超过60秒")
        if not isinstance(self.payload_note, str):
            raise ValueError("负载说明必须是文字")


@dataclass(frozen=True)
class RoundedYZPath:
    start: tuple[float, ...]
    settings: PathSpeedConfig

    def __post_init__(self):
        self.settings.validate()
        if len(self.start) != 6 or not all(math.isfinite(float(v)) for v in self.start):
            raise ValueError("路径起点必须是6个有限TCP位姿分量")

    @property
    def length_mm(self):
        c = self.settings
        return c.first_straight_mm + math.pi * c.radius_mm / 2 + c.second_straight_mm

    def pose(self, y_mm, z_mm):
        p = list(self.start)
        p[1] += self.settings.y_sign * y_mm / 1000
        p[2] += self.settings.z_sign * z_mm / 1000
        return tuple(p)

    @property
    def corner(self):
        return self.pose(self.settings.first_straight_mm + self.settings.radius_mm, 0)

    @property
    def end(self):
        c = self.settings
        return self.pose(c.first_straight_mm + c.radius_mm, c.second_straight_mm + c.radius_mm)

    def at(self, distance_mm):
        """Point on the explicit nominal tangent straight/quarter-circle/straight."""
        c = self.settings
        s = max(0., min(self.length_mm, float(distance_mm)))
        arc = math.pi * c.radius_mm / 2
        if s <= c.first_straight_mm:
            return self.pose(s, 0)
        if s <= c.first_straight_mm + arc:
            angle = (s - c.first_straight_mm) / c.radius_mm
            return self.pose(c.first_straight_mm + c.radius_mm * math.sin(angle),
                             c.radius_mm * (1-math.cos(angle)))
        return self.pose(c.first_straight_mm + c.radius_mm,
                         c.radius_mm + s-c.first_straight_mm-arc)

    def samples(self):
        return [self.at(s) for s in np.linspace(0, self.length_mm,
                                               max(20, math.ceil(self.length_mm/.5)+1))]

    def bound_vertices(self):
        c = self.settings
        return [self.pose(y, z) for y in (0, c.first_straight_mm+c.radius_mm)
                for z in (0, c.second_straight_mm+c.radius_mm)]

    def command(self, speed_mm_s, *, reverse=False):
        self.settings.validate()
        v = float(speed_mm_s)
        if not math.isfinite(v) or not 0 < v <= MAX_TCP_SPEED_MM_S:
            raise ValueError("TCP命令速度必须在(0,5] mm/s内")
        c = self.settings
        endpoint = self.start if reverse else self.end
        return [list(self.corner) + [v/1000, c.accel_mm_s2/1000, c.radius_mm/1000],
                list(endpoint) + [v/1000, c.accel_mm_s2/1000, 0.0]]

    def timeout_s(self, speed_mm_s, speed_scaling=1.):
        # A controller speed slider changes duration, not the nominal path.
        scaling = float(speed_scaling)
        if not math.isfinite(scaling) or scaling <= 0:
            raise ValueError("控制器速度缩放为0或无效，不能启动运动")
        v = float(speed_mm_s) * min(1., scaling)
        return 5 + 2 * (self.length_mm/v + v/self.settings.accel_mm_s2)

    def phase_at_pose(self, pose):
        c = self.settings
        y = (float(pose[1])-self.start[1])*1000*c.y_sign
        z = (float(pose[2])-self.start[2])*1000*c.z_sign
        if y < c.first_straight_mm and abs(z) < c.radius_mm/2:
            return "straight_y"
        if z <= c.radius_mm:
            return "corner"
        return "straight_z"

    def to_dict(self):
        from dataclasses import asdict
        return {"frame": "robot_base_YZ", "start_tcp": self.start,
                "virtual_corner_tcp": self.corner, "end_tcp": self.end,
                "length_mm": self.length_mm, "settings": asdict(self.settings),
                "controller_motion": "moveL_path_one_blend_terminal_stop",
                "geometry_kind": "fixed_nominal_path_actual_controller_trajectory_recorded"}
