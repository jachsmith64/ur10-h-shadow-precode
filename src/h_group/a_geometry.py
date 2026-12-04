"""A nominal geometry only. This file has no robot or motion handle."""
from typing import Any
import math
from sj_pretest.vendor import config
from sj_pretest.vendor.robot import (Waypoint,_finite_positive,_direction_sign,_validate_speed_mm_s,
    _offset_pose,_relative_parameters_for_json,build_relative_workspace_limits,validate_trajectory)
def build_relative_motion_trajectory(
    experiment_mode: str,
    start_pose: list[float],
    parameters: dict[str, Any],
) -> tuple[list[Waypoint], dict[str, Any]]:
    """
    根据本次实际 TCP 起点 A 和 UI 参数生成三种相对运动轨迹。

    输出的最后一个 Waypoint 始终回到 A，且所有点保持 A 的 Rx/Ry/Rz。
    """

    mode_aliases = {
        "x_line": "x_line_experiment",
        "xy_line": "xy_line_experiment",
        "l_shape": "xy_l_experiment",
    }
    experiment_mode = mode_aliases.get(experiment_mode, experiment_mode)

    acceleration = _finite_positive(
        "acceleration_m_s2",
        float(parameters.get("acceleration_m_s2", config.ROBOT_EXPERIMENT_ACCELERATION_M_S2)),
    )
    x_direction = str(parameters.get("x_direction", "+X"))
    y_direction = str(parameters.get("y_direction", "+Y"))
    sign_x = _direction_sign(x_direction, "X")
    sign_y = _direction_sign(y_direction, "Y")
    blend_m = float(parameters.get("blend_mm", config.ROBOT_RELATIVE_BLEND_MM)) / 1000.0
    if not math.isfinite(blend_m) or blend_m < 0:
        raise ValueError("blend_mm 必须是有限非负数。")

    point_a = Waypoint(
        "A",
        list(start_pose),
        config.ROBOT_EXPERIMENT_DEFAULT_SPEED_MM_S / 1000.0,
        acceleration,
        0.0,
    )
    waypoints: list[Waypoint]
    computed: dict[str, Any] = {
        "experiment_mode": experiment_mode,
        "start_pose_a": list(start_pose),
        "relative_workspace_limits_m": build_relative_workspace_limits(start_pose),
        "x_direction": x_direction,
        "y_direction": y_direction,
        "acceleration_m_s2": acceleration,
        "input_parameters": _relative_parameters_for_json(parameters),
    }

    if experiment_mode == "x_line_experiment":
        speed_m_s = _validate_speed_mm_s(
            "speed_mm_s",
            float(parameters.get("speed_mm_s", config.ROBOT_EXPERIMENT_DEFAULT_SPEED_MM_S)),
        )
        legacy_total_time_s = float(parameters.get("total_time_s", 0.0))
        fallback_one_way_time_s = (
            legacy_total_time_s / 2.0
            if "total_time_s" in parameters
            else config.ROBOT_EXPERIMENT_DEFAULT_X_LINE_ONE_WAY_TIME_S
        )
        one_way_time_s = _finite_positive(
            "one_way_time_s",
            float(parameters.get("one_way_time_s", fallback_one_way_time_s)),
        )
        if one_way_time_s > config.ROBOT_EXPERIMENT_MAX_TOTAL_TIME_S:
            raise ValueError("one_way_time_s 超出允许上限。")
        distance_m = speed_m_s * one_way_time_s
        point_b = Waypoint(
            "B",
            _offset_pose(start_pose, sign_x * distance_m, 0.0),
            speed_m_s,
            acceleration,
            0.0,
        )
        point_a_return = Waypoint("A_return", list(start_pose), speed_m_s, acceleration, 0.0)
        waypoints = [point_a, point_b, point_a_return]
        computed.update(
            {
                "one_way_time_s": one_way_time_s,
                "nominal_total_motion_time_s": 2.0 * one_way_time_s,
                "nominal_one_way_distance_mm": distance_m * 1000.0,
                "one_way_distance_m": distance_m,
                "dx_m": sign_x * distance_m,
                "dy_m": 0.0,
                "point_b": point_b.pose,
            }
        )
    elif experiment_mode == "xy_line_experiment":
        speed_m_s = _validate_speed_mm_s(
            "speed_mm_s",
            float(parameters.get("speed_mm_s", config.ROBOT_EXPERIMENT_DEFAULT_SPEED_MM_S)),
        )
        legacy_total_time_s = float(parameters.get("total_time_s", 0.0))
        fallback_one_way_time_s = (
            legacy_total_time_s / 2.0
            if "total_time_s" in parameters
            else config.ROBOT_EXPERIMENT_DEFAULT_XY_LINE_ONE_WAY_TIME_S
        )
        one_way_time_s = _finite_positive(
            "one_way_time_s",
            float(parameters.get("one_way_time_s", fallback_one_way_time_s)),
        )
        angle_deg = float(parameters.get("angle_deg", config.ROBOT_EXPERIMENT_DEFAULT_ANGLE_DEG))
        if (
            not math.isfinite(angle_deg)
            or not 0.0 <= angle_deg <= config.ROBOT_EXPERIMENT_MAX_ANGLE_DEG
        ):
            raise ValueError(
                f"angle_deg 必须在 0 到 {config.ROBOT_EXPERIMENT_MAX_ANGLE_DEG:.1f} 之间。"
            )
        if one_way_time_s > config.ROBOT_EXPERIMENT_MAX_TOTAL_TIME_S:
            raise ValueError("one_way_time_s 超出允许上限。")
        distance_m = speed_m_s * one_way_time_s
        angle_rad = math.radians(angle_deg)
        dx_m = sign_x * distance_m * math.cos(angle_rad)
        dy_m = sign_y * distance_m * math.sin(angle_rad)
        point_b = Waypoint(
            "B",
            _offset_pose(start_pose, dx_m, dy_m),
            speed_m_s,
            acceleration,
            0.0,
        )
        point_a_return = Waypoint("A_return", list(start_pose), speed_m_s, acceleration, 0.0)
        waypoints = [point_a, point_b, point_a_return]
        computed.update(
            {
                "one_way_time_s": one_way_time_s,
                "nominal_total_motion_time_s": 2.0 * one_way_time_s,
                "nominal_one_way_distance_mm": distance_m * 1000.0,
                "one_way_distance_m": distance_m,
                "angle_deg": angle_deg,
                "dx_m": dx_m,
                "dy_m": dy_m,
                "point_b": point_b.pose,
            }
        )
    elif experiment_mode == "xy_l_experiment":
        speed_m_s = _validate_speed_mm_s(
            "speed_mm_s",
            float(
                parameters.get(
                    "speed_mm_s",
                    parameters.get("x_speed_mm_s", config.ROBOT_EXPERIMENT_DEFAULT_SPEED_MM_S),
                )
            ),
        )
        legacy_one_way_time_s = float(
            parameters.get("x_one_way_time_s", config.ROBOT_EXPERIMENT_DEFAULT_X_ONE_WAY_TIME_S)
        ) + float(
            parameters.get("y_one_way_time_s", config.ROBOT_EXPERIMENT_DEFAULT_Y_ONE_WAY_TIME_S)
        )
        one_way_time_s = _finite_positive(
            "one_way_time_s",
            float(parameters.get("one_way_time_s", legacy_one_way_time_s)),
        )
        if one_way_time_s > config.ROBOT_EXPERIMENT_MAX_TOTAL_TIME_S:
            raise ValueError("L 折线 one_way_time_s 超出允许上限。")
        x_time_s = one_way_time_s / 2.0
        y_time_s = one_way_time_s / 2.0
        dx_m = sign_x * speed_m_s * x_time_s
        dy_m = sign_y * speed_m_s * y_time_s
        point_b = Waypoint(
            "B",
            _offset_pose(start_pose, dx_m, 0.0),
            speed_m_s,
            acceleration,
            blend_m,
        )
        point_c = Waypoint(
            "C",
            _offset_pose(start_pose, dx_m, dy_m),
            speed_m_s,
            acceleration,
            0.0,
        )
        point_b_return = Waypoint(
            "B_return",
            point_b.pose,
            speed_m_s,
            acceleration,
            0.0,
        )
        point_a_return = Waypoint("A_return", list(start_pose), speed_m_s, acceleration, 0.0)
        waypoints = [point_a, point_b, point_c, point_b_return, point_a_return]
        computed.update(
            {
                "one_way_time_s": one_way_time_s,
                "nominal_total_motion_time_s": 2.0 * one_way_time_s,
                "nominal_one_way_distance_mm": speed_m_s * one_way_time_s * 1000.0,
                "x_leg_time_s": x_time_s,
                "y_leg_time_s": y_time_s,
                "dx_m": dx_m,
                "dy_m": dy_m,
                "point_b": point_b.pose,
                "point_c": point_c.pose,
                "blend_m": blend_m,
                "blend_radius_mm": blend_m * 1000.0,
                "corner_mode": "BL01" if math.isclose(blend_m, 0.001, abs_tol=1e-12) else "CUSTOM",
            }
        )
    else:
        raise ValueError(f"未知相对运动模式：{experiment_mode}")

    validate_trajectory(waypoints, for_real_robot=False, pose_source="relative")
    return waypoints, computed
