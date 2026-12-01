"""A ProbeGains: visual rows x/y, robot columns X/Y; um to um."""
from dataclasses import dataclass,field
from typing import Any
from types import SimpleNamespace
import math,numpy as np
config=SimpleNamespace(MICRO_TARGET_MATRIX_MAX_CONDITION=10.)
@dataclass
class ProbeGains:
    """启动探针测出的视觉↔机器人映射。"""

    gain: dict[str, dict[str, float]] = field(default_factory=dict)
    sign: dict[str, float] = field(default_factory=dict)
    vision_axis: dict[str, str] = field(default_factory=dict)
    hysteresis: dict[str, float] = field(default_factory=dict)
    cross_coupling: dict[str, float] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)

    def to_json(self) -> dict[str, Any]:
        matrix = probe_gain_matrix(self) if self.gain else np.empty((0, 0))
        return {
            "gain_matrix": self.gain,
            "gain_matrix_visual_rows_robot_columns": matrix.tolist(),
            "gain_matrix_condition": (
                float(np.linalg.cond(matrix)) if matrix.shape == (2, 2) else None
            ),
            "sign": self.sign,
            "vision_axis_for_robot_axis": self.vision_axis,
            "hysteresis_ratio": self.hysteresis,
            "cross_coupling_ratio": self.cross_coupling,
            "notes": list(self.notes),
        }

def probe_gain_matrix(gains: ProbeGains) -> np.ndarray:
    """
    返回 G：行是视觉 x/y，列是机器人 X/Y。

    ProbeGains.gain 的外层键是机器人轴，因此这里必须显式转置成数学定义的布局。
    """

    try:
        matrix = np.asarray(
            [
                [float(gains.gain["X"]["x"]), float(gains.gain["Y"]["x"])],
                [float(gains.gain["X"]["y"]), float(gains.gain["Y"]["y"])],
            ],
            dtype=float,
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError("轴向探针没有形成完整的 2×2 增益矩阵。") from exc
    if matrix.shape != (2, 2) or not np.all(np.isfinite(matrix)):
        raise RuntimeError("轴向探针的 2×2 增益矩阵包含非法值。")
    return matrix

def inverse_probe_matrix(gains: ProbeGains) -> np.ndarray:
    """检查探针矩阵质量并返回 G⁻¹。"""

    matrix = probe_gain_matrix(gains)
    determinant = float(np.linalg.det(matrix))
    condition = float(np.linalg.cond(matrix))
    if not math.isfinite(determinant) or abs(determinant) <= 1e-6:
        raise RuntimeError(
            f"轴向探针矩阵近似奇异（det={determinant:.3g}），无法安全反演。"
        )
    if not math.isfinite(condition) or condition > float(
        config.MICRO_TARGET_MATRIX_MAX_CONDITION
    ):
        raise RuntimeError(
            f"轴向探针矩阵条件数 {condition:.2f} 超过 "
            f"{float(config.MICRO_TARGET_MATRIX_MAX_CONDITION):g}，"
            "视觉→机器人坐标换算会放大噪声，正式微动拒绝开始。"
        )
    return np.linalg.inv(matrix)

def visual_to_robot_xy(
    position_us: dict[str, float], gains: ProbeGains
) -> dict[str, float]:
    """使用完整 G⁻¹ 把视觉 x/y 位移换算成机器人 X/Y 位移。"""

    vector = np.asarray(
        [float(position_us["x"]), float(position_us["y"])], dtype=float
    )
    robot = inverse_probe_matrix(gains) @ vector
    return {"X": float(robot[0]), "Y": float(robot[1])}
