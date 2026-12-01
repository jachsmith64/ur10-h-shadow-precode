"""Persistent TCP displacement alarm. Software monitoring, not a safety-rated stop."""
from __future__ import annotations

import csv
import json
import math
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

TCP_RADIUS_M = 0.020


class WorkspaceAlarm(RuntimeError):
    pass


def project_guard_directory() -> Path:
    return Path(__file__).resolve().parents[2] / "configs"


def _finite_payload(value: Any) -> Any:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _finite_payload(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_payload(item) for item in value]
    return value


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    temporary = path.with_name(path.name + f".{os.getpid()}.{threading.get_ident()}.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(_finite_payload(payload), stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


class TCPWorkspaceGuard:
    def __init__(self, directory: Path, *, robot_ip: str) -> None:
        self.directory = Path(directory)
        self.reference_path = self.directory / "tcp_guard_reference.json"
        self.alarm_path = self.directory / "tcp_guard_alarm.json"
        self.reference = json.loads(self.reference_path.read_text(encoding="utf-8"))
        if self.reference.get("robot_ip") != robot_ip:
            raise WorkspaceAlarm("20 mm 参考点与当前机器人 IP 不一致，拒绝启动。")
        self.pose = tuple(float(x) for x in self.reference["tcp_pose_m_rotvec_rad"])
        if len(self.pose) != 6 or not all(math.isfinite(x) for x in self.pose):
            raise WorkspaceAlarm("20 mm 参考位姿无效，拒绝启动。")
        self._lock = threading.RLock()
        self.alarm: dict[str, Any] | None = None
        if self.alarm_path.exists():
            saved = json.loads(self.alarm_path.read_text(encoding="utf-8"))
            if saved.get("latched", True):
                self.alarm = saved
        self.on_trip: Callable[[str], None] | None = None
        self.last_observed = 0.0
        self._trace: Any = None
        self._writer: Any = None
        self._last_flush = 0.0
        self._startup_path: Path | None = None
        self._startup_rows: list[dict[str, Any]] = []

    @property
    def latched(self) -> bool:
        return self.alarm is not None

    def open_trace(self, directory: Path) -> None:
        self._startup_path = Path(directory) / 'tcp_guard_startup.json'
        _write_json(Path(directory) / "tcp_guard_reference.json", self.reference)
        self._trace = (Path(directory) / "tcp_guard_trace.csv").open("w", encoding="utf-8", newline="")
        self._writer = csv.writer(self._trace)
        self._writer.writerow(["host_ns", "robot_timestamp_s", "tcp_x_m", "tcp_y_m", "tcp_z_m",
                               "tcp_rx_rad", "tcp_ry_rad", "tcp_rz_rad", "distance_mm", "latched"])
        self._trace.flush()

    def record_startup(self, phase: str, **values: Any) -> None:
        if self._startup_path is not None:
            self._startup_rows.append({"phase": phase, "host_ns": time.perf_counter_ns(), **values})
            _write_json(self._startup_path, {"observations": self._startup_rows})

    def close(self) -> None:
        with self._lock:
            if self._trace is not None:
                self._trace.close()
                self._trace = self._writer = None

    def distance(self, state: Any) -> float:
        pose = state.actual_tcp_pose
        if pose is None or len(pose) != 6 or not all(math.isfinite(float(x)) for x in pose):
            raise WorkspaceAlarm("TCP 位姿缺失或无效，无法执行 20 mm 监控。")
        return math.dist(tuple(float(x) for x in pose[:3]), self.pose[:3])

    def trip(self, reason: str, state: Any = None) -> None:
        with self._lock:
            if self.latched:
                raise WorkspaceAlarm(str(self.alarm.get("reason", "20 mm 报警已锁存")))
            self.alarm = {"latched": True, "reason": reason,
                          "triggered_at": datetime.now().astimezone().isoformat(),
                          "host_ns": time.perf_counter_ns(), "radius_mm": 20.0,
                          "reference": self.reference,
                          "trigger_state": None if state is None else state.to_row()}
        # Persist first so restarting during braking cannot remove the latch.
        # A disk failure must never prevent the stop callback.
        try:
            _write_json(self.alarm_path, self.alarm)
        except Exception as exc:
            self.alarm["persistence_error"] = str(exc)
        # Never hold the data lock while acquiring the controller lock.
        try:
            if self.on_trip is not None:
                self.on_trip(reason)
        except Exception as exc:
            self.alarm["stop_callback_error"] = str(exc)
        finally:
            _write_json(self.alarm_path, self.alarm)
            with self._lock:
                if self._trace is not None:
                    self._trace.flush()
        raise WorkspaceAlarm(reason)

    def check(self, state: Any) -> float:
        with self._lock:
            if self.latched:
                raise WorkspaceAlarm(str(self.alarm.get("reason", "20 mm 报警已锁存")))
            try:
                distance = self.distance(state)
                invalid_reason = None
            except WorkspaceAlarm as exc:
                distance = math.inf
                invalid_reason = str(exc)
            if invalid_reason is None:
                self.last_observed = time.perf_counter()
                if self._writer is not None:
                    self._writer.writerow([state.host_ns, state.robot_timestamp_s,
                                           *state.actual_tcp_pose, distance * 1000.0, int(distance >= TCP_RADIUS_M)])
                    if self.last_observed - self._last_flush >= 1.0:
                        self._trace.flush()
                        self._last_flush = self.last_observed
        if invalid_reason is not None:
            self.trip(invalid_reason, state)
        if distance >= TCP_RADIUS_M:
            self.trip(f"TCP 距固定参考点 {distance * 1000.0:.3f} mm，达到 20 mm 边界；报警锁存。", state)
        return distance

    def manual_reset(self, state: Any, *, confirmed: bool) -> None:
        with self._lock:
            if not confirmed:
                raise WorkspaceAlarm("必须手动确认解除报警。")
            if self.distance(state) >= TCP_RADIUS_M:
                raise WorkspaceAlarm("TCP 仍在 20 mm 边界外，不能解除报警。")
            velocity = state.actual_qd_deg_s
            if velocity is None or len(velocity) != 6 or not all(math.isfinite(float(x)) for x in velocity):
                raise WorkspaceAlarm("无法确认机械臂已停止，不能解除报警。")
            if max(abs(float(x)) for x in velocity) > 0.05 or int(state.safety_mode or 0) != 1:
                raise WorkspaceAlarm("请先在示教器上恢复正常安全模式，并确认机械臂停止。")
            previous = self.alarm or {}
            _write_json(self.alarm_path, {**previous, "latched": False,
                        "manual_reset_at": datetime.now().astimezone().isoformat(),
                        "reset_state": state.to_row()})
            self.alarm = None


def alarm_is_latched() -> bool:
    path = project_guard_directory() / "tcp_guard_alarm.json"
    if not path.exists():
        return False
    try:
        return bool(json.loads(path.read_text(encoding="utf-8")).get("latched", True))
    except Exception:
        return True


def read_live_state(robot_ip: str) -> Any:
    """Receive-only connection; never creates a control interface or sends movement."""
    import rtde_receive
    from .robot_joint import RobotState
    receiver = rtde_receive.RTDEReceiveInterface(robot_ip, 125.0,
        ["actual_q", "actual_qd", "actual_TCP_pose", "timestamp", "safety_mode"])
    try:
        time.sleep(0.05)
        first = receiver.getTimestamp()
        time.sleep(0.03)
        stamp = receiver.getTimestamp()
        if not math.isfinite(float(stamp)) or stamp <= first:
            raise WorkspaceAlarm("机器人时间戳未前进，不能解除报警。")
        return RobotState(host_ns=time.perf_counter_ns(), robot_timestamp_s=stamp,
                          commanded_q_deg=None, actual_q_deg=tuple(math.degrees(x) for x in receiver.getActualQ()),
                          actual_qd_deg_s=tuple(math.degrees(x) for x in receiver.getActualQd()),
                          actual_tcp_pose=tuple(receiver.getActualTCPPose()), safety_mode=receiver.getSafetyMode())
    finally:
        receiver.disconnect()
