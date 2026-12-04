"""Persistent TCP displacement alarm. Software monitoring, not a safety-rated stop."""
from __future__ import annotations

import csv
import hashlib
import json
import math
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable
from queue import Queue,Full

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
    def __init__(self, directory: Path, *, robot_ip: str, radius_m=TCP_RADIUS_M) -> None:
        self.radius_m=float(radius_m)
        if self.radius_m not in (.020,.100):raise WorkspaceAlarm('未知工作空间配置')
        self.directory = Path(directory)
        self.reference_path = self.directory / "tcp_guard_reference.json"
        self.alarm_path = self.directory / "tcp_guard_alarm.json"
        self.reference = json.loads(self.reference_path.read_text(encoding="utf-8"))
        self.effective_radius_mm=self.radius_m*1000
        if self.radius_m==.100:
            identity=self.reference.get('registration_id','')
            if len(identity)!=32 or any(c not in '0123456789abcdef' for c in identity):raise WorkspaceAlarm('100mm护栏尚未人工双确认登记，请先用只读设中心按钮')
            receipt_path=self.directory/'guard_updates'/identity/'receipt.json'
            receipt=json.loads(receipt_path.read_text(encoding='utf-8'))
            if receipt.get('status')!='committed' or receipt.get('new_sha256')!=hashlib.sha256(self.reference_path.read_bytes()).hexdigest():raise WorkspaceAlarm('现场护栏文件与双确认回执不一致，需人工核查恢复目录')
        if self.reference.get("robot_ip") != robot_ip:
            raise WorkspaceAlarm(f"{self.effective_radius_mm:g} mm 参考点与当前机器人 IP 不一致，拒绝启动。")
        self.pose = tuple(float(x) for x in self.reference["tcp_pose_m_rotvec_rad"])
        if len(self.pose) != 6 or not all(math.isfinite(x) for x in self.pose):
            raise WorkspaceAlarm(f"{self.effective_radius_mm:g} mm 参考位姿无效，拒绝启动。")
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
        self._trace_queue=None;self._trace_thread=None;self._trace_error=None;self._alarm_thread=None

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
        if self.radius_m==.100:
            self._trace_queue=Queue(maxsize=4096)
            self._trace_thread=threading.Thread(target=self._write_trace,name='YZ-guard-bounded-writer',daemon=False);self._trace_thread.start()

    def _write_trace(self):
        try:
            while True:
                row=self._trace_queue.get()
                if row is None:break
                self._writer.writerow(row)
                if time.perf_counter()-self._last_flush>=1.:self._trace.flush();self._last_flush=time.perf_counter()
        except BaseException as exc:self._trace_error=repr(exc)

    def record_startup(self, phase: str, **values: Any) -> None:
        if self._startup_path is not None:
            self._startup_rows.append({"phase": phase, "host_ns": time.perf_counter_ns(), **values})
            _write_json(self._startup_path, {"observations": self._startup_rows})

    def close(self) -> None:
        if self._trace_thread and self._trace_thread.is_alive():
            self._trace_queue.put(None,timeout=1.);self._trace_thread.join(2.)
            if self._trace_thread.is_alive():raise WorkspaceAlarm('护栏写盘线程未退出')
        if self._alarm_thread:
            self._alarm_thread.join(2.)
            if self._alarm_thread.is_alive():raise WorkspaceAlarm('护栏报警持久化未完成')
        with self._lock:
            if self._trace is not None:
                self._trace.close()
                self._trace = self._writer = None

    def distance(self, state: Any) -> float:
        pose = state.actual_tcp_pose
        if pose is None or len(pose) != 6 or not all(math.isfinite(float(x)) for x in pose):
            raise WorkspaceAlarm(f"TCP 位姿缺失或无效，无法执行 {self.effective_radius_mm:g} mm 监控。")
        return math.dist(tuple(float(x) for x in pose[:3]), self.pose[:3])

    def trip(self, reason: str, state: Any = None) -> None:
        with self._lock:
            if self.latched:
                raise WorkspaceAlarm(str(self.alarm.get("reason", f"{self.effective_radius_mm:g} mm 报警已锁存")))
            self.alarm = {"latched": True, "reason": reason,
                          "triggered_at": datetime.now().astimezone().isoformat(),
                          "host_ns": time.perf_counter_ns(), "radius_mm": self.effective_radius_mm,
                          "reference": self.reference,
                          "trigger_state": None if state is None else state.to_row()}
        if self.radius_m==.100:
            # The existing cabinet lease survives restart; request the physical
            # stop before potentially blocked persistence, without clearing it.
            try:
                if self.on_trip is not None:self.on_trip(reason)
            finally:
                def persist():
                    try:_write_json(self.alarm_path,self.alarm)
                    except Exception as exc:self.alarm['persistence_error']=repr(exc)
                self._alarm_thread=threading.Thread(target=persist,name='YZ-guard-alarm-persistence',daemon=False);self._alarm_thread.start()
            raise WorkspaceAlarm(reason)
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
                raise WorkspaceAlarm(str(self.alarm.get("reason", f"{self.effective_radius_mm:g} mm 报警已锁存")))
            try:
                distance = self.distance(state)
                invalid_reason = None
            except WorkspaceAlarm as exc:
                distance = math.inf
                invalid_reason = str(exc)
            if invalid_reason is None:
                self.last_observed = time.perf_counter()
                if self._writer is not None:
                    row=[state.host_ns,state.robot_timestamp_s,*state.actual_tcp_pose,distance*1000.,int(distance>=self.radius_m-(1e-12 if self.radius_m==.100 else 0.))]
                    if self._trace_queue is not None:
                        try:self._trace_queue.put_nowait(row)
                        except Full:invalid_reason='护栏诊断队列已满，监控写盘异常'
                        if self._trace_error:invalid_reason='护栏写盘失效：'+self._trace_error
                    else:self._writer.writerow(row)
                    if self._trace_queue is None and self.last_observed - self._last_flush >= 1.0:
                        self._trace.flush()
                        self._last_flush = self.last_observed
        if invalid_reason is not None:
            self.trip(invalid_reason, state)
        if distance >= self.radius_m-(1e-12 if self.radius_m==.100 else 0.):
            self.trip(f"TCP 距固定参考点 {distance * 1000.0:.3f} mm，达到 {self.effective_radius_mm:g} mm 边界；报警锁存。", state)
        return distance

    def manual_reset(self, state: Any, *, confirmed: bool) -> None:
        with self._lock:
            if not confirmed:
                raise WorkspaceAlarm("必须手动确认解除报警。")
            if self.distance(state) >= self.radius_m-(1e-12 if self.radius_m==.100 else 0.):
                raise WorkspaceAlarm(f"TCP 仍在 {self.effective_radius_mm:g} mm 边界外，不能解除报警。")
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
