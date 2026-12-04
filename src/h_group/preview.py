"""Read-only operator preview. No control, scientific output or frame queue."""
from contextlib import contextmanager
from dataclasses import dataclass
import os
import threading
import time

import cv2
import numpy as np

from .common import ROOT, storage_path

PREVIEW_PERIOD_S = .2
PREVIEW_SIZE = (640, 480)


@contextmanager
def camera_stream_lease(path=None):
    """A process-owned OS lock shared by H preview and its other camera entry points."""
    lock_path = storage_path(path or ROOT.parent / '.h_hardware_sessions/h_camera_stream.mutex')
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open('a+b') as handle:
        if handle.tell() == 0:
            handle.write(b'0')
            handle.flush()
        handle.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError('海康相机正由另一预览或实验占用，请等待原取流释放') from exc
        try:
            yield
        finally:
            handle.seek(0)
            if os.name == 'nt':
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(handle, fcntl.LOCK_UN)


@dataclass(frozen=True)
class Prediction:
    resolution_wh: tuple
    board_box: tuple | None
    motion_box: tuple | None
    status: str
    stage: str
    corners: tuple | None


class PreviewFeed:
    """Offers one owned frame reference. A contended slot drops the offer immediately."""

    def __init__(self, settings=None, *, detect_board=False):
        self.settings = settings or {}
        self.detect_board = detect_board
        self._lock = threading.Lock()
        self._packet = None
        self.prediction = None

    def publish(self, packet):
        if not self._lock.acquire(blocking=False):
            return
        try:
            self._packet = packet
        finally:
            self._lock.release()

    def latest(self):
        with self._lock:
            return self._packet

    def predict(self, resolution_wh, board_box, motion_box, status, stage, *, corners=None):
        def freeze(box):
            return tuple(tuple(point) for point in box) if box is not None else None

        self.prediction = Prediction(tuple(resolution_wh), freeze(board_box), freeze(motion_box), status, stage, freeze(corners))


def render_preview(packet, settings, prediction, *, size=PREVIEW_SIZE, detect_board=False):
    """Render at display resolution, keeping an evaluated envelope in its reference frame."""
    frame = packet.frame
    h, w = frame.shape[:2]
    ratio = min(size[0] / w, size[1] / h)
    width, height = max(1, round(w * ratio)), max(1, round(h * ratio))
    scale = np.array([width / w, height / h])
    small = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    matrix = settings.get('camera_matrix')
    status = ''
    if detect_board and matrix is not None:
        try:
            k = np.diag([*scale, 1.]) @ np.asarray(matrix, float)
            small = cv2.undistort(small, k, np.asarray(settings.get('distortion'), float))
        except (cv2.error, ValueError, TypeError):
            status = '畸变校正不可用，显示原始预览。'
    canvas = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR) if small.ndim == 2 else small
    lower, upper = np.zeros(2), np.array([width - 1, height - 1], float)
    roi = settings.get('roi')
    if roi:
        x, y, rw, rh = roi
        lower = np.maximum(lower, np.array([x, y]) * scale)
        upper = np.minimum(upper, np.array([x + rw - 1, y + rh - 1]) * scale)

    def outline(image, lo, hi, color, thickness):
        a, b = np.floor(lo).astype(int), np.ceil(hi).astype(int)
        cv2.rectangle(image, tuple(a), tuple(b), color, thickness)

    found, raw = False, None
    if detect_board:
        gray = small if small.ndim == 2 else cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        found, raw = cv2.findChessboardCorners(gray, (11, 8),
            cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if detect_board and found:
        points = raw.reshape(8, 11, 2)
        source_points = points / scale
        spacing = max(np.median(np.linalg.norm(np.diff(source_points, axis=0), axis=2)),
                      np.median(np.linalg.norm(np.diff(source_points, axis=1), axis=2)))
        lo, hi = points.reshape(-1, 2).min(0), points.reshape(-1, 2).max(0)
        padding = 2.5 * spacing * scale
        inside = bool(((lo - padding) >= lower).all() and ((hi + padding) <= upper).all())
        color = (40, 210, 40) if inside else (30, 30, 240)
        cv2.drawChessboardCorners(canvas, (11, 8), raw, found)
        outline(canvas, lo, hi, (255, 255, 255), 1)
        outline(canvas, lo - padding, hi + padding, color, 2)
        status += '棋盘＋2.5格余量在画幅内' if inside else '棋盘安全白边超出画幅/ROI'
    elif detect_board:
        status += '未检测到完整88角点'
    else:
        status += '实时原图，角点与余量见主流程参考帧'

    if prediction and prediction.resolution_wh == (w, h):
        if prediction.motion_box:
            # Reference overlay stays in a labelled inset, never projected onto a different live pose.
            iw, ih = max(20, width // 3), max(20, height // 3)
            iw, ih = min(iw, width), min(ih, height)
            inset = np.full((ih, iw, 3), 30, np.uint8)
            transform = np.array([iw / w, ih / h])
            if prediction.board_box:
                outline(inset, *(np.asarray(prediction.board_box) * transform), (235, 235, 235), 1)
            if prediction.corners:
                corners = (np.asarray(prediction.corners) * transform).astype(np.float32).reshape(-1, 1, 2)
                cv2.drawChessboardCorners(inset, (11, 8), corners, True)
            color = {'green':(40,210,40), 'red':(30,30,240)}.get(prediction.status,(20,180,255))
            outline(inset, *(np.asarray(prediction.motion_box) * transform), color, 2)
            cv2.putText(inset, 'PLAN REF', (4, min(15,ih-1)), cv2.FONT_HERSHEY_SIMPLEX, .4, (255,255,255), 1)
            canvas[height-ih:,width-iw:] = inset
        state = {'green':'在框内','red':'超框','unverified':'未验证'}.get(prediction.status, '未验证')
        status += f'｜{prediction.stage}包络（参考帧）：{state}'
    return cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB), status


class PreviewController:
    """One optional idle camera owner and one low-rate renderer; no Tk from either worker."""

    def __init__(self, *, source_factory=None, render=render_preview, period=PREVIEW_PERIOD_S):
        self.source_factory = source_factory
        self.render = render
        self.period = period
        self.feed = None
        self.review_feed = None
        self.rendered = None
        self.idle_thread = None
        self.idle_stop = None
        self.idle_error = None
        self.display_error = None
        self._closed = threading.Event()
        self._renderer = threading.Thread(target=self._render_loop, name='H-preview-5Hz', daemon=True)
        self._renderer.start()

    def _render_loop(self):
        previous = None
        while not self._closed.is_set():
            started = time.monotonic()
            feed = self.display_feed
            if feed is not None:
                packet = feed.latest()
                prediction = feed.prediction
                key = (id(feed), getattr(packet,'host_ns',None), id(prediction))
                if packet is not None and key != previous:
                    try:
                        image, status = self.render(packet, feed.settings, prediction, detect_board=feed.detect_board)
                        if self.display_feed is feed:
                            self.rendered = (feed, image, status)
                            self.display_error = None
                    except Exception as exc:
                        if self.display_feed is feed:
                            self.display_error = f'预览图像处理失败：{exc}'
                    previous = key
                packet = None  # Do not retain a displaced raw frame while the renderer sleeps.
            self._closed.wait(max(0., self.period - (time.monotonic() - started)))

    @property
    def idle_running(self):
        return self.idle_thread is not None and self.idle_thread.is_alive()

    @property
    def display_feed(self):
        return self.feed or self.review_feed

    def start_idle(self, site, settings=None):
        if self.idle_running or self.feed is not None or self._closed.is_set():
            return False
        feed = PreviewFeed(settings, detect_board=True)
        stop = threading.Event()
        self.review_feed = self.rendered = None
        self.feed, self.idle_stop = feed, stop
        self.idle_error = self.display_error = None
        self.idle_thread = threading.Thread(target=self._capture_idle, args=(site,feed,stop), name='H-preview-camera-owner')
        self.idle_thread.start()
        return True

    def _capture_idle(self, site, feed, stop):
        from .calibration_capture import camera_source
        try:
            with (self.source_factory or camera_source)(site) as source:
                frames = iter(source)
                while not stop.is_set():
                    packet = next(frames, None)
                    if packet is None:
                        break
                    feed.publish(packet)
        except Exception as exc:
            if not stop.is_set():
                self.idle_error = f'只读相机预览未完成：{exc}'
        finally:
            if self.feed is feed:
                self.feed = None
                self.rendered = None

    def stop_idle(self):
        if self.idle_running:
            self.idle_stop.set()

    def start_main(self, settings=None):
        if self.idle_running:
            raise RuntimeError('空闲预览尚未释放相机，不能启动实验')
        self.display_error = self.idle_error = None
        self.review_feed = self.rendered = None
        self.feed = PreviewFeed(settings)
        return self.feed

    def finish_main(self, *, retain_prediction=False):
        feed = self.feed
        self.review_feed = feed if retain_prediction and feed is not None and feed.prediction is not None else None
        self.feed = None
        if self.review_feed is None:
            self.rendered = None

    def close(self):
        self.stop_idle()
        self.finish_main()
        self._closed.set()
