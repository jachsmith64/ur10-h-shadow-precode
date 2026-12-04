"""Slow Control and camera preview regressions using only synthetic devices."""
from contextlib import contextmanager
import threading
import time
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import uuid

import numpy as np

from h_group.characteristic_batch import CharacteristicRunner
from h_group.common import load_json
from h_group.control_gate import ControlGate
from h_group.preview import PreviewController, PreviewFeed, camera_stream_lease, render_preview
from h_group.operator_home import OperatorHome
from h_group.ui import App
from sj_pretest.sources import FramePump
from test_auto_nine_core import CalibrationFixture, OUT
from yz_fixtures import Fixture


def until(predicate, seconds=2):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.005)
    return predicate()


def packet(frame_id, frame=None):
    return SimpleNamespace(frame_id=frame_id, host_ns=time.perf_counter_ns(),
                           frame=np.zeros((120,160),np.uint8) if frame is None else frame)


class ControlRegression(unittest.TestCase):
    def test_120ms_and_longer_than_one_second_do_not_stop_or_latch(self):
        with Fixture(OUT/('slow_control_'+uuid.uuid4().hex)) as f:
            runner=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry)
            runner.prepare()
            session=runner.session
            try:
                for label, seconds in (('slow_control_120ms',.12), ('slow_control_1s',1.06)):
                    with session.robot._control_lock.operation(label):
                        time.sleep(seconds)
                    self.assertFalse(session.signals.stop.is_set())
                    self.assertTrue(session.robot.motion_permitted)
                rows=session.robot._control_lock.timing_report()['recent_calls']
                for label, minimum in (('slow_control_120ms',120),('slow_control_1s',1000)):
                    self.assertGreaterEqual(next(r['hold_ms'] for r in rows if r['operation']==label),minimum)
                runner.close_session()
                self.assertTrue(session.stop_report['observed_stationary'])
                self.assertTrue(session.cleanup_report['communications']['confirmed'])
            finally:
                runner.close_session()
                runner.finish_batch()
            self.assertFalse(runner.batch_lease.lease.path.exists())

    def test_queued_stop_wins_even_without_explicit_stop_event(self):
        gate=ControlGate(threading.Event())
        order=[]
        regular=threading.Thread(target=lambda:record(gate.operation('query'),'query'))
        stopping=threading.Thread(target=lambda:record(gate.priority(),'stop'))

        def record(context,label):
            with context:order.append(label)

        with gate.operation('held'):
            regular.start();stopping.start()
            self.assertTrue(until(lambda:gate.priority_waiters==1))
            self.assertEqual(order,[])
        regular.join(2);stopping.join(2)
        self.assertEqual(order,['stop','query'])

    def test_cleanup_exceptions_preserve_first_failure_and_attempt_close(self):
        with CalibrationFixture(OUT/('primary_error_'+uuid.uuid4().hex)) as f:
            runner=f.runner()
            seen=[]

            def fail(reason):
                seen.append(reason)
                raise RuntimeError(reason)

            runner.session_factory=lambda *_:SimpleNamespace(
                open=lambda:fail('首因：棋盘未对齐'),finish_stop=lambda:fail('停稳回读中断'),
                close=lambda:fail('相机关闭失败'))
            result=runner.run()
            self.assertEqual(seen,['首因：棋盘未对齐','停稳回读中断','相机关闭失败'])
            self.assertEqual(result['primary_error'],seen[0])
            self.assertTrue(result['reason'].startswith(seen[0]))
            self.assertIn(seen[1],result['cleanup_error'])
            self.assertIn(seen[2],result['cleanup_error'])
            self.assertEqual(load_json(runner.root/'result.json')['reason'],result['reason'])


class PreviewRegression(unittest.TestCase):
    def test_single_slot_keeps_reference_and_drops_when_consumer_owns_lock(self):
        feed=PreviewFeed()
        old,new=packet(1),packet(2)
        pump=FramePump(iter([old,new]));pump.preview_sink=feed.publish
        self.assertIs(next(pump),old)
        with feed._lock:
            receiver=threading.Thread(target=lambda:self.assertIs(next(pump),new),daemon=True)
            receiver.start();receiver.join(.25)
            self.assertFalse(receiver.is_alive(),'camera producer waited for preview lock')
        self.assertIs(feed.latest(),old)
        feed.publish(new)
        self.assertIs(feed.latest().frame,new.frame)

    def test_renderer_5hz_and_slow_render_does_not_wait_in_frame_pump(self):
        calls=[];entered=threading.Event();release=threading.Event()

        def render(p,settings,prediction,*,detect_board):
            self.assertFalse(detect_board)
            calls.append((time.monotonic(),p.frame_id))
            if len(calls)==1:
                entered.set();release.wait(2)
            return p.frame,'synthetic'

        preview=PreviewController(render=render)
        try:
            feed=preview.start_main();feed.publish(packet(1))
            self.assertTrue(entered.wait(2))
            raw=np.zeros((120,160),np.uint8)
            pump=FramePump(packet(i,raw) for i in range(2,267));pump.preview_sink=feed.publish
            producer=threading.Thread(target=lambda:list(pump),daemon=True)
            producer.start();producer.join(.3)
            self.assertFalse(producer.is_alive(),'rendering blocked the producer')
            self.assertEqual(feed.latest().frame_id,266)
            release.set()
            self.assertTrue(until(lambda:len(calls)>=2))
            self.assertEqual(calls[1][1],266)
            deadline=time.monotonic()+.68
            while time.monotonic()<deadline:
                feed.publish(packet(267,raw));time.sleep(.0076)
            self.assertGreaterEqual(len(calls),4)
            self.assertTrue(all(b[0]-a[0]>=.18 for a,b in zip(calls,calls[1:])),calls)
        finally:
            release.set();preview.close();preview._renderer.join(2)

    def test_idle_release_precedes_main_and_camera_lease_is_exclusive(self):
        lock_path=OUT/('camera_'+uuid.uuid4().hex+'.mutex')
        entered=threading.Event();unblock=threading.Event();closed=threading.Event()

        @contextmanager
        def source(site):
            with camera_stream_lease(lock_path):
                entered.set()
                try:
                    def frames():
                        unblock.wait(2)
                        yield packet(1)
                    yield frames()
                finally:closed.set()

        preview=PreviewController(source_factory=source)
        try:
            self.assertTrue(preview.start_idle({}))
            self.assertTrue(entered.wait(1))
            with self.assertRaisesRegex(RuntimeError,'占用'):
                with camera_stream_lease(lock_path):pass
            preview.stop_idle()
            with self.assertRaisesRegex(RuntimeError,'尚未释放'):
                preview.start_main()
            unblock.set();preview.idle_thread.join(2)
            self.assertTrue(closed.is_set())
            self.assertFalse(preview.idle_running)
            with camera_stream_lease(lock_path):
                self.assertIsInstance(preview.start_main(),PreviewFeed)
        finally:
            unblock.set();preview.close();preview._renderer.join(2)

    def test_board_and_reference_envelope_render_without_mutating_source(self):
        frame=np.full((300,400),150,np.uint8)
        for row in range(9):
            for col in range(12):
                frame[70+row*16:70+(row+1)*16,85+col*16:85+(col+1)*16]=235 if (row+col)%2 else 15
        p=packet(1,frame);before=frame.copy()
        feed=PreviewFeed()
        feed.predict((400,300),((45,30),(300,250)),((-8,25),(310,255)),'red','九点')
        rgb,status=render_preview(p,{},feed.prediction,detect_board=True)
        self.assertEqual(rgb.shape,(480,640,3))
        self.assertIn('余量在画幅内',status)
        self.assertIn('包络（参考帧）：超框',status)
        self.assertTrue(np.array_equal(frame,before))

    def test_failed_preflight_can_show_reference_after_camera_release(self):
        preview=PreviewController(render=lambda p,s,view,**_:(p.frame,view.status))
        try:
            feed=preview.start_main()
            feed.publish(packet(1))
            feed.predict((160,120),((35,25),(140,95)),((-4,20),(145,100)),'red','批次预检')
            preview.finish_main(retain_prediction=True)
            self.assertIsNone(preview.feed)
            self.assertIs(preview.display_feed,feed)
            self.assertTrue(until(lambda:preview.rendered is not None))
            self.assertEqual(preview.rendered[2],'red')
            self.assertIsNot(preview.start_main(),feed)
            self.assertIsNone(preview.review_feed)
        finally:
            preview.close();preview._renderer.join(2)

    def test_active_preview_uses_main_corners_without_detector(self):
        preview=PreviewController()
        feed=preview.start_main()
        corners=[(15+7*x,12+7*y) for y in range(8) for x in range(11)]
        feed.predict((160,120),((2,2),(100,80)),((0,0),(140,100)),'green','九点',corners=corners)
        try:
            with patch('h_group.preview.cv2.findChessboardCorners') as detect, \
                    patch('h_group.preview.cv2.drawChessboardCorners') as draw:
                feed.publish(packet(1))
                self.assertTrue(until(lambda:preview.rendered is not None))
                detect.assert_not_called()
                self.assertEqual(draw.call_args.args[2].shape,(88,1,2))
                self.assertIn('包络（参考帧）：在框内',preview.rendered[2])
        finally:
            preview.close();preview._renderer.join(2)

    def test_home_defers_batch_confirmation_until_preview_context_exits(self):
        with Fixture(OUT/('preview_handoff_'+uuid.uuid4().hex)) as f:
            root=tk.Tk();root.withdraw()
            def factory(app,panel):
                app.config_relative=f.context.config_path
                return OperatorHome(app,panel,storage_root=f.root,config_path=f.context.config_path,
                                    guard_directory=f.guard_dir)
            app=App(root,runtime_plane='YZ',home_factory=factory)
            home=app.operator_home
            reading=threading.Event();release=threading.Event();closed=threading.Event()

            @contextmanager
            def idle_source(site):
                try:
                    def frames():
                        yield packet(0)
                        reading.set();release.wait(2)
                        yield packet(1)
                    yield frames()
                finally:closed.set()

            home.preview.source_factory=idle_source
            try:
                home.toggle_preview()
                self.assertTrue(reading.wait(1))

                def thumbnail_visible():
                    root.update()
                    return home._preview_photo is not None

                self.assertTrue(until(thumbnail_visible,1.5))

                def confirmation(*args,**kwargs):
                    self.assertTrue(closed.is_set(),'batch confirmation preceded camera release')
                    return False

                with patch('h_group.operator_home.messagebox.askyesno',side_effect=confirmation) as confirm:
                    home.start_batch(f.registration('A'),f.context.calibration_path)
                    root.update()
                    self.assertTrue(app.busy)
                    confirm.assert_not_called()
                    release.set()
                    def update():
                        root.update()
                        return confirm.call_count==1
                    self.assertTrue(until(update))
                self.assertFalse(app.busy)
                self.assertIsNone(app.characteristic)
                self.assertEqual(f.devices,[])
            finally:
                release.set()
                home.preview.stop_idle()
                if home.preview.idle_thread:home.preview.idle_thread.join(2)
                app._destroy_window()
