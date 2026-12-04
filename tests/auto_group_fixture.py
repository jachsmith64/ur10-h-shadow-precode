"""Fast sequence contracts: real C sender, synthetic instant arrival, no science windows."""
from pathlib import Path
from dataclasses import asdict
from types import MethodType
import json,threading,time,uuid
import numpy as np
from h_group.common import StateCache,load_json,save_json
from h_group.hardware import HardwareSession
from h_group.h2_runtime import H2Session,QueueArtifacts
from h_group.configuration import Calibration
from h_group.trajectory import NominalYRoundTrip
from h_group.queue_plan import QueuePath
from h_group.characteristic_batch import CharacteristicRunner

def regular_simulated_packets(owner):
    """Time-compressed sequencing uses an explicit perfect 8ms packet clock.

    The real-wall-clock sampling/GC issue remains separately documented; this
    fixture tests group/command contracts without claiming throughput acceptance.
    """
    device=owner._robot
    with owner._h_read_lock:
        stamp=max(device.sample()['timestamp'],owner.speed_evidence.last_stamp or 0.)
        packet=device.sample();before=True
        def timestamp():
            nonlocal stamp,packet,before
            if before:
                stamp+=.008;pose,speed=device.motion();packet=dict(timestamp=stamp,pose=pose.tolist(),speed=speed.tolist())
            before=not before;return stamp
        device.sample=lambda:packet
        device.receive.getTimestamp=timestamp

class FastGapEvent:
    def __init__(self):self.event=threading.Event()
    def is_set(self):return self.event.is_set()
    def set(self):self.event.set()
    def wait(self,seconds):return self.event.wait(.001 if seconds==2.5 else seconds)

def bind_fast_contract(runner,fixture):
    cancelled=FastGapEvent();runner.cancelled=cancelled
    if runner.group_gate:
        runner.group_gate.cancelled=cancelled
    original_open=runner.open_session
    def finish_position(owner,command):
        d=owner._robot
        with d.lock:d.pose=np.array(command[-1][:6]);d.started=None
        with d._sample_lock:d._sample_slot=None
        owner.check_start(tuple(command[-1][:6]))
    def open_session():
        session=original_open()
        regular_simulated_packets(session.robot)
        def trial(plan,row,origin,directory,calibration):
            directory=Path(directory);directory.mkdir(parents=True)
            if not row.static:
                for reset in ((False,True) if row.reset else (False,)):
                    path=QueuePath(plan,row.trial_id,origin,reset);session.robot.prepare_queue_path(path);session.robot.execute_queue_path(path)
                    finish_position(session.robot,path.command())
                    save_json(directory/('reset_dispatch.json' if reset else 'main_dispatch.json'),dict(command=path.command(),synthetic=True,scope='C sender and group authorization contract only; real-duration windows not measured'))
            save_json(directory/'TEST_ONLY.json',dict(synthetic=True,no_scientific_metrics=True))
            return dict(directory=str(directory))
        session.run_h2=trial;return session
    runner.open_session=open_session
    def entry(request,*,signals,confirm,test_hooks):
        root=Path(request.output_root)/('CONTRACT_'+uuid.uuid4().hex);root.mkdir(parents=True)
        signals.cfg=load_json(request.config_path)
        hw=HardwareSession(runner.context.site,QueueArtifacts(root),signals,StateCache(),lambda *_:None)
        signals.art=hw.art
        hw.art.freeze('request.json',asdict(request));hw.art.freeze('frozen_h_config.json',signals.cfg)
        hw.art.freeze('frozen_site_source.json',runner.context.site);hw.art.freeze('frozen_calibration.json',runner.context.calibration)
        try:
            hw.open();regular_simulated_packets(hw.robot);test_hooks['hardware_ready'](hw,Calibration(runner.context.calibration))
            hw.art.freeze('camera_identity.json',dict(actual_enumerated_serial=hw.camera_serial,synthetic=True))
            if not request.capture_only:
                path=NominalYRoundTrip(runner.origin,request.band);hw.art.freeze('trajectory.json',path.to_dict())
                if not confirm('Synthetic bound H1 nominal authorization'):raise AssertionError('H1 authorization rejected')
                hw.robot.validate_cartesian_path(path);hw.robot.execute_nominal(path);finish_position(hw.robot,path.command())
            save_json(root/'metrics.json',dict(synthetic=True,scope='dispatch contract; no fabricated science metrics'))
            report=hw.finish_stop();errors=hw.close()
            if errors or report.get('observed_stationary') is not True:raise AssertionError('H1 contract stop not proved')
            return dict(outcome='completed',directory=str(root),warnings=[])
        finally:
            if not hw._closed:signals.manual_stop();hw.finish_stop();hw.close()
    runner.task_entry=entry
    return runner

def make_fast_runner(fixture,context,batch,registration,**kwargs):
    runner=CharacteristicRunner(context,batch,registration,task_entry=fixture.entry,**kwargs)
    return bind_fast_contract(runner,fixture)
