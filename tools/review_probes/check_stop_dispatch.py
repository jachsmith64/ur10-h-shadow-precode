"""Record the stop path timing while a fake watchdog call owns Control."""

from field_probes import HERE, Fixture, CharacteristicRunner
from pathlib import Path
import tempfile, threading, time, json
with tempfile.TemporaryDirectory(dir=HERE) as tmp:
    with Fixture(Path(tmp)) as fixture:
        run = CharacteristicRunner(fixture.context, 'B', fixture.registration('B'), task_entry=fixture.entry)
        run.prepare()
        run.approve()
        run.precheck()
        session = run.session
        dev = fixture.devices[-1]
        in_watchdog = threading.Event()
        release = threading.Event()
        seen = {}
        orig_kick = dev.control.kickWatchdog
        orig_stop = dev.control.stopL

        def kick():
            if dev.commands and (not in_watchdog.is_set()):
                in_watchdog.set()
                release.wait(0.4)
            return orig_kick()

        def stop(a):
            seen.setdefault('stop_calls', []).append([a, time.perf_counter_ns()])
            return orig_stop(a)
        dev.control.kickWatchdog = kick
        dev.control.stopL = stop

        def click():
            if not in_watchdog.wait(12):
                return
            stamp = time.perf_counter_ns()
            run.cancel()
            seen['UI_return_ms'] = (time.perf_counter_ns() - stamp) / 1000000.0
            seen['click'] = stamp
            time.sleep(0.18)
            seen['stop_before_release'] = bool(seen.get('stop_calls'))
            seen['release'] = time.perf_counter_ns()
            release.set()
        t = threading.Thread(target=click)
        t.start()
        try:
            session.run_h2(run.plan, run.plan.trials[4], run.origin, run.root / 'B05_probe', fixture.context.calibration)
        except Exception as exc:
            seen['operation_ended'] = type(exc).__name__
        finally:
            t.join(3)
            release.set()
            run.cancel()
            try:
                run.close_session()
            except Exception as exc:
                seen['close_error'] = repr(exc)
        seen['command_count'] = len(dev.commands)
        seen['button_to_stopL_ms'] = (seen['stop_calls'][0][1] - seen['click']) / 1000000.0 if seen.get('stop_calls') and seen.get('click') else None
        seen['button_to_release_ms'] = (seen['release'] - seen['click']) / 1000000.0 if 'release' in seen else None
        seen['worker_woke_ms'] = (session.stop_report['stop_thread_woke_ns'] - seen['click']) / 1000000.0 if seen.get('click') and session.stop_report.get('stop_thread_woke_ns') else None
        from h_group.session_gate import gate_path,CabinetLease
        seen['release_allowed']=session.release_allowed()
        seen['cleanup_pending']=session.cleanup_report.get('pending')
        seen['ordinary_control_overruns']=getattr(session.robot._control_lock,'overruns',[])
        seen['lock_present']=gate_path(fixture.context.ip,fixture.gate).exists()
        second=CabinetLease(fixture.context.ip,Path(tmp)/'second_owner',fixture.gate)
        try:
            second.acquire();seen['second_owner_acquired']=True;second.release()
        except RuntimeError:seen['second_owner_acquired']=False
        print(json.dumps(seen))
        (HERE / 'slow_control_probe.json').write_text(json.dumps(seen, indent=2))
