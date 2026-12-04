"""Original BAT/CLI -> actual Tk home; fake devices only, three captured scenes."""
def run(output):
    import ctypes
    try:ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except (OSError,AttributeError):ctypes.windll.user32.SetProcessDPIAware()
    from pathlib import Path
    import importlib.abc,json,socket,sys,time,threading,uuid
    from contextlib import ExitStack
    from unittest.mock import patch
    import tkinter as tk
    from tkinter import ttk
    from PIL import ImageGrab
    rootdir=Path(__file__).resolve().parents[1];sys.path[:0]=[str(rootdir/'src'),str(rootdir/'tests')]
    attempts=[]
    def blocked(*a,**kw):attempts.append('network');raise AssertionError('Showcase forbids network')
    socket.socket.connect=socket.socket.connect_ex=socket.create_connection=blocked
    class NoSDK(importlib.abc.MetaPathFinder):
        def find_spec(self,fullname,path=None,target=None):
            if fullname.split('.')[0] in {'rtde_control','rtde_receive','rtde_io','dashboard_client','MvCameraControl_class','MvImport'}:attempts.append(fullname);raise AssertionError('Showcase forbids SDK')
    sys.meta_path.insert(0,NoSDK())
    from h_group.common import save_json,load_json
    from h_group.ui import App
    from h_group.operator_home import OperatorHome
    from h_group.automatic_calibration import AutomaticCalibration,camera_precheck
    from test_auto_nine_core import CalibrationFixture
    from auto_group_fixture import make_fast_runner
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=True);scenes=[]
    with CalibrationFixture(output/'synthetic_field',actual_detector=True) as f,ExitStack() as stack:
        f.context.site['robot']['ip']='TEST_YZ';save_json(f.root/'site.json',f.context.site)
        stack.enter_context(patch('h_group.characteristic_batch.ordered_corner_observation',f.observation))
        stack.enter_context(patch('h_group.h2_runtime.ordered_corner_observation',f.observation))
        from h_group.characteristic_batch import read_batch_origin
        def calibration_factory(cfg,site,registration,**kwargs):
            return AutomaticCalibration(cfg,site,registration,origin_reader=read_batch_origin,detector=f.observation,
                camera_check=lambda site,stop:camera_precheck(site,stop,source_factory=f.source,detector=f.observation),**kwargs)
        def batch_factory(context,batch,registration,**kwargs):return make_fast_runner(f,context,batch,registration,**kwargs)
        def home_factory(app,panel):
            app.config_relative=f.context.config_path
            home=OperatorHome(app,panel,storage_root=f.root,config_path=f.context.config_path,guard_directory=f.guard_dir,
                calibration_factory=calibration_factory,batch_factory=batch_factory)
            home.profiles.save(dict(f.registration('A'),synthetic=True),'A');home.refresh();return home
        root=tk.Tk();root.geometry('1080x880+30+20');app=App(root,runtime_plane='YZ',prewarm=False,home_factory=home_factory)
        ttk.Label(app.operator_home.frame,text='离线验收：假柜、模拟棋盘相机；不是实机证据',foreground='#a52626').pack(side='bottom',pady=3)
        def wait_for(predicate,timeout=45):
            deadline=time.monotonic()+timeout
            while not predicate():
                if time.monotonic()>deadline:raise AssertionError('UI wait timed out: '+app.operator_home.message.get())
                root.update();time.sleep(.01)
            root.update()
        def capture(name):
            root.deiconify();root.lift();root.attributes('-topmost',True);root.update();time.sleep(.2);root.update()
            box=(root.winfo_rootx(),root.winfo_rooty(),root.winfo_rootx()+root.winfo_width(),root.winfo_rooty()+root.winfo_height())
            image=ImageGrab.grab(bbox=box)
            path=output/(name+'.png');image.save(path)
            def visible_entries(widget):
                return int(isinstance(widget,ttk.Entry) and widget.winfo_ismapped())+sum(visible_entries(c) for c in widget.winfo_children())
            count=visible_entries(app.operator_home.frame);assert count==0
            scenes.append(dict(scene=name,screenshot=str(path),main_button=app.operator_home.action.cget('text'),visible_text_entries=count,synthetic=True))
        try:
            capture('01_first_open_no_calibration');assert '开始自动九点标定' in app.operator_home.action.cget('text')
            old_command=app.operator_home.action.cget('command');app.operator_home.action.invoke();root.tk.call(old_command)
            wait_for(lambda:not app.busy and app.operator_home.selected() is not None)
            assert app.batch.result['state']=='completed',app.batch.result
            calibration_result=app.batch.result;capture('02_nine_points_auto_selected')
            assert '开始批次 A（44 趟）' in app.operator_home.action.cget('text')
            with patch('h_group.operator_home.messagebox.askyesno',return_value=True) as confirm:
                app.operator_home.action.invoke();wait_for(lambda:not app.busy,timeout=115)
                assert confirm.call_count==1
            runner=app.characteristic;assert not runner.grouped
            assert runner.summary['state']=='completed',runner.summary.get('reason')
            assert runner.summary['counts']['completed']==44 and not runner.summary['group_clicks']
            total=sum(len(d.commands) for d in f.devices);assert total==20+63
            capture('03_whole_A_complete_ready_for_B');assert '准备 B' in app.operator_home.action.cget('text')
            save_json(output/'showcase_receipt.json',dict(passed=True,synthetic=True,real_hardware=False,SDK_network_attempts=attempts,launch_entry='run_H_ui.bat -> bootstrap.py -> main.py -> cli',
                scenes=scenes,clicks=app.operator_home.clicks,calibration=calibration_result,batch_A_completed=runner.summary['counts']['completed'],
                total_commands_including_calibration=total,confirmations=1,
                scientific_windows='not measured; fast dispatch contract fixture',packet_clock='explicit perfect 8ms simulation'))
            assert not attempts
        finally:
            if app.busy:
                app.on_stop()
                wait_for(lambda:not app.busy,timeout=15)
            app._destroy_window()
    print(json.dumps(dict(passed=True,scenes=len(scenes),output=str(output),real_hardware=False,SDK_network_attempts=attempts),ensure_ascii=False))
