from __future__ import annotations
from pathlib import Path
from datetime import datetime
from queue import Queue,Empty
import gc,os,subprocess,sys,threading,time,tkinter as tk
from tkinter import ttk,filedialog,messagebox
from .common import ROOT,load_json,resolve,save_json,finite,sha_file,storage_path
from .fault_diagnostics import exception_trace,report_fault
from .configuration import Request,Calibration,read_config
from .runner import Signals,run_trial
from .session_gate import blocked_reason,inspect_lock,recovery_status,manual_unlock
from .batch import (BatchRunner,BAND_NAMES,field_context,plan_runs,reviewed_proof,
                    confirmation_text,result_evidence,locate_in_explorer)

MODES={'离线演练（模拟图像/模拟RTDE）':('practice',False),'真实录像回放（无设备）':('replay',False),'硬件影子（只发名义X往返）':('hardware',False),'硬件静止标定采集（不运动）':('hardware',True)}
BANDS={'标准：整段0.1 m/s²':'standard','偏缓：整段0.05 m/s²':'gentle'}
class App:
    """C-style background task + main-thread pump; worker is non-daemon."""
    def __init__(self,root,*,task_entry=run_trial,runtime_plane="XY",prewarm=False,home_factory=None):
        self.operator_home=None;self.export_worker=None
        self.runtime_plane=runtime_plane;self.config_relative="configs/h_yz_config.json" if runtime_plane=="YZ" else "configs/h_config.json"
        self.modes={k.replace("X往返","Y往返") if runtime_plane=="YZ" else k:v for k,v in MODES.items()}
        self.guard_registration=None;self.guard_cancel=threading.Event()
        self._camera_warming=False;self.camera_warm_cancel=threading.Event()
        self.root=root;self.task_entry=task_entry;self.queue=Queue();self.worker=None;self.signals=None;self.busy=False;self.closing=False;self.result=None
        self.batch=None;self.batch_summary=None;self.target_items=[];self.proof_paths=[];self._returned_pending=False;self._last_refresh=0;self.calibration_wizard=None
        self.characteristic=None;self.char_actions=Queue()
        root.title('H组 UR10 CB3｜自动九点与分组运行');root.geometry(f'{min(1080,root.winfo_screenwidth()-80)}x{min(820,root.winfo_screenheight()-90)}');root.protocol('WM_DELETE_WINDOW',self.on_close)
        self.mode=tk.StringVar(value=next(iter(self.modes)));self.band=tk.StringVar(value=next(iter(BANDS)));self.status=tk.StringVar(value='就绪：打开界面不连接设备、不运动')
        self.calibration=tk.StringVar(value=str(ROOT/'configs/h_offline_calibration.json'));self.cal_status=tk.StringVar();self.output=tk.StringVar(value='')
        cfg=load_json(ROOT/self.config_relative);self.max_age=tk.StringVar(value=str(cfg['max_frame_age_ms']));self.deadzone=tk.StringVar(value=str(cfg['deadzone_m_s']))
        self._output_defaults={mode:str(resolve(path)) for mode,path in cfg['output_roots'].items()}
        self.output.set(self._output_defaults['practice'])
        motion_labels=[('stationary_tcp_linear_m_s','静止线速度 m/s'),('stationary_tcp_angular_rad_s','静止角速度 rad/s'),
                       ('stationary_joint_rad_s','静止关节速度 rad/s'),('pose_position_tolerance_m','位置容差 m'),
                       ('pose_rotation_tolerance_rad','姿态容差 rad'),('stop_feedback_max_host_age_ms','停止反馈龄 ms')]
        self.motion_values={k:tk.StringVar(value=str(cfg['motion_evidence'][k])) for k,_ in motion_labels}
        e=load_json(ROOT/'configs/h_replay_example.json');self.replay_example=e
        self.video=tk.StringVar(value=e['video']);self.sidecar=tk.StringVar(value=e['sidecar']);self.robot_log=tk.StringVar(value=e['robot_log'])
        self.field_calibration=tk.StringVar(value=str(resolve(cfg['calibration_file'])))
        try:
            previous=load_json(ROOT/'calibrations/selected.json');selected=resolve(previous['path'])
            Calibration(load_json(selected)).require_field('YZ' if self.runtime_plane=='YZ' else None);self.field_calibration.set(str(selected))
        except (OSError,KeyError,ValueError):pass
        outer=ttk.Frame(root,padding=10);outer.pack(fill='both',expand=True)
        lights=ttk.Frame(outer);lights.pack(fill='x')
        self.field_status=tk.StringVar();self.cabinet_status=tk.StringVar()
        lights.columnconfigure(0,weight=1);lights.columnconfigure(2,weight=1)
        ttk.Label(lights,textvariable=self.field_status,wraplength=330).grid(row=0,column=0,sticky='w',padx=5)
        manual_calibration=ttk.Button(lights,text='首次／重新标定',command=self.open_calibration_wizard);manual_calibration.grid(row=0,column=1,padx=4)
        if runtime_plane=='YZ':manual_calibration.grid_remove()
        ttk.Label(lights,textvariable=self.cabinet_status,wraplength=330).grid(row=0,column=2,sticky='w',padx=5)
        ttk.Label(lights,text='影子模式：补偿只计算',foreground='#a52626').grid(row=0,column=3,sticky='e')
        self.notebook=ttk.Notebook(outer);self.notebook.pack(fill='both',expand=True,pady=8)
        wizard=ttk.Frame(self.notebook,padding=14);advanced=ttk.Frame(self.notebook)
        self.characteristic_panel=ttk.Frame(self.notebook,padding=14)
        self.notebook.add(wizard,text='现场实验（向导模式）');self.notebook.add(advanced,text='高级设置与离线调试')
        self.notebook.add(self.characteristic_panel,text='H1/H2 全特性（44／7 趟）')
        canvas=tk.Canvas(advanced,highlightthickness=0);scroll=ttk.Scrollbar(advanced,orient='vertical',command=canvas.yview)
        canvas.configure(yscrollcommand=scroll.set);scroll.pack(side='right',fill='y');canvas.pack(side='left',fill='both',expand=True)
        panel=ttk.Frame(canvas,padding=10);window=canvas.create_window((0,0),window=panel,anchor='nw')
        panel.bind('<Configure>',lambda _:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda e:canvas.itemconfigure(window,width=e.width))
        self._build_wizard(wizard)
        ttk.Label(panel,text='机械臂执行名义往返，抑振补偿只计算。高级单趟入口保留R4原确认。',foreground='#a52626',wraplength=930).pack(anchor='w',pady=(0,8))
        if runtime_plane=='YZ':
            ttk.Button(panel,text='手动九点／四点标定与模型选择（高级）',command=self.open_calibration_wizard).pack(anchor='w',pady=6)
        line=ttk.Frame(panel);line.pack(fill='x');ttk.Label(line,text='运行方式').pack(side='left')
        modes=ttk.Combobox(line,textvariable=self.mode,values=list(self.modes),state='readonly',width=38);modes.pack(side='left',padx=8);modes.bind('<<ComboboxSelected>>',self.on_mode)
        ttk.Label(line,text='换向档').pack(side='left');ttk.Combobox(line,textvariable=self.band,values=list(BANDS),state='readonly',width=29).pack(side='left',padx=8)
        for label,var,kind in [('高级页标定文件',self.calibration,'calibration'),('向导现场标定（独立）',self.field_calibration,'field_calibration'),('回放录像',self.video,'video'),('帧号/时间sidecar',self.sidecar,'sidecar'),('历史RTDE日志（可选）',self.robot_log,'robot_log')]:
            line=ttk.Frame(panel);line.pack(fill='x',pady=5);ttk.Label(line,text=label,width=24).pack(side='left');ttk.Entry(line,textvariable=var).pack(side='left',fill='x',expand=True)
            ttk.Button(line,text='选择…',command=lambda v=var,k=kind:self.browse(v,k)).pack(side='left',padx=5)
            if kind=='calibration':ttk.Button(line,text='打开标定文件',command=self.open_calibration).pack(side='left')
        ttk.Label(panel,textvariable=self.cal_status,wraplength=920).pack(anchor='w',pady=4)
        line=ttk.Frame(panel);line.pack(fill='x',pady=4)
        ttk.Label(line,text='影子周期固定8 ms；帧龄阈值(ms)').pack(side='left');ttk.Entry(line,textvariable=self.max_age,width=9).pack(side='left',padx=5)
        ttk.Label(line,text='速度死区(m/s)，0=禁用').pack(side='left');ttk.Entry(line,textvariable=self.deadzone,width=12).pack(side='left',padx=5)
        ttk.Button(line,text='保存诊断参数',command=self.save_parameters).pack(side='left',padx=8)
        adjustable=ttk.LabelFrame(panel,text='H 实验容差（当前值，可输入并保存；原保护和控制律独立）',padding=6);adjustable.pack(fill='x',pady=5)
        for i,(key,label) in enumerate(motion_labels):
            ttk.Label(adjustable,text=label).grid(row=i//3,column=(i%3)*2,sticky='w',padx=3)
            ttk.Entry(adjustable,textvariable=self.motion_values[key],width=12).grid(row=i//3,column=(i%3)*2+1,padx=5,pady=3)
        line=ttk.Frame(panel);line.pack(fill='x',pady=4);ttk.Label(line,text='结果根目录（空=按配置）',width=24).pack(side='left');ttk.Entry(line,textvariable=self.output).pack(side='left',expand=True,fill='x')
        controls=ttk.Frame(panel);controls.pack(fill='x',pady=10)
        self.start_button=ttk.Button(controls,text='开始一趟',command=self.start);self.start_button.pack(side='left',padx=5)
        self.advanced_stop=ttk.Button(controls,text='快速安全急停（受控减速）',command=self.on_stop,state='disabled');self.advanced_stop.pack(side='left',padx=5)
        ttk.Button(controls,text='打开结果目录',command=self.open_results).pack(side='left',padx=5);ttk.Button(controls,text='打开本趟ZIP',command=self.open_zip).pack(side='left',padx=5)
        ttk.Button(controls,text='打开集中指南',command=lambda:os.startfile(ROOT/'H_GROUP_GUIDE.md')).pack(side='right')
        self.log=tk.Text(panel,height=8,wrap='word');self.log.pack(fill='both',expand=True)
        footer=ttk.LabelFrame(outer,text='结果与熔断指引区',padding=8);footer.pack(fill='x')
        self.stop_button=ttk.Button(footer,text='快速安全急停（受控减速）',command=self.on_stop,state='disabled');self.stop_button.pack(anchor='w')
        ttk.Label(footer,text='软件受控停止｜紧急危险请用实体急停',foreground='#a52626').pack(anchor='w')
        ttk.Label(footer,textvariable=self.status,wraplength=1000).pack(anchor='w',pady=4)
        self.result_text=tk.StringVar(value='验真完成后，由人把ZIP送审，再手动启动一批。')
        result_label=ttk.Label(footer,textvariable=self.result_text,wraplength=1000,foreground='#a52626');result_label.pack(anchor='w')
        line=ttk.Frame(footer);line.pack(fill='x',pady=3);target_row=line
        self.target_list=ttk.Combobox(line,state='readonly',width=78);self.target_list.pack(side='left',fill='x',expand=True)
        ttk.Button(line,text='打开并选中要发给 AI 的文件',command=self.locate_target).pack(side='left',padx=5)
        self.recovery_button=ttk.Button(footer,text='核查并解除上次 H 会话锁',command=self.recover_session);self.recovery_button.pack(anchor='w')
        if runtime_plane=='YZ':
            lights.pack_forget();footer.pack_forget()
            stopbar=ttk.Frame(outer,padding=(4,2));stopbar.pack(fill='x',before=self.notebook)
            self.stop_button=ttk.Button(stopbar,text='受控停止 · 取消后续运动',command=self.on_stop,state='disabled');self.stop_button.pack(side='left')
            ttk.Label(stopbar,text='软件受控停止；紧急危险用实体急停',foreground='#a52626').pack(side='right',padx=10)
            ttk.Label(panel,textvariable=self.field_status,wraplength=920).pack(anchor='w',pady=4)
            ttk.Label(panel,textvariable=self.cabinet_status,wraplength=920).pack(anchor='w',pady=4)
            for child in wizard.winfo_children():child.pack_forget()
            from .operator_home import OperatorHome
            self.operator_home=(home_factory or OperatorHome)(self,wizard)
            self.notebook.hide(self.characteristic_panel);self.notebook.tab(wizard,text='现场实验')
            ttk.Button(panel,text='打开本次详细记录',command=lambda:os.startfile(self.batch.root if self.batch and hasattr(self.batch,'root') else ROOT/'results')).pack(anchor='w',pady=6)
            footer.configure(text='运行状态');result_label.pack_forget();target_row.pack_forget();self.recovery_button.pack_forget()
        self.mutable_widgets=[]
        def collect(widget):
            for child in widget.winfo_children():
                if isinstance(child,(ttk.Entry,ttk.Combobox,ttk.Checkbutton,ttk.Button)) and child not in (self.advanced_stop,self.stop_button,self.target_list):
                    if not isinstance(child,ttk.Button) or child.cget('text') not in ('打开结果目录','打开本趟ZIP','打开集中指南','打开并选中要发给 AI 的文件','刷新本地状态'):
                        self.mutable_widgets.append((child,str(child.cget('state'))))
                collect(child)
        collect(outer);del collect  # break the recursive closure's reference to this Tk owner
        ttk.Style(root).configure('Danger.TButton',foreground='#b31515',font=('Microsoft YaHei UI',11,'bold'))
        self.stop_button.configure(style='Danger.TButton');self.advanced_stop.configure(style='Danger.TButton')
        if runtime_plane=='YZ':
            style=ttk.Style(root);style.theme_use('clam');style.configure('Danger.TButton',foreground='white',background='#c21d27',font=('Microsoft YaHei UI',12,'bold'),padding=(16,8));style.map('Danger.TButton',background=[('active','#a51620')])
            self.notebook.select(wizard)
            self.status.set('')
        self.update_calibration();self.refresh_field_status();root.after(60,self._pump)
        if prewarm and runtime_plane=='YZ':root.after(180,self.start_camera_warmup)
    def start_camera_warmup(self):
        if self.busy or self.closing:return
        if self.operator_home and self.operator_home.defer_camera_action(self.start_camera_warmup):return
        self._camera_warming=True;self.camera_warm_cancel=threading.Event();self._set_busy(True);self._returned_pending=False
        self.status.set('准备中：只预热相机和识别器；不连接Control、不武装旧护栏、不发运动')
        def work():
            try:
                from .calibration_capture import sample_camera
                from .queue_plan import make_plan
                cfg=load_json(ROOT/self.config_relative);site=load_json(resolve(cfg['site_file']))
                self.relative_plans={b:make_plan(b,plane='YZ').to_dict() for b in ('A','B')}
                data,image=sample_camera(site,{},self.camera_warm_cancel,limit=12,duration_s=.4)
                self.queue.put(('camera_warm_ready',dict(actual_camera_serial=data.get('actual_camera_serial'),resolution_wh=data.get('resolution_wh'),valid_frames=data.get('valid_frames'),cancelled=self.camera_warm_cancel.is_set())))
            except BaseException as exc:
                report_fault('camera_warmup','相机尚未就绪',str(exc) or type(exc).__name__,exc=exc)
                self.queue.put(('camera_warm_error',repr(exc)))
            finally:self._camera_warming=False;self.queue.put(('worker_returned',None))
        self.worker=threading.Thread(target=work,name='H-YZ-camera-only-prewarm',daemon=False);self.worker.start()
    def _build_wizard(self,panel):
        ttk.Label(panel,text='机械臂执行名义往返，抑振补偿只计算',font=('Microsoft YaHei UI',15,'bold'),foreground='#a52626').pack(anchor='w',pady=(0,12))
        ttk.Label(panel,text='静止联调 → 首趟验真并停住 → 人工把包发给 AI 审查 → 手动启动一批',wraplength=950).pack(anchor='w',pady=8)
        ttk.Button(panel,text='① 一键静止联调（不运动）',command=lambda:self.start_wizard('capture')).pack(anchor='w',pady=7)
        line=ttk.Frame(panel);line.pack(fill='x',pady=7)
        ttk.Button(line,text='② 一键首趟验真（跑完即停）',command=lambda:self.start_wizard('verify')).pack(side='left')
        self.verify_both=tk.BooleanVar(value=False)
        ttk.Checkbutton(line,text='标准＋偏缓各 1 趟',variable=self.verify_both).pack(side='left',padx=14)
        box=ttk.LabelFrame(panel,text='③ 批量连跑（重复性统计）',padding=10);box.pack(fill='x',pady=8)
        self.standard_count=tk.StringVar(value='5');self.gentle_count=tk.StringVar(value='5');self.interval=tk.StringVar(value='5')
        line=ttk.Frame(box);line.pack(fill='x')
        for label,var in [('标准趟数',self.standard_count),('偏缓趟数',self.gentle_count),('收尾后间隔（秒）',self.interval)]:
            ttk.Label(line,text=label).pack(side='left',padx=4);ttk.Entry(line,textvariable=var,width=9).pack(side='left',padx=4)
        self.proof_status=tk.StringVar(value='默认带入本次成功的硬件名义验真包；重开窗口可手选。')
        ttk.Label(box,textvariable=self.proof_status,wraplength=900).pack(anchor='w',pady=6)
        ttk.Button(box,text='选择已人工审阅的同柜同标定名义ZIP…',command=self.choose_proof).pack(anchor='w',pady=4)
        ttk.Button(box,text='一键批量连跑（重复性统计）',command=lambda:self.start_wizard('batch')).pack(anchor='w',pady=7)
        self.progress_text=tk.StringVar(value='就绪；默认标准、偏缓交替，各5趟，共10趟。')
        ttk.Label(panel,textvariable=self.progress_text,font=('Microsoft YaHei UI',13),wraplength=950).pack(anchor='w',pady=12)
        self.progress=ttk.Progressbar(panel,mode='determinate',maximum=10);self.progress.pack(fill='x',ipady=9,pady=6)
        ttk.Button(panel,text='刷新本地状态',command=self.refresh_field_status).pack(anchor='w',pady=8)
        box=ttk.LabelFrame(self.characteristic_panel,text='H1基准与H2开环摸底（现场登记后使用）',padding=12);box.pack(fill='x',pady=8)
        ttk.Label(box,text='先登记本台安装允许范围及工具参数；空载跑A。\nA结束后程序交回现场，装好一组配重，再独立登记并点击B。',wraplength=900).pack(anchor='w',pady=8)
        self.char_registration=tk.StringVar(value=str(ROOT/'configs/h2_site_registration.json'))
        line=ttk.Frame(box);line.pack(fill='x')
        ttk.Entry(line,textvariable=self.char_registration).pack(side='left',fill='x',expand=True)
        ttk.Button(line,text='选择本批现场登记…',command=lambda:self.browse(self.char_registration,'h2')).pack(side='left')
        ttk.Button(line,text='打开登记文件',command=lambda:os.startfile(self.char_registration.get())).pack(side='left',padx=4)
        ttk.Button(box,text='将当前位置设为新原点与100 mm护栏中心',command=self.start_guard_registration).pack(anchor='w',pady=5)
        ttk.Button(box,text='九点YZ标定／选择匹配模型',command=self.open_calibration_wizard).pack(anchor='w',pady=3)
        ttk.Button(box,text='批次 A：空载全特性一键连跑（44 趟）',command=lambda:self.start_characteristic('A')).pack(anchor='w')
        ttk.Button(box,text='批次 B：配重摸底一键连跑（7 趟）',command=lambda:self.start_characteristic('B')).pack(anchor='w')
        self.char_check=tk.StringVar(value='预检：未验证；B装配重后独立登记、人工启动。')
        ttk.Label(box,textvariable=self.char_check,wraplength=930).pack(anchor='w')
        line=ttk.Frame(box);line.pack(fill='x')
        self.char_scale=ttk.Button(line,text='一键按0.7×缩放本批次路点（仅H2）',command=lambda:self.char_actions.put('scale'),state='disabled');self.char_scale.pack(side='left')
        self.char_retry=ttk.Button(line,text='已调整摆位，重新预检',command=lambda:self.char_actions.put('retry'),state='disabled');self.char_retry.pack(side='left',padx=6)
        ttk.Label(self.characteristic_panel,textvariable=self.progress_text,font=('Microsoft YaHei UI',13),wraplength=930).pack(anchor='w',pady=15)
        self.char_progress=ttk.Progressbar(self.characteristic_panel,mode='determinate',maximum=44);self.char_progress.pack(fill='x',ipady=8)
        text=('H1沿+Y13mm，固定+Z影子；H2使用基座YZ平面。\n固定C三维100mm护栏；批次O在点击A/B后冻结，人工移位须重新点击A/B。\n视野红灯可一次选择0.7×H2几何并复检，H1仍13mm。' if self.runtime_plane=='YZ' else 'H1：原版5mm/s、13mm往返，影子只计算。\n视野红灯可手动点动后复检，或一次选择0.7×几何；H1仍为13mm。')
        ttk.Label(self.characteristic_panel,text=text+'\n运动前1.5s、终点余震2s，慢速复位独立记录。\nWarning记录后可继续；安全故障或人工停止取消所有余下派发。',wraplength=930).pack(anchor='w',pady=15)
    def start_characteristic(self,batch):
        if self.busy or self.closing:return
        if getattr(self,'operator_home',None):
            self.operator_home.batch=batch;self.operator_home.A_complete=False;self.notebook.select(0);self.operator_home.refresh();return
        first_click_ns=time.perf_counter_ns()
        try:
            from .characteristic_batch import CharacteristicRunner
            registration=load_json(self.char_registration.get())
            context=field_context(self.config_relative,self.field_calibration.get(),self.output.get(),motion=True,required_plane='YZ' if self.runtime_plane=='YZ' else None)
            reason=blocked_reason(context.ip)
            if reason:self._old_lock(context.ip,reason);return
            self.characteristic=CharacteristicRunner(context,batch,registration,notify=lambda n,v:self.queue.put((n,v)),clicked_ns=first_click_ns)
            self.batch=self.characteristic;self.current_total=len(self.characteristic.plan.trials);self._targets([])
            self.char_progress.configure(maximum=self.current_total,value=0);self._set_busy(True);self._returned_pending=False
            self.char_actions=Queue()
            self.worker=threading.Thread(target=self._characteristic_worker,name='H2-UI-queue-owner',daemon=False);self.worker.start()
        except Exception as exc:
            report_fault('batch_'+batch,'批次未启动',str(exc) or type(exc).__name__,exc=exc)
            self.status.set('未启动：'+str(exc))
    def start_guard_registration(self):
        if self.busy or self.closing:return
        self._guard_setup_active=True;self.guard_cancel=threading.Event();self.guard_generation=time.perf_counter_ns()
        self.batch=None;self.signals=None;self._set_busy(True);self._returned_pending=False
        self.worker=threading.Thread(target=self._guard_registration_worker,args=(self.guard_generation,),name='H-YZ-receive-only-guard-setup',daemon=False);self.worker.start()
    def _guard_registration_worker(self,generation):
        transaction=None
        errors=[];failure_trace=None
        def ask(text):
            done=threading.Event();answer=[];self.queue.put(('guard_confirm',(generation,text,done,answer)))
            while not done.wait(.02):
                if self.guard_cancel.is_set():return False
            return bool(answer and answer[0]) and not self.guard_cancel.is_set()
        try:
            from .guard_registration import GuardRegistration
            cfg=read_config('configs/h_yz_config.json');site=load_json(resolve(cfg['site_file']))
            transaction=GuardRegistration(site['robot']['ip'],cfg['motion_evidence']);transaction.stop=self.guard_cancel;self.guard_registration=transaction
            preview=transaction.preview()
            first=ask(f"只读实测，不发运动。控制柜 {preview['robot_ip']}\n旧中心：{preview['old_center']}\n拟设六维：{preview['new_center']}\n相距 {preview['distance_mm']} mm；固定球半径100mm。\n确认本次现场位置与净空，并继续第二次确认？")
            if not first:return
            second=ask('第二次确认：将当前实测点写为新原点与固定100mm护栏中心。\n最终写入前会重新验证停稳、位置、互斥和旧版本；不发回家或接近运动。确认写入？')
            if not second:return
            result=transaction.commit(first_confirmed=True,second_confirmed=True)
            self.queue.put(('guard_updated',result))
        except BaseException as exc:
            failure_trace=exception_trace(exc)
            errors.append(str(exc) or type(exc).__name__)
        finally:
            try:
                if transaction:transaction.close()
            except BaseException as exc:
                failure_trace=failure_trace or exception_trace(exc)
                errors.append('设备收尾待核查：'+(str(exc) or type(exc).__name__))
            finally:
                self.guard_registration=None;self._guard_setup_active=False
                if errors:
                    reason='。'.join(errors)
                    source=getattr(transaction,'record_dir',None)
                    details=dict(result={'sample_passes':getattr(transaction,'sample_passes',[])},
                                 cleanup={'receive_closed':getattr(transaction,'receive_closed',None)})
                    recorded=report_fault('guard_registration','只读设定100 mm护栏中心失败',reason,
                                          trace=failure_trace,source=source,details=details)
                    self.queue.put(('guard_error',dict(reason=reason,source=source,trace=failure_trace,details=details,recorded=recorded)))
                self.queue.put(('worker_returned',None))
    def _characteristic_worker(self):
        runner=self.characteristic
        try:
            runner.prepare()
            if runner.summary['state']=='blocked':runner.report_failure();return
            self.queue.put(('characteristic_confirm',runner.confirmation()))
            while not runner.cancelled.is_set():
                try:action=self.char_actions.get(timeout=.05)
                except Empty:continue
                if action=='decline':runner.cancel();break
                if action=='scale':runner.scale()
                if action in ('approve','scale','retry'):
                    if not runner.approved:runner.approve()
                    runner.precheck_requested_ns=time.perf_counter_ns();runner.run()
                    if runner.summary['state']!='preflight_wait':return
            runner.close_session();runner.summary['state']='aborted';runner.save()
        except BaseException as exc:
            runner.cancel();runner.summary.update(state='failed',reason=repr(exc))
            try:runner.close_session()
            except Exception as closing:runner.summary['cleanup_error']=repr(closing)
            try:runner.save()
            finally:runner.report_failure(exception_trace(exc))
        finally:self.queue.put(('worker_returned',None))
    def refresh_field_status(self):
        try:
            if self.field_calibration.get():
                cal=Calibration(load_json(resolve(self.field_calibration.get())))
                try:cal.require_field('YZ' if self.runtime_plane=='YZ' else None);text=f'现场标定：{cal.id} 已载入，开跑时核相机；{cal.model}，精度供参考，可继续'
                except ValueError:text='现场标定：待标定，可静止采集'
            else:text='现场标定：待重新进行九点标定'
            self.field_status.set(text)
            cfg=load_json(ROOT/self.config_relative);site=load_json(resolve(cfg['site_file']))
            reason=blocked_reason(site['robot']['ip'])
            own=self.batch.active if self.batch else self.signals
            self.cabinet_status.set(f"控制柜 {site['robot']['ip']}："+('本趟占用' if self.busy and own else '待核查旧锁' if reason else '无本地锁（开跑时预检）'))
        except Exception as exc:self.field_status.set('现场配置待核查：'+str(exc));self.cabinet_status.set('控制柜：未知')
    def choose_proof(self):
        if self.busy:return
        path=filedialog.askopenfilename(parent=self.root,title='选择已审名义验真ZIP',filetypes=[('验真ZIP','*.zip')])
        if path:self.proof_paths=[path];self.proof_status.set('已选择：'+path+'；开批时核对同柜同标定')
    def select_field_calibration(self,path):
        path=Path(path).resolve(strict=True);cal=Calibration(load_json(path));cal.require_field('YZ' if self.runtime_plane=='YZ' else None)
        self.field_calibration.set(str(path));self.proof_paths=[]
        from .calibration_selection import select_field_calibration_file
        selected_root=self.operator_home.storage_root if self.operator_home else ROOT
        select_field_calibration_file(path,root=selected_root,plane='YZ' if self.runtime_plane=='YZ' else None)
        self.proof_status.set('现场标定已选用；首次或改标定后请另行验真并送审。')
        self.refresh_field_status()
    def restart_auto_calibration(self):
        if self.busy or self.closing or not self.operator_home:return
        if not messagebox.askyesno('重新进行九点标定',
            '确认后将失效当前标定，并重新进入自动九点标定向导。\n旧标定文件保留；另行点击“开始自动九点标定”后机械臂才会移动。\n是否继续？',parent=self.root):return
        try:self.operator_home.restart_calibration()
        except OSError as exc:
            messagebox.showerror('重新标定未开始',str(exc),parent=self.root);return
        self.notebook.select(0);self.refresh_field_status()
    def open_calibration_wizard(self,*,onboarding=False):
        if self.busy or self.closing:return
        if self.operator_home and self.operator_home.defer_camera_action(lambda:self.open_calibration_wizard(onboarding=onboarding)):return
        cfg=load_json(ROOT/self.config_relative);site=load_json(resolve(cfg['site_file']));reason=blocked_reason(site['robot']['ip'])
        if reason:self._old_lock(site['robot']['ip'],reason);return
        from .calibration_wizard import CalibrationWizard
        self.batch=None;self.signals=None;self._set_busy(True)
        try:self.calibration_wizard=CalibrationWizard(self,onboarding=onboarding,plane=self.runtime_plane)
        except Exception:
            self._set_busy(False);raise
    def _set_busy(self,value):
        self.busy=value
        for widget,state in self.mutable_widgets:widget.configure(state='disabled' if value else state)
        for button in (self.stop_button,self.advanced_stop):button.configure(state='normal' if value else 'disabled')
    def start_wizard(self,kind):
        if self.busy or self.closing:return
        if self.operator_home and self.operator_home.defer_camera_action(lambda:self.start_wizard(kind)):return
        try:
            self.result=None;self._targets([]);self.result_text.set('正在核对本地配置；尚未启动。')
            if kind!='capture':
                try:Calibration(load_json(resolve(self.field_calibration.get()))).require_field('YZ' if self.runtime_plane=='YZ' else None)
                except (OSError,ValueError,KeyError):
                    self.open_calibration_wizard(onboarding=True);self.status.set('待标定：可开始九点标定或选已有现场标定；此时未启动名义往返。');return
            context=field_context(self.config_relative,self.field_calibration.get(),self.output.get(),motion=kind!='capture',required_plane='YZ' if self.runtime_plane=='YZ' else None)
            reason=blocked_reason(context.ip)
            if reason:
                self._old_lock(context.ip,reason);return
            if kind=='capture':bands,delay=('standard',),0.
            elif kind=='verify':bands,delay=(('standard','gentle') if self.verify_both.get() else ('standard',)),0.
            else:bands,delay=plan_runs(self.standard_count.get(),self.gentle_count.get(),self.interval.get())
            proofs=[reviewed_proof(p,context) for p in self.proof_paths] if kind=='batch' else []
            if kind=='batch' and not proofs:raise ValueError('缺少同柜同标定的已审名义验真包；请先验真、人工审阅，或手选已审ZIP')
            if kind!='capture' and not messagebox.askyesno('确认本次验真计划' if kind=='verify' else '确认整批计划（仅此次）',confirmation_text(kind,bands,delay,context,proofs),parent=self.root):
                self.status.set('未确认计划；启动数为零');return
            if kind=='verify':self.proof_paths=[]
            self.batch=BatchRunner(context,bands,delay,kind=kind,task_entry=self.task_entry,approved=True,proofs=proofs,notify=lambda n,v:self.queue.put((n,v)))
            self.batch_summary=None;self.current_total=len(bands);self._set_busy(True);self._returned_pending=False
            self.progress.configure(maximum=len(bands),value=0);self.progress_text.set(f'本次{len(bands)}趟，准备开始')
            self.status.set('后台执行中；立即停止会取消余下计划并保存活动趟')
            self.worker=threading.Thread(target=self._run_batch,name='H-UI-batch-finally-owner',daemon=False);self.worker.start()
        except Exception as exc:
            report_fault(kind,'任务未启动',str(exc) or type(exc).__name__,exc=exc)
            self.status.set('未启动：'+str(exc));self.result_text.set('启动数为零；请核对提示后手动重试。')
    def _run_batch(self):
        try:self.batch.run()
        except BaseException as exc:
            report_fault('advanced_batch','任务异常',str(exc) or type(exc).__name__,exc=exc,source=self.batch.directory)
            self.queue.put(('fatal',repr(exc)))
        finally:self.queue.put(('worker_returned',None))
    def _targets(self,items):
        self.target_items=[(label,str(Path(path).resolve())) for label,path in items if path and Path(path).exists()]
        self.target_list.configure(values=[label+' | '+path for label,path in self.target_items])
        self.target_list.set('')
        if self.target_items:self.target_list.current(0)
    def locate_target(self):
        index=self.target_list.current()
        if index<0 or index>=len(self.target_items):self.status.set('本趟目录尚未建立或目标文件不存在；没有选用上一趟成功包');return
        try:locate_in_explorer(self.target_items[index][1])
        except Exception as exc:self.status.set('定位失败：'+str(exc))
    def _old_lock(self,ip,reason):
        snapshot=inspect_lock(ip);data=snapshot['data'] if snapshot else {};directory=data.get('run_directory')
        self._targets([('上次会话目录',directory)])
        self.status.set(reason+'；核查并解除上次 H 会话锁，之后手动重新发起。')
        self.result_text.set('上次会话：'+str(data.get('run_id') or directory or '目录尚未建立')+'；定位故障文件发给 AI。')
    def _show_row(self,row):
        warnings='；warning：'+','.join(row['warning_codes']) if row['warning_codes'] else ''
        trigger=row.get('first_trigger') or {}
        cause=' / '.join(str(trigger.get(k) or '') for k in ('module','condition_code','phase','exception_original')).strip(' /')
        cause=cause or row.get('archive_error') or row.get('exception_original') or row['outcome']
        self.status.set(f"第 {row['index']}/{getattr(self,'current_total',1)} 趟{BAND_NAMES[row['band']]}：{cause}"+warnings)
        self.result_text.set('定位故障文件发给 AI。' if row['outcome']!='completed' else '本趟已完成'+warnings)
        if row.get('zip'):self._targets([(f"第{row['index']}趟{BAND_NAMES[row['band']]} {row['outcome']}",row['zip'])])
        else:
            self._targets([('本趟证据目录',row.get('directory'))])
            self.result_text.set('无ZIP；应发送实际存在的文件：'+(', '.join(row['fallback_files']) or '目录尚未建立；没有上一趟替代文件'))
    def _show_batch(self,summary):
        self.batch_summary=summary;counts=summary['counts'];self.progress.configure(value=counts['started'])
        self.log.insert('end',f"批次 {summary['state']}：{counts}\n")
        if summary['state'] in ('created','running'):return
        if summary['state']=='waiting_review':
            self.progress_text.set('验真完成，等待人工审查；不会自动启动批次')
            self.result_text.set('请分别发送以下验真ZIP给 AI 审查，再手动启动一批。')
            self._targets([(f"第{r['index']}趟{BAND_NAMES[r['band']]}",r['zip']) for r in summary['runs']])
        elif summary['state']=='completed':
            self.progress_text.set(f"本次已完成{counts['completed']}/{counts['planned']}趟；告警{counts['with_warnings']}趟")
            self.result_text.set('请发送 batch_summary.json；各趟warning及有效峰值统计已逐一记录。')
            self._targets([('本批汇总',summary['summary_path'])])
            if summary['kind']=='capture':
                self._show_row(summary['runs'][-1]);self.progress_text.set('静止联调完成（未发名义运动），请发送本趟ZIP')
        else:
            self.progress_text.set(f"本批{summary['state']}；后{counts['not_started']}趟未启动")
            old=summary.get('old_session')
            if summary['runs'] and summary['runs'][-1]['outcome']!='completed':
                self._show_row(summary['runs'][-1])
                if old:self.result_text.set(self.result_text.get()+' 核查并解除上次 H 会话锁。');self.recovery_button.configure(style='Danger.TButton')
            elif old:
                self._old_lock(summary['controller'],old['reason'])
            else:self._targets([('本批部分汇总',summary['summary_path'])])
            self.result_text.set(self.result_text.get()+f" 后{counts['not_started']}趟未启动；原因：{summary.get('reason')}。")
    def save_parameters(self):
        if self.busy:return
        try:
            age=float(self.max_age.get());dz=float(self.deadzone.get())
            if not finite(age) or not 0<age<10000 or not finite(dz) or dz<0:raise ValueError('帧龄须在0到10000ms内；死区非负')
            cfg=load_json(ROOT/self.config_relative);cfg.update(max_frame_age_ms=age,deadzone_m_s=dz)
            for k,v in self.motion_values.items():cfg['motion_evidence'][k]=float(v.get())
            import tempfile
            with tempfile.TemporaryDirectory(prefix='H-config-') as folder:
                candidate=Path(folder)/'candidate.json';save_json(candidate,cfg);read_config(candidate)
            save_json(ROOT/self.config_relative,cfg);self.status.set(f'已保存：帧龄{age:g}ms，速度死区{dz:g}m/s；下一趟冻结这些值。')
        except Exception as exc:self.status.set('参数未保存：'+str(exc))
    def update_calibration(self):
        try:
            c=Calibration(load_json(self.calibration.get()));text=f'标定：{c.id} / {c.data.get("kind")} / '+('有效' if c.valid else '未配置：'+c.reason)
        except Exception as exc:text='标定文件不可读：'+str(exc)
        self.cal_status.set(text)
    def on_mode(self,*_):
        mode,_=self.modes[self.mode.get()]
        if not self.output.get() or self.output.get() in self._output_defaults.values():self.output.set(self._output_defaults[mode])
        self.calibration.set(str(ROOT/'configs'/('h_xy_calibration.json' if mode=='hardware' else 'h_offline_calibration.json')));self.update_calibration()
    def browse(self,var,kind):
        if self.busy:return
        path=filedialog.askopenfilename(parent=self.root)
        if path:var.set(path)
        if kind=='calibration':self.update_calibration()
        if kind=='field_calibration':self.refresh_field_status()
    def open_calibration(self):
        p=Path(self.calibration.get())
        if p.exists():os.startfile(p)
    def make_request(self):
        mode,capture_only=self.modes[self.mode.get()];r=Request(mode=mode,band=BANDS[self.band.get()],config_path=self.config_relative if mode=='hardware' else 'configs/h_config.json',calibration_path=self.calibration.get(),output_root=self.output.get(),capture_only=capture_only,replay_video=self.video.get(),replay_sidecar=self.sidecar.get(),replay_robot_log=self.robot_log.get())
        if r.replay_video==self.replay_example['video'] and r.replay_sidecar==self.replay_example['sidecar']:
            r.replay_start_index=self.replay_example['start_index'];r.replay_end_index=self.replay_example['end_index_exclusive']
        return r
    def start(self):
        if self.busy or self.closing:return
        if self.operator_home and self.operator_home.defer_camera_action(self.start):return
        if self.hardware_blocked():return
        self.update_calibration();request=self.make_request();self.batch=None;self._set_busy(True);self.result=None;self._targets([]);self._returned_pending=False;self.current_total=1
        self.status.set('后台执行中；可随时请求停止，收尾后才关闭窗口')
        self.signals=Signals(lambda name,value:self.queue.put((name,value)));self.worker=threading.Thread(target=self._run_task,args=(request,),name='H-UI-trial-finally-owner',daemon=False);self.worker.start()
    def _run_task(self,request):
        def confirm(prompt):
            done=threading.Event();answer=[];self.queue.put(('confirm',(prompt,done,answer)))
            while not done.wait(.05):
                if self.signals.stop.is_set():return False
            return bool(answer and answer[0])
        try:
            result=self.task_entry(request,signals=self.signals,confirm=confirm)
            row=result_evidence(result,self.signals,0,request.band)
            if row['outcome'] in ('failed','aborted'):
                report_fault('advanced_single','单趟实验未完成',row.get('exception') or row.get('first_trigger') or row['outcome'],
                             source=row.get('directory'),details=dict(result=result,evidence=row))
            self.queue.put(('single_returned',(result,row,request)))
        except BaseException as exc:
            row=result_evidence(None,self.signals,0,request.band,repr(exc))
            report_fault('advanced_single','单趟实验异常',str(exc) or type(exc).__name__,exc=exc,source=row.get('directory'),details={'result':row})
            self.queue.put(('single_failure',row))
            self.queue.put(('fatal',repr(exc)))
        finally:self.queue.put(('worker_returned',None))
    def on_stop(self):
        if not self.busy:return
        if getattr(self,'operator_home',None) and self.operator_home.cancel_camera_handoff():return
        if self.operator_home and getattr(self.operator_home,'facts_reading',False):
            self.operator_home.facts_cancel.set();self.status.set('已取消只读数值采集，等待接收连接释放');return
        if self._camera_warming:self.camera_warm_cancel.set();self.status.set('已取消相机预热，等设备所有者释放；零运动');return
        if getattr(self,'_guard_setup_active',False):self.guard_cancel.set();self.status.set('已取消只读设点；不创建Control、不写新中心');return
        if self.calibration_wizard:self.calibration_wizard.cancel_sampling();return
        if self.batch:self.batch.cancel()
        elif self.signals and not self.signals.stop.is_set():self.signals.manual_stop()
        self.status.set('已请求停止，正在保存；已取消余下计划，停稳以R4反馈为准')
    def recover_session(self):
        try:
            if self.busy:self.status.set('当前试次尚未结束，不能解除会话锁');return
            cfg=load_json(ROOT/self.config_relative);site=load_json(resolve(cfg['site_file']));ip=site['robot']['ip']
            snapshot=inspect_lock(ip)
            if snapshot is None:self.status.set('此柜没有待核查的 H 会话锁');return
            data=snapshot['data']
            prompt=(f'控制柜：{ip}\n旧试次：{data.get("run_id") or data.get("run_directory")}\n原因：{data.get("reason",data.get("status"))}\n'
                    f'回执：{data.get("run_directory")}/session_cleanup.json\n\n请在示教器确认机械臂已停、旧运动及外部控制程序已结束、没有其他发送者；原保护报警按现场流程处理。以上均已现场核对？')
            if not messagebox.askyesno('现场核查（第一次确认）',prompt,parent=self.root):return
            okay,why=recovery_status(snapshot)
            if not okay:raise RuntimeError(why)
            if not messagebox.askyesno('仅解除所显示的旧 H 锁（二次确认）',why+'\n只处理本地锁，不连接控制柜、不发运动、不自动复位；下次须手动开始完整预检。确认解除？',parent=self.root):return
            receipt=manual_unlock(snapshot,field_confirmed=True,operator_confirmed=True,reason='操作者完成示教器/外部程序/其他发送者现场核查并二次确认')
            self.status.set('已解除所显示的旧 H 锁；下次手动开始完整预检。');self.log.insert('end',str(receipt)+'\n')
        except Exception as exc:
            report_fault('session_recovery','会话锁未解除',str(exc) or type(exc).__name__,exc=exc)
            self.status.set('会话锁未解除：'+str(exc))
        finally:
            if self.operator_home:self.operator_home.refresh()
    def on_close(self):
        home=getattr(self,'operator_home',None)
        if home and (not self.busy or home._preview_handoff) and home.defer_camera_action(self._destroy_window):
            self.closing=True
            return
        if home:home.preview.stop_idle()
        if self.calibration_wizard:self.closing=True;self.calibration_wizard.close();return
        if self.busy:self.closing=True;self.on_stop();self.status.set('正在收尾和封包；完成后关闭窗口。')
        else:self._destroy_window()
    def _destroy_window(self):
        if getattr(self,'operator_home',None):self.operator_home.close_preview()
        for token in self.root.tk.call('after','info'):
            try:self.root.after_cancel(token)
            except tk.TclError:pass
        if self.batch:self.batch.notify=lambda *_:None
        if self.signals:self.signals.notify=lambda *_:None
        self.root.destroy()
        gc.collect()  # Tk objects must be reclaimed here, before a later worker triggers GC.
    def _pump(self):
        try:
            while True:
                name,value=self.queue.get_nowait()
                if self.operator_home and name in ('auto_cal_progress','auto_cal_done','home_batch_done','facts_ready'):
                    self.operator_home.handle(name,value);continue
                if self.operator_home and name=='phase' and self.busy:
                    self.operator_home.handle(name,value);self.log.insert('end',str(value)+'\n');continue
                if name=='confirm':
                    prompt,done,answer=value
                    answer.append(False if self.closing else messagebox.askyesno('确认名义运动（无补偿）',prompt,parent=self.root));done.set()
                elif name=='guard_confirm':
                    generation,text,done,answer=value
                    valid=generation==self.guard_generation and not self.guard_cancel.is_set() and not self.closing and self._guard_setup_active
                    answer.append(bool(valid and messagebox.askyesno('人工登记固定护栏中心',text,parent=self.root)));done.set()
                elif name=='guard_updated':
                    if self.characteristic:self.characteristic.green=None;self.characteristic.cancelled.set()
                    self.status.set('已登记100mm固定中心；旧预检/授权作废，下一批重新点击取得O。版本 '+value['version'])
                elif name=='guard_error':
                    self.status.set('护栏中心未确认更新：'+value['reason'])
                    if self.operator_home:
                        self.operator_home.show_failure('只读设定100 mm护栏中心失败',value['reason'],entry='guard_registration',
                            source=value['source'],trace=value['trace'],details=value['details'],recorded=value['recorded'])
                elif name=='camera_warm_ready':self.status.set('相机预热已释放，零运动。'+str(value)+'；点击A/B后独立连接、取得O并验框')
                elif name=='camera_warm_error':self.status.set('相机尚未就绪，可核对MVS/序列号后重试：'+str(value))
                elif name=='phase':self.status.set('阶段：'+str(value));self.log.insert('end',str(value)+'\n');self.log.see('end')
                elif name=='characteristic_confirm':
                    approved=not self.closing and messagebox.askyesno('确认整批及可选0.7版',value,parent=self.root)
                    self.char_actions.put('approve' if approved else 'decline')
                elif name=='characteristic_preflight':
                    text=f"预检 {value['status']}："+(f"最小边距 {value['minimum_margin_px']:.1f}px，{value.get('limiting_trial','')} {value.get('side','')}" if value.get('minimum_margin_px') is not None else value.get('reason','未验证'))
                    if value['status']=='red':
                        move=value.get('suggested_base_move_mm')
                        axis_label='YZ' if self.characteristic and self.characteristic.plan.plane=='YZ' else 'XY'
                        text+=f'；整批点动建议 {axis_label} {move} mm（手动，Z负为下）' if move else '；'+value.get('downward_clearance_status','无兼容固定护栏的整批点动建议')
                    self.char_check.set(text)
                    for button in (self.char_scale,self.char_retry):button.configure(state='normal' if value['status']!='green' else 'disabled')
                elif name=='characteristic_warning':self.result_text.set('最近 Warning：'+str(value)+'；证据已记录')
                elif name=='characteristic_summary':
                    self.batch_summary=value;counts=value['counts'];self.char_progress.configure(value=counts['completed'])
                    if self.operator_home:self.operator_home.handle('home_batch_progress',value)
                    self.progress_text.set(f"批次{value['batch']}：{value['state']}，完成{counts['completed']}/{counts['planned']}，Warning {counts['with_warnings']}趟")
                    errors=value.get('admission_errors',[])
                    self.result_text.set(('准入阻塞：'+'；'.join(errors[:6])+('；其余见批次汇总' if len(errors)>6 else '')) if errors else value.get('reason','最近 Warning：'+value['latest_warning'] if value.get('latest_warning') else '现场限值与实际用时据实保存；补偿未发送'))
                    if value.get('review_zip'):self._targets([('发给AI的汇总包',value['review_zip'])])
                    elif value['state'] in ('failed','blocked','aborted','preflight_rejected'):self._targets([('批次汇总',value['summary_path'])])
                elif name=='finished':
                    self.log.insert('end','收到finished显示通知；等待任务实际返回。\n')
                elif name=='single_returned':
                    self.result,row,request=value;self._show_row(row)
                    if request.mode=='hardware' and not request.capture_only and row['outcome']=='completed' and row.get('zip'):self._remember_proof(row['zip'])
                elif name=='single_failure':self._show_row(value)
                elif name=='trial_started':
                    self.signals=value['signals'];self.progress_text.set(f"第{value['index']}/{value['total']}趟 {BAND_NAMES[value['band']]}：启动与预检")
                elif name=='trial_notice':
                    if value['name']=='phase':self.progress_text.set(f"第{value['index']}/{self.current_total}趟：{value['value']}")
                    self.log.insert('end',f"第{value['index']}趟 {value['name']}\n")
                elif name=='trial_returned':
                    row=value['row'];self.result=value['result'];self.signals=None;self._show_row(row)
                    if self.batch.kind=='verify' and row['outcome']=='completed' and row.get('zip'):self._remember_proof(row['zip'])
                elif name=='batch_wait':
                    self.progress_text.set(f"第{value['after_index']}/{self.current_total}趟已收尾；下一趟倒计时 {value['remaining_s']:.1f} 秒")
                elif name=='batch_summary':self._show_batch(value)
                elif name=='batch_storage_error':
                    report_fault('advanced_batch','批次汇总写入失败',value['error'],source=value['directory'],details={'result':value.get('last_run')})
                    if value.get('last_run'):self._show_row(value['last_run'])
                    else:self._targets([('本批目录',value['directory'])])
                    self.result_text.set('汇总写入失败，后续已停止派发；请发送已保存的单趟证据。'+value['error'])
                elif name=='tables_exported':
                    if self.closing:continue
                    if value.get('error'):
                        messagebox.showerror('数据汇总导出失败',value['error'],parent=self.root)
                    else:
                        messagebox.showinfo('数据汇总导出成功','总表已保存：\n'+value['path'],parent=self.root)
                        try:locate_in_explorer(value['path'])
                        except OSError as exc:messagebox.showwarning('总表已保存',f"无法打开资源管理器：{exc}\n{value['path']}",parent=self.root)
                elif name=='fatal':self.status.set('任务异常，检查已建结果目录：'+str(value));self.log.insert('end',str(value)+'\n')
                elif name=='worker_returned':
                    self._returned_pending=True
        except Empty:pass
        if self._returned_pending and self.worker is not None and not self.worker.is_alive():
            self.worker.join();self._returned_pending=False;self._set_busy(False)
            if self.operator_home:self.operator_home.refresh()
            if self.closing:
                if not self.operator_home or not self.operator_home.defer_camera_action(self._destroy_window):self._destroy_window()
                return
        if not self.busy:
            blocked=self.hardware_blocked()
            self.start_button.configure(state='disabled' if blocked else 'normal')
        if time.monotonic()-self._last_refresh>.5:
            self.refresh_field_status();self._last_refresh=time.monotonic()
        self.root.after(60,self._pump)
    def _remember_proof(self,path):
        if path not in self.proof_paths:self.proof_paths.append(path)
        self.proof_status.set('本窗口已完成的名义验真ZIP：'+str(len(self.proof_paths))+'个；开批仍需人工审阅确认。')
    def hardware_blocked(self):
        if self.modes[self.mode.get()][0]!='hardware':return False
        cfg=load_json(ROOT/self.config_relative);site=load_json(resolve(cfg['site_file']))
        reason=blocked_reason(site['robot']['ip'])
        if reason:self.status.set(reason+'；硬件试次已锁定，请完成旧会话收尾或现场处置。')
        return bool(reason)
    def export_batch_tables(self):
        if self.closing:return
        if self.export_worker is not None and self.export_worker.is_alive():
            self.status.set('数据汇总正在后台导出，请稍候。');return
        storage_root=self.operator_home.storage_root if self.operator_home else ROOT
        hardware=storage_root/'results/hardware'
        batches=[p for p in hardware.glob('*') if (p/'batch_summary.json').is_file()]
        latest=max(batches,key=lambda p:p.stat().st_mtime_ns,default=hardware)
        selected=filedialog.askdirectory(title='选择批次目录（默认最新批次）',initialdir=str(latest),parent=self.root)
        if not selected:return
        batch=Path(selected)
        output=storage_path(storage_root/'results/analysis'/(batch.name+'_tables_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')))
        self.status.set('正在后台导出数据汇总表。')
        def work():
            try:
                result=subprocess.run([sys.executable,'-B',str(ROOT/'tools/export_batch_tables.py'),str(batch),'-o',str(output)],
                    cwd=ROOT,capture_output=True,text=True,encoding='utf-8',errors='replace',
                    creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                if result.returncode:raise RuntimeError(result.stderr.strip() or result.stdout.strip() or f'导出脚本退出码 {result.returncode}')
                self.queue.put(('tables_exported',dict(path=str(output/'all_trials_metrics.csv'))))
            except Exception as exc:self.queue.put(('tables_exported',dict(error=str(exc) or type(exc).__name__)))
        self.export_worker=threading.Thread(target=work,name='H-offline-table-export',daemon=False);self.export_worker.start()
    def open_results(self):
        p=Path(self.result['directory']) if self.result else ROOT/'results'
        p.mkdir(parents=True,exist_ok=True);os.startfile(p)
    def open_zip(self):
        if self.result and self.result.get('zip') and Path(self.result['zip']).is_file():os.startfile(self.result['zip'])
        else:self.status.set('当前没有已校验的ZIP；请查看保留目录及错误。')
def launch():
    root=tk.Tk();App(root,runtime_plane='YZ',prewarm=False);root.mainloop()
