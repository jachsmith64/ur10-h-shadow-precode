from __future__ import annotations
from pathlib import Path
from queue import Queue,Empty
import os,threading,time,tkinter as tk
from tkinter import ttk,filedialog,messagebox
from .common import ROOT,load_json,resolve,save_json,finite
from .configuration import Request,Calibration,read_config
from .runner import Signals,run_trial
from .session_gate import blocked_reason,inspect_lock,recovery_status,manual_unlock

MODES={'离线演练（模拟图像/模拟RTDE）':('practice',False),'真实录像回放（无设备）':('replay',False),'硬件影子（只发名义X往返）':('hardware',False),'硬件静止标定采集（不运动）':('hardware',True)}
BANDS={'标准：整段0.1 m/s²':'standard','偏缓：整段0.05 m/s²':'gentle'}
class App:
    """C-style background task + main-thread pump; worker is non-daemon."""
    def __init__(self,root,*,task_entry=run_trial):
        self.root=root;self.task_entry=task_entry;self.queue=Queue();self.worker=None;self.signals=None;self.busy=False;self.closing=False;self.result=None
        root.title('H组 UR10 CB3｜影子模式 R4');root.geometry('980x820');root.protocol('WM_DELETE_WINDOW',self.on_close)
        self.mode=tk.StringVar(value=next(iter(MODES)));self.band=tk.StringVar(value=next(iter(BANDS)));self.status=tk.StringVar(value='就绪：打开界面不连接设备、不运动')
        self.calibration=tk.StringVar(value=str(ROOT/'configs/h_offline_calibration.json'));self.cal_status=tk.StringVar();self.output=tk.StringVar(value='')
        cfg=load_json(ROOT/'configs/h_config.json');self.max_age=tk.StringVar(value=str(cfg['max_frame_age_ms']));self.deadzone=tk.StringVar(value=str(cfg['deadzone_m_s']))
        motion_labels=[('stationary_tcp_linear_m_s','静止线速度 m/s'),('stationary_tcp_angular_rad_s','静止角速度 rad/s'),
                       ('stationary_joint_rad_s','静止关节速度 rad/s'),('pose_position_tolerance_m','位置容差 m'),
                       ('pose_rotation_tolerance_rad','姿态容差 rad'),('stop_feedback_max_host_age_ms','停止反馈龄 ms')]
        self.motion_values={k:tk.StringVar(value=str(cfg['motion_evidence'][k])) for k,_ in motion_labels}
        e=load_json(ROOT/'configs/h_replay_example.json');self.replay_example=e
        self.video=tk.StringVar(value=e['video']);self.sidecar=tk.StringVar(value=e['sidecar']);self.robot_log=tk.StringVar(value=e['robot_log'])
        panel=ttk.Frame(root,padding=12);panel.pack(fill='both',expand=True)
        ttk.Label(panel,text='硬件模式只发经C原保护检查的名义 X 往返；线性/SFC仅计算。H一期没有补偿发送实现。',foreground='#a52626',font=('Microsoft YaHei UI',11,'bold'),wraplength=930).pack(anchor='w',pady=(0,12))
        line=ttk.Frame(panel);line.pack(fill='x');ttk.Label(line,text='运行方式').pack(side='left')
        modes=ttk.Combobox(line,textvariable=self.mode,values=list(MODES),state='readonly',width=38);modes.pack(side='left',padx=8);modes.bind('<<ComboboxSelected>>',self.on_mode)
        ttk.Label(line,text='换向档').pack(side='left');ttk.Combobox(line,textvariable=self.band,values=list(BANDS),state='readonly',width=29).pack(side='left',padx=8)
        for label,var,kind in [('标定文件',self.calibration,'calibration'),('回放录像',self.video,'video'),('帧号/时间sidecar',self.sidecar,'sidecar'),('历史RTDE日志（可选）',self.robot_log,'robot_log')]:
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
        self.stop_button=ttk.Button(controls,text='停止并保存',command=self.on_stop,state='disabled');self.stop_button.pack(side='left',padx=5)
        ttk.Button(controls,text='打开结果目录',command=self.open_results).pack(side='left',padx=5);ttk.Button(controls,text='打开本趟ZIP',command=self.open_zip).pack(side='left',padx=5)
        ttk.Button(controls,text='打开集中指南',command=lambda:os.startfile(ROOT/'H_GROUP_GUIDE.md')).pack(side='right')
        self.recovery_button=ttk.Button(panel,text='核查并解除上次 H 会话锁',command=self.recover_session);self.recovery_button.pack(anchor='w')
        ttk.Label(panel,textvariable=self.status,wraplength=930).pack(anchor='w',pady=8)
        self.log=tk.Text(panel,height=13,wrap='word');self.log.pack(fill='both',expand=True)
        self.update_calibration();root.after(60,self._pump)
    def save_parameters(self):
        if self.busy:return
        try:
            age=float(self.max_age.get());dz=float(self.deadzone.get())
            if not finite(age) or not 0<age<10000 or not finite(dz) or dz<0:raise ValueError('帧龄须在0到10000ms内；死区非负')
            cfg=load_json(ROOT/'configs/h_config.json');cfg.update(max_frame_age_ms=age,deadzone_m_s=dz)
            for k,v in self.motion_values.items():cfg['motion_evidence'][k]=float(v.get())
            import tempfile
            with tempfile.TemporaryDirectory(prefix='H-config-') as folder:
                candidate=Path(folder)/'candidate.json';save_json(candidate,cfg);read_config(candidate)
            save_json(ROOT/'configs/h_config.json',cfg);self.status.set(f'已保存：帧龄{age:g}ms，速度死区{dz:g}m/s；下一趟冻结这些值。')
        except Exception as exc:self.status.set('参数未保存：'+str(exc))
    def update_calibration(self):
        try:
            c=Calibration(load_json(self.calibration.get()));text=f'标定：{c.id} / {c.data.get("kind")} / '+('有效' if c.valid else '未配置：'+c.reason)
        except Exception as exc:text='标定文件不可读：'+str(exc)
        self.cal_status.set(text)
    def on_mode(self,*_):
        mode,_=MODES[self.mode.get()];self.calibration.set(str(ROOT/'configs'/('h_xy_calibration.json' if mode=='hardware' else 'h_offline_calibration.json')));self.update_calibration()
    def browse(self,var,kind):
        if self.busy:return
        path=filedialog.askopenfilename(parent=self.root)
        if path:var.set(path)
        if kind=='calibration':self.update_calibration()
    def open_calibration(self):
        p=Path(self.calibration.get())
        if p.exists():os.startfile(p)
    def make_request(self):
        mode,capture_only=MODES[self.mode.get()];r=Request(mode=mode,band=BANDS[self.band.get()],calibration_path=self.calibration.get(),output_root=self.output.get(),capture_only=capture_only,replay_video=self.video.get(),replay_sidecar=self.sidecar.get(),replay_robot_log=self.robot_log.get())
        if r.replay_video==self.replay_example['video'] and r.replay_sidecar==self.replay_example['sidecar']:
            r.replay_start_index=self.replay_example['start_index'];r.replay_end_index=self.replay_example['end_index_exclusive']
        return r
    def start(self):
        if self.busy or self.closing:return
        if self.hardware_blocked():return
        self.update_calibration();request=self.make_request();self.busy=True;self.result=None
        self.start_button.configure(state='disabled');self.stop_button.configure(state='normal');self.status.set('后台执行中；可随时请求停止，收尾后才关闭窗口')
        self.signals=Signals(lambda name,value:self.queue.put((name,value)));self.worker=threading.Thread(target=self._run_task,args=(request,),name='H-UI-trial-finally-owner',daemon=False);self.worker.start()
    def _run_task(self,request):
        def confirm(prompt):
            done=threading.Event();answer=[];self.queue.put(('confirm',(prompt,done,answer)))
            while not done.wait(.05):
                if self.signals.stop.is_set():return False
            return bool(answer and answer[0])
        try:self.task_entry(request,signals=self.signals,confirm=confirm)
        except BaseException as exc:self.queue.put(('fatal',repr(exc)))
        finally:self.queue.put(('worker_returned',None))
    def on_stop(self):
        if self.busy and self.signals and not self.signals.stop.is_set():self.signals.manual_stop();self.status.set('已请求停止；名义运动将受控停止，后台正在保存证据')
    def recover_session(self):
        if self.busy:self.status.set('当前试次尚未结束，不能解除会话锁');return
        try:
            cfg=load_json(ROOT/'configs/h_config.json');site=load_json(resolve(cfg['site_file']));ip=site['robot']['ip']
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
        except Exception as exc:self.status.set('会话锁未解除：'+str(exc))
    def on_close(self):
        if self.busy:self.closing=True;self.on_stop();self.status.set('正在收尾和封包；完成后关闭窗口。')
        else:self._destroy_window()
    def _destroy_window(self):
        for token in self.root.tk.call('after','info'):
            try:self.root.after_cancel(token)
            except tk.TclError:pass
        self.root.destroy()
    def _pump(self):
        try:
            while True:
                name,value=self.queue.get_nowait()
                if name=='confirm':
                    prompt,done,answer=value
                    answer.append(False if self.closing else messagebox.askyesno('确认名义运动（无补偿）',prompt,parent=self.root));done.set()
                elif name=='phase':self.status.set('阶段：'+str(value));self.log.insert('end',str(value)+'\n');self.log.see('end')
                elif name=='finished':
                    self.result=value
                    self.status.set(f'{value["outcome"]}；ZIP：{value["zip"]}' if value.get('zip') else f'封包失败；证据目录：{value["directory"]}；{value.get("archive_error","")}')
                    if value.get('warnings'):self.status.set(self.status.get()+f'；质量告警{len(value["warnings"])}类，RAW保留')
                    cleanup=value.get('raw_cleanup',{})
                    if cleanup.get('remaining') or cleanup.get('errors'):self.log.insert('end',f'RAW保留：{len(cleanup.get("remaining",[]))}；清理错误：{cleanup.get("errors",[])}\n')
                elif name=='fatal':self.status.set('任务异常，检查已建结果目录：'+str(value));self.log.insert('end',str(value)+'\n')
                elif name=='worker_returned':
                    self.busy=False;self.start_button.configure(state='normal');self.stop_button.configure(state='disabled')
                    if self.closing:self._destroy_window();return
        except Empty:pass
        if not self.busy:
            blocked=self.hardware_blocked()
            self.start_button.configure(state='disabled' if blocked else 'normal')
        self.root.after(60,self._pump)
    def hardware_blocked(self):
        if MODES[self.mode.get()][0]!='hardware':return False
        cfg=load_json(ROOT/'configs/h_config.json');site=load_json(resolve(cfg['site_file']))
        reason=blocked_reason(site['robot']['ip'])
        if reason:self.status.set(reason+'；硬件试次已锁定，请完成旧会话收尾或现场处置。')
        return bool(reason)
    def open_results(self):
        p=Path(self.result['directory']) if self.result else ROOT/'results'
        p.mkdir(parents=True,exist_ok=True);os.startfile(p)
    def open_zip(self):
        if self.result and self.result.get('zip') and Path(self.result['zip']).is_file():os.startfile(self.result['zip'])
        else:self.status.set('当前没有已校验的ZIP；请查看保留目录及错误。')
def launch():
    root=tk.Tk();App(root);root.mainloop()
