"""Operator-facing automatic calibration and whole-batch workflow."""
from pathlib import Path
from datetime import datetime,timezone
from functools import partial
import copy,json,math,sys,threading,time,uuid
import tkinter as tk
from tkinter import messagebox,simpledialog,ttk
from PIL import Image,ImageTk
from .common import ROOT,load_json,resolve,save_json
from .configuration import Calibration,read_config,require_yz_binding
from .field_profiles import FieldProfiles,FACT_LABELS,inspect_receive_facts
from .automatic_calibration import AutomaticCalibration
from .characteristic_batch import CharacteristicRunner
from .batch import field_context,locate_in_explorer
from .fault_diagnostics import FAULT_PATH,exception_trace,report_fault
from .queue_plan import make_plan
from .session_gate import blocked_reason
from .preview import PreviewController,render_preview
from sj_pretest.workspace_guard import TCPWorkspaceGuard

class OperatorHome:
    def __init__(self,app,panel,*,storage_root=ROOT,config_path=None,guard_directory=None,
                 calibration_factory=AutomaticCalibration,batch_factory=CharacteristicRunner,facts_reader=inspect_receive_facts):
        self.app=app;self.storage_root=Path(storage_root);self.config_path=config_path or app.config_relative
        self.cfg=read_config(self.config_path);self.site=load_json(resolve(self.cfg['site_file']));require_yz_binding(self.cfg,self.site)
        self.guard_directory=Path(guard_directory) if guard_directory else ROOT/'configs'
        self.profiles=FieldProfiles(self.storage_root,self.site);self.calibration_factory=calibration_factory;self.batch_factory=batch_factory;self.facts_reader=facts_reader
        self.batch='A';self.clearance_confirmed=False;self.A_complete=False;self.B_complete=False;self.awaiting_weight=False;self.epoch=None;self.clicks=[];self.scale=tk.DoubleVar(value=1.)
        self.heading=tk.StringVar(value='H 组现场实验');self.detail=tk.StringVar();self.message=tk.StringVar(value='请选择当前需要完成的一步。')
        self.failure = None
        body=ttk.Frame(panel,padding=8);body.pack(fill='both',expand=True)
        self.frame=ttk.Frame(body,padding=8);self.frame.pack(side='left',fill='both',expand=True)
        preview_width=max(260,min(640,app.root.winfo_screenwidth()-520))
        self.preview=PreviewController(render=partial(render_preview,size=(preview_width,480)))
        self._preview_handoff=False;self._after_preview=None;self._displayed=None;self._preview_photo=None
        viewer=ttk.Frame(body,padding=8);viewer.pack(side='right',anchor='n')
        self.preview_button=ttk.Button(viewer,text='开启只读相机预览',command=self.toggle_preview);self.preview_button.pack(anchor='w')
        self.preview_canvas=tk.Canvas(viewer,width=preview_width,height=480,bg='#171717',highlightthickness=0)
        self.preview_canvas.pack(pady=6)
        self.preview_image=self.preview_canvas.create_image(preview_width//2,240)
        self.preview_status=ttk.Label(viewer,text='空闲时可开启预览。标定与批次复用实验相机。',wraplength=preview_width)
        self.preview_status.pack(anchor='w')
        ttk.Label(self.frame,textvariable=self.heading,font=('Microsoft YaHei UI',22,'bold')).pack(anchor='w',pady=(6,15))
        ttk.Label(self.frame,text='水平相机 · 竖直棋盘 · 基座 Y/Z 平面',font=('Microsoft YaHei UI',13)).pack(anchor='w',pady=8)
        ttk.Label(self.frame,textvariable=self.detail,font=('Microsoft YaHei UI',12),wraplength=350).pack(anchor='w',pady=18)
        ttk.Style(app.root).configure('Home.Primary.TButton',font=('Microsoft YaHei UI',17,'bold'),padding=(18,20))
        self.action=ttk.Button(self.frame,style='Home.Primary.TButton');self.action.pack(fill='x',pady=14)
        batches=ttk.Frame(self.frame);batches.pack(fill='x')
        ttk.Button(batches,text='批次 A（空载 44 趟）',command=lambda:self.switch_batch('A')).pack(side='left')
        ttk.Button(batches,text='批次 B（带载摸底 7 趟）',command=lambda:self.switch_batch('B')).pack(side='left',padx=6)
        ttk.Button(self.frame,text='导出数据汇总表',command=app.export_batch_tables).pack(fill='x',pady=6)
        self.recalibrate_button=ttk.Button(self.frame,text='重新进行九点标定',command=app.restart_auto_calibration)
        self.recalibrate_button.pack(fill='x',pady=(0,6))
        self.message_label = ttk.Label(self.frame,textvariable=self.message,font=('Microsoft YaHei UI',14),wraplength=350)
        self.message_label.pack(anchor='w',pady=20)
        self.progress=ttk.Progressbar(self.frame,mode='determinate',maximum=9);self.progress.pack(fill='x',pady=12)
        line=ttk.Frame(self.frame);line.pack(side='bottom',fill='x',pady=8)
        ttk.Button(line,text='摆位已变',command=self.change_placement).pack(side='left')
        ttk.Button(line,text='工具／安装已变',command=self.change_tool).pack(side='left',padx=8)
        ttk.Button(line,text='高级设置与手动标定',command=lambda:app.notebook.select(1)).pack(side='right')
        ttk.Button(self.frame,text='定位最新故障文件',command=self.locate_fault).pack(side='bottom',anchor='w')
        self.pending_placement=False;self.pending_tool=False;self.facts_cancel=threading.Event();self.facts_reading=False;self.refresh()
        self.app.root.after(200,self.update_preview)
    def preview_settings(self,selected=None):
        try:
            return load_json(selected or self.selected())['image_settings']
        except (OSError,TypeError,KeyError,ValueError):
            return {}

    def toggle_preview(self):
        if self.app.busy or self.app.closing:return
        if self.preview.idle_running:
            self.preview.stop_idle()
        else:
            self.preview.start_idle(self.site,self.preview_settings())

    def update_preview(self):
        preview=self.preview
        self.preview_button.configure(state='disabled' if self.app.busy or self.app.closing else 'normal',
            text='关闭只读相机预览' if preview.idle_running else '开启只读相机预览')
        rendered=preview.rendered
        if rendered is not None and rendered[0] is preview.display_feed:
            if rendered is not self._displayed:
                self._preview_photo=ImageTk.PhotoImage(Image.fromarray(rendered[1]),master=self.app.root)
                self.preview_canvas.itemconfigure(self.preview_image,image=self._preview_photo)
                self._displayed=rendered
            text=preview.display_error or rendered[2]
            if preview.review_feed is rendered[0]:text='取流已结束，保留末帧和预检参考。'+text
        else:
            self.preview_canvas.itemconfigure(self.preview_image,image='')
            self._preview_photo=self._displayed=None
            text=(preview.idle_error or preview.display_error or
                  ('正在释放预览相机，请等待' if self._preview_handoff else
                   '正在等待取流' if preview.feed is not None else '预览已关闭，可手动开启'))
        self.preview_status.configure(text=text)
        self.app.root.after(200,self.update_preview)

    def defer_camera_action(self,callback):
        if not self.preview.idle_running and not self._preview_handoff:
            return False
        self._after_preview=callback
        self.preview.stop_idle()
        if not self._preview_handoff:
            self._preview_handoff=True
            self.app._set_busy(True)
            self.app.root.after(50,self._wait_camera_handoff)
        return True

    def _wait_camera_handoff(self):
        if self.preview.idle_running:
            self.app.root.after(50,self._wait_camera_handoff)
            return
        self._preview_handoff=False
        callback,self._after_preview=self._after_preview,None
        self.app._set_busy(False)
        if callback is None:
            self.refresh()
            return
        try:callback()
        except Exception as exc:
            self.preview.finish_main()
            self.show_failure('相机交接后未启动',str(exc) or type(exc).__name__,entry='camera_handoff',trace=exception_trace(exc))
            self.refresh()

    def cancel_camera_handoff(self):
        if not self._preview_handoff:return False
        self._after_preview=None
        self.message.set('已取消启动，等待空闲相机释放。')
        return True

    def close_preview(self):
        self.preview.close()
        self.preview_canvas.itemconfigure(self.preview_image,image='')
        self._preview_photo=self._displayed=None
    def log_click(self,kind,accepted,**kw):
        row=dict(kind=kind,accepted=accepted,host_ns=time.perf_counter_ns());row.update(kw);self.clicks.append(row)
        save_json(self.storage_root/'results/operator_clicks.json',self.clicks)
    def set_action(self,text,callback):
        epoch=self.epoch=uuid.uuid4().hex
        self.action.configure(text=text,state='normal',command=lambda:self.invoke(epoch,callback))
    def invoke(self,epoch,callback):
        if self.app.closing or epoch!=self.epoch:
            self.log_click('stale_UI_click',False);return False
        self.last_click_ns=time.perf_counter_ns();self.epoch=None;self.action.configure(state='disabled')
        self.failure = None
        self.message_label.configure(foreground='')
        self.message.set('正在处理本次操作。')
        try:
            self.log_click('home_click',True,host_ns=self.last_click_ns,label=self.action.cget('text'))
            callback()
        except Exception as exc:
            self.show_failure('首页操作失败', str(exc) or type(exc).__name__,entry=self.action.cget('text'),trace=exception_trace(exc))
            self.refresh()
        return True
    def locate_fault(self):
        if not FAULT_PATH.is_file():
            self.message.set('还没有保存故障诊断文件。')
            return
        try:
            locate_in_explorer(FAULT_PATH)
        except OSError as exc:
            self.message.set(f'无法定位故障文件：{exc}\n{FAULT_PATH}')

    def show_failure(self, title, reason, *, entry='operator_home', source=None, trace=None, details=None, recorded=False):
        if not recorded:
            report_fault(entry,title,reason,source=source,trace=trace,details=details)
        self.failure = f'{title}：{reason}'
        self.message.set(self.failure)
        self.message_label.configure(foreground='#a52626')
        line = ' '.join(self.failure.splitlines())
        print(f'[H组现场实验] {line}', file=sys.stderr, flush=True)
        if not self.app.closing:
            messagebox.showerror(title, reason, parent=self.app.root)

    def required_limits(self, batch):
        plan = make_plan(batch, plane='YZ', scale=self.scale.get())
        return (max(row.limits.command_mm_s for row in plan.trials),
                max(row.limits.acceleration_m_s2 for row in plan.trials))
    def selected(self):
        try:
            pointer=load_json(self.storage_root/'calibrations/selected.json');path=Path(pointer['path'])
            if not path.is_absolute():path=self.storage_root/path
            cal=Calibration(load_json(path));cal.require_field('YZ')
            if cal.data['placement_id']!=self.profiles.placement or cal.data['camera_serial']!='DA8770877':return None
            return path
        except (OSError,KeyError,ValueError):return None
    def guard_ready(self):
        try:
            guard=TCPWorkspaceGuard(self.guard_directory,robot_ip=self.site['robot']['ip'],radius_m=.1)
            return not guard.latched
        except (OSError,ValueError,RuntimeError):return False
    def refresh(self):
        if self.app.busy:return
        if self.pending_tool:self.profiles.invalidate_physical();self.pending_tool=False;self.A_complete=False;self.batch='A'
        if self.pending_placement:self.profiles.change_placement();self.pending_placement=False;self.batch='A';self.A_complete=False
        reason=blocked_reason(self.site['robot']['ip'])
        if reason:
            self.heading.set('先核查上次会话');self.detail.set('上次连接尚待现场处置；本次不会自动启动。');self.set_action('核查并解除上次 H 会话锁',self.app.recover_session);return
        if not self.guard_ready():
            self.heading.set('先登记固定护栏中心');self.detail.set('使用当前停稳位置登记100mm固定球心；这里只读核对，保留原有两次确认。')
            self.set_action('使用当前位置设 100 mm 护栏中心',self.app.start_guard_registration);return
        registration=self.profiles.load(self.batch)
        if self.batch=='A' and not self.clearance_confirmed:registration.update(field_verified=False,clearance_verified=False)
        if self.B_complete:
            self.heading.set('本轮 A/B 已完成');self.detail.set('本次授权已结束。下一轮请先卸配重并核实空载条件，再重新取得 A 的起点。')
            self.set_action('确认空载并准备新一轮 A（不运动）',lambda:self.open_facts('A',force_weight=True));return
        if self.A_complete and not self.awaiting_weight:
            self.heading.set('空载 A 已完成');self.detail.set('请先装好已登记的配重，核实实际总质量、重心和净空。')
            self.set_action('确认配重并准备 B',lambda:self.open_facts('B',force_weight=True));return
        speed, acceleration = self.required_limits(self.batch)
        missing=self.profiles.missing(registration,self.batch,speed=speed,acceleration=acceleration)
        if missing:
            self.heading.set('确认本次现场条件');self.detail.set('A批只确认一次净空；B批只填写所挂配重重量。柜端TCP、负载与重心在建连后自动记录。')
            if not self.failure:
                self.message.set('请处理：'+('、'.join(FACT_LABELS.get(k,{'clearance_verified':'摆位与净空','physical_tool_verified':'实物/TCP/负载核实','camera_roi_offset_px':'相机ROI偏移'}.get(k,k)) for k in missing)))
            self.set_action('确认净空' if self.batch=='A' else '填写配重重量（kg）',lambda:self.open_facts(self.batch));return
        selected=self.selected()
        if selected is None:
            self.heading.set('新摆位 · 自动九点标定');self.detail.set('Y、Z各0～13mm，最远18.38mm；锁定X和姿态。\n5mm/s，0.10m/s²，r=0；蛇形九点，完成后原路返回并停稳。')
            if not self.failure:
                self.message.set('点击即授权本次标定与局部辨向探测；结束后停在结果页，不自动开始实验。')
            self.progress.configure(maximum=9,value=0);self.set_action('开始自动九点标定（机械臂将移动）',lambda:self.start_calibration(registration));return
        self.app.field_calibration.set(str(selected))
        count = len(make_plan(self.batch, plane='YZ', scale=self.scale.get()).trials)
        self.heading.set('已就绪 · '+('空载 A' if self.batch=='A' else '带载 B'))
        self.detail.set(f'点击后连续执行 {count} 趟。发现真故障、越界或收到受控停止时，取消余下趟次。')
        if not self.failure and not self.message.get().startswith('标定完成'):
            self.message.set('核对现场后开始整批。')
        self.set_action(f'开始批次 {self.batch}（{count} 趟）', lambda:self.start_batch(registration,selected))
    def start_calibration(self,registration):
        if self.app.busy or self.app.closing:return
        if self.defer_camera_action(lambda:self.start_calibration(registration)):return
        preview=self.preview.start_main()
        try:
            runner=self.calibration_factory(self.cfg,self.site,registration,storage_root=self.storage_root,notify=lambda n,v:self.app.queue.put((n,v)),clicked_ns=getattr(self,'last_click_ns',None) or time.perf_counter_ns(),preview=preview)
        except Exception:
            self.preview.finish_main();raise
        self.app.batch=runner;self.app.signals=runner.signals;self.app.characteristic=None;self.app._set_busy(True)
        self.heading.set('自动九点标定进行中');self.message.set('正在取得新鲜停稳起点');self.action.configure(state='disabled')
        def run():
            try:self.app.queue.put(('auto_cal_done',runner.run()))
            except Exception as exc:
                value=dict(getattr(runner,'result',{}),state='failed')
                reason=str(exc) or type(exc).__name__
                value['reason']=f'{value["reason"]}。保存或退出异常：{reason}' if value.get('reason') else reason
                runner.failure_reported=report_fault('auto_calibration','自动九点标定未完成',value['reason'],
                    exc=exc,source=runner.root,details={'result':value})
                self.app.queue.put(('auto_cal_done',value))
            finally:self.app.queue.put(('worker_returned',None))
        self.app.worker=threading.Thread(target=run,name='H-auto-nine-owner',daemon=False);self.app.worker.start()
    def start_batch(self,registration,selected):
        if self.app.busy or self.app.closing:return
        if self.defer_camera_action(lambda:self.start_batch(registration,selected)):return
        scale = self.scale.get()
        count = len(make_plan(self.batch, plane='YZ', scale=scale).trials)
        if (self.batch=='A' and not self.clearance_confirmed) or (self.batch=='B' and not self.awaiting_weight):
            if not self.facts_dialog(self.batch,registration,{}):return
            registration=self.profiles.load(self.batch)
        clicked=getattr(self,'last_click_ns',None) or time.perf_counter_ns();context=field_context(self.config_path,str(selected),str(self.storage_root/'results/hardware'),motion=True,required_plane='YZ')
        preview=self.preview.start_main(context.calibration.get('image_settings'))
        try:
            runner=self.batch_factory(context,self.batch,registration,grouped=False,scale=scale,clicked_ns=clicked,notify=lambda n,v:self.app.queue.put((n,v)),preview=preview)
        except Exception:
            self.preview.finish_main();raise
        self.app.characteristic=self.app.batch=runner;self.app.signals=None;self.app._set_busy(True)
        self.heading.set(f'正在准备批次 {self.batch}');self.message.set('读取本批新起点并核对当前视野');self.action.configure(state='disabled')
        self.progress.configure(maximum=count,value=0)
        def run():
            try:
                runner.prepare()
                if runner.summary['state']=='blocked':raise RuntimeError('；'.join(runner.summary['admission_errors']))
                runner.approve();runner.run(allow_preflight_retry=False)
            except BaseException as exc:
                runner.cancel();runner.summary.update(state='failed',reason=str(exc) or type(exc).__name__)
                try:runner.close_session()
                except Exception as closing:runner.summary['cleanup_error']=repr(closing)
                try:runner.finish_batch();runner.save()
                finally:runner.report_failure(exception_trace(exc))
            finally:self.app.queue.put(('home_batch_done',runner.summary));self.app.queue.put(('worker_returned',None))
        self.app.worker=threading.Thread(target=run,name='H-whole-batch-owner',daemon=False);self.app.worker.start()
    def handle(self,name,value):
        if name=='auto_cal_progress':
            point=value.get('point');self.message.set(value['text']+(' · '+point if point else ''))
            if 'completed_points' in value:self.progress.configure(value=value['completed_points'])
        elif name=='auto_cal_done':
            self.preview.finish_main(retain_prediction=value['state']!='completed')
            if value['state']=='completed':
                self.app.select_field_calibration(value['calibration_path']);self.message.set('标定完成、已自动选用并停稳，可另行启动整批。');self.progress.configure(value=9)
            else:
                self.app.log.insert('end',str(value)+'\n')
                runner=self.app.batch
                self.show_failure('自动九点标定未完成',value.get('reason') or '未取得有效标定结果',
                    entry='auto_calibration',source=getattr(runner,'root',None),details={'result':value},
                    recorded=getattr(runner,'failure_reported',False))
        elif name=='phase' and self.app.characteristic:
            if not self.failure:
                self.message.set(str(value))
        elif name=='home_batch_progress':
            self.progress.configure(value=value['counts']['completed'])
        elif name=='home_batch_done':
            self.preview.finish_main(retain_prediction=value['state']!='completed')
            if value['state']=='completed':
                if self.batch=='A':self.A_complete=True;self.batch='B';self.awaiting_weight=False;self.message.set('空载 A 已完成并保存，等待现场装配重。')
                else:self.B_complete=True;self.message.set('带载 B 已完成并保存；本次授权结束。')
            else:
                self.app.log.insert('end',str(value)+'\n')
                reason = value.get('reason') or '；'.join(value.get('admission_errors', [])) or value.get('archive_error') or '未取得整批完成回执'
                if value.get('cleanup_error'):
                    reason += '。设备收尾：' + value['cleanup_error']
                runner=self.app.characteristic
                self.show_failure('整批实验未完成',reason,entry='batch_'+self.batch,
                    source=getattr(runner,'root',None),details={'result':value},recorded=getattr(runner,'failure_reported',False))
        elif name=='facts_ready':
            self.facts_reading=False
            readbacks = value.get('readbacks', {})
            if readbacks.get('error'):
                self.show_failure('读取现场事实失败',readbacks['error'],entry='field_facts',
                    trace=readbacks.get('traceback'),details=readbacks.get('diagnostics'),recorded=readbacks.get('recorded',False))
            if not self.facts_cancel.is_set() and not self.app.closing:
                self.facts_dialog(value['batch'],value['registration'],readbacks,value.get('force_weight',False))
    def change_placement(self):
        self.clearance_confirmed=False
        if self.app.busy:
            self.pending_placement=True;self.app.on_stop();self.message.set('先结束当前授权，再新建摆位；不自动回原点。')
        else:self.profiles.change_placement();self.A_complete=False;self.batch='A';self.refresh()
    def change_tool(self):
        self.clearance_confirmed=False
        if self.app.busy:self.pending_tool=True;self.app.on_stop();self.message.set('先结束本次授权，再核对已变化的工具/安装。')
        else:self.profiles.invalidate_physical();self.A_complete=False;self.batch='A';self.refresh()
    def restart_calibration(self):
        pointer=self.storage_root/'calibrations/selected.json'
        if pointer.is_file():
            pointer.replace(pointer.with_name('selected_before_recalibration_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'))
        self.app.field_calibration.set('');self.app.proof_paths=[]
        self.app.proof_status.set('当前标定已失效，请重新进行九点标定。')
        self.A_complete=False;self.B_complete=False;self.failure=None
        self.message_label.configure(foreground='')
        self.refresh()
    def switch_batch(self,batch):
        if self.app.busy or self.app.closing:return
        self.batch=batch;self.A_complete=False;self.B_complete=False;self.awaiting_weight=False
        self.failure=None;self.message_label.configure(foreground='')
        self.message.set(f'已切换到批次 {batch}，请核对本次现场条件。')
        self.refresh()
    def open_facts(self,batch,force_weight=False):
        if self.app.busy:return
        self.facts_dialog(batch,self.profiles.load(batch),{},force_weight)
    def facts_dialog(self,batch,registration,readbacks,force_weight=False):
        row=copy.deepcopy(registration)
        if batch=='A' or row.get('clearance_verified') is not True:
            if not messagebox.askyesno('净空确认','确认棋盘、工具及配重在本轮运动与制动范围内有足够净空？',parent=self.app.root):self.refresh();return False
            row.update(field_verified=True,clearance_verified=True,clearance_source='本轮A批准备前由现场人员确认运动与制动净空')
        if batch=='B':
            weight=simpledialog.askfloat('配重重量','请输入当前所挂配重重量（kg）',parent=self.app.root,minvalue=0.)
            if weight is None:self.refresh();return False
            if not math.isfinite(weight) or weight<=0:raise ValueError('配重重量须为有限正数（kg）')
            row['added_mass_kg']=weight
        self.profiles.save(row,batch);self.batch=batch
        if batch=='B':self.awaiting_weight=True
        else:
            self.clearance_confirmed=True
            if force_weight:self.B_complete=False;self.A_complete=False;self.awaiting_weight=False
        self.refresh()
        return True
