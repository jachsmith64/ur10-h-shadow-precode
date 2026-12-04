"""Operator positioning + camera-only sampling; no robot connection or sender."""
from __future__ import annotations
import copy
from datetime import datetime
from pathlib import Path
from queue import Queue,Empty
import threading
import uuid
import json
import cv2
import tkinter as tk
from tkinter import ttk,filedialog,messagebox
from .common import ROOT,load_json,resolve,save_json,clean
from .plane_calibration import grid_points,analyze_points,save_calibration,MARKER,COORDINATES
from .calibration_capture import sample_camera,sample_images
from .session_gate import blocked_reason
from .fault_diagnostics import report_fault

ROLES={'九点拟合':'fit','独立内部复测':'holdout','停稳X向复测':'x_retest','返回中心重复':'center_repeat'}

def display(value):
    if value is None:return ''
    if isinstance(value,(tuple,list)):return ', '.join('未测' if v is None else f'{v:.8g}' for v in value)
    return str(value)


class CalibrationWizard:
    def report_failure(self,title,exc):
        reason=str(exc) or type(exc).__name__
        report_fault('manual_calibration',title,reason,exc=exc,source=getattr(self,'directory',None))
        self.status.set(f'{title}：{reason}')

    def __init__(self,app,*,onboarding=False,camera_sampler=sample_camera,image_sampler=sample_images,plane='XY'):
        self.plane=plane;self.roles={k.replace('X向','Y向') if plane=='YZ' else k:v for k,v in ROLES.items()}
        self.app=app;self.camera_sampler=camera_sampler;self.image_sampler=image_sampler
        self.window=tk.Toplevel(app.root);self.window.title('H R4.2｜首次九点标定（人员移位，相机自动采样）');self.window.geometry('1080x880')
        self.window.transient(app.root)
        self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.queue=Queue();self.stop=threading.Event();self.worker=None;self.closing=False;self.report=None
        self.directory=ROOT/'calibrations'/('session_'+uuid.uuid4().hex)
        self.session=dict(metadata={},samples=[],history=[],acquisition_method='operator controlled positioning; camera-only automatic sampling')
        cfg=load_json(ROOT/'configs'/('h_yz_config.json' if plane=='YZ' else 'h_config.json'));self.site=load_json(resolve(cfg['site_file']))
        self.status=tk.StringVar(value='登记现场后生成点位预览。向导没有机器人连接；人员负责通过现场已有受控方式移位和确认停稳。')
        outer=ttk.Frame(self.window,padding=10);outer.pack(fill='both',expand=True)
        ttk.Label(outer,text='标定不自动运动：人员控制定位 → 停稳 → 自动取图 → 相机释放 → 再移位',foreground='#a52626',font=('Microsoft YaHei UI',12,'bold'),wraplength=1020).pack(anchor='w',pady=6)
        if onboarding:
            line=ttk.Frame(outer);line.pack(fill='x')
            ttk.Label(line,text='首趟验真需要现场标定：可开始下面的九点流程，或选择同摆位旧标定。').pack(side='left')
            ttk.Button(line,text='选已有现场标定',command=self.choose_existing).pack(side='right')
        self.pages=ttk.Notebook(outer);self.pages.pack(fill='both',expand=True)
        frames=[ttk.Frame(self.pages,padding=12) for _ in range(4)]
        for f,title in zip(frames,['1 登记现场','2 采集九点','3 看误差','4 保存并使用']):self.pages.add(f,text=title)
        self.vars={}
        fields=[('camera_serial','相机序列号（首次可由实际采样读回）',self.site['camera']['serial']),
                ('placement_id','摆位 ID',''),('date','日期',datetime.now().date().isoformat()),
                ('tool_pose','工具姿态/Z（注明来源与单位）',''),('lens','镜头/焦距/安装说明',''),
                ('resolution','采图宽,高（自动采样时记实际值）',f"{self.site['camera']['sensor_width']},{self.site['camera']['sensor_height']}"),
                ('roi','识别 ROI x,y,w,h（空=整幅，坐标保持整幅原点）',''),
                ('x_start',('Y' if plane=='YZ' else 'X')+' 起端 mm','0'),('x_end',('Y' if plane=='YZ' else 'X')+' 末端 mm','13'),('y_center',('Z' if plane=='YZ' else 'Y')+' 中心线 mm','6.5' if plane=='YZ' else '0'),('y_half_span',('Z' if plane=='YZ' else 'Y')+' 半跨度 mm','6.5' if plane=='YZ' else '1')]
        self.registration_widgets=[]
        for key,label,default in fields:
            line=ttk.Frame(frames[0]);line.pack(fill='x',pady=4)
            ttk.Label(line,text=label,width=49).pack(side='left');v=tk.StringVar(value=default);self.vars[key]=v
            entry=ttk.Entry(line,textvariable=v);entry.pack(fill='x',expand=True,side='left');self.registration_widgets.append(entry)
        ttk.Label(frames[0],text='九点是同一棋盘标志随末端到达的3×3位置。X尽量覆盖13mm起端/中部/末端；Y取中心线及两侧。实际跨度由人员依据原护栏、空间和视野确定；相机固定，Z和姿态尽量一致。预览不是运动指令。',wraplength=980).pack(anchor='w',pady=10)
        ttk.Button(frames[0],text='登记并预览九点（不运动）',command=self.register).pack(anchor='w')
        ttk.Button(frames[0],text='继续已有标定会话…',command=self.load_session).pack(anchor='w',pady=6)
        ttk.Button(frames[0],text='新建会话（保留原点对）',command=self.new_session).pack(anchor='w',pady=4)
        canvas_line=ttk.Frame(frames[1]);canvas_line.pack(fill='x')
        self.preview=tk.Canvas(canvas_line,width=430,height=200,bg='white');self.preview.pack(side='left')
        ttk.Label(canvas_line,text='控制权：现场人员/原受控定位系统。\n向导不持有活动机器人会话。\n仅在按“已停稳，采样”后打开相机；\n采样返回并释放相机后才能转下一个点。\n本版不提供自动XY发送入口。',wraplength=560).pack(side='left',padx=18)
        self.table=ttk.Treeview(frames[1],columns=('command','known','actual','pixel','frames','spread'),show='tree headings',height=9)
        self.table.heading('#0',text='点位/角色');self.table.column('#0',width=95)
        for key,label,width in [('command','指令XY mm',130),('known','标定已知XY mm',140),('actual','可读XY mm',130),('pixel','绝对像素u,v',170),('frames','有效帧',65),('spread','散布σ px',130)]:
            self.table.heading(key,text=label);self.table.column(key,width=width)
        self.table.pack(fill='x',pady=8);self.table.bind('<<TreeviewSelect>>',self.select_row)
        line=ttk.Frame(frames[1]);line.pack(fill='x')
        self.point=tk.StringVar();self.point_combo=ttk.Combobox(line,textvariable=self.point,state='readonly',width=10);self.point_combo.pack(side='left')
        self.point_combo.bind('<<ComboboxSelected>>',self.select_point)
        self.role=tk.StringVar(value='九点拟合');ttk.Combobox(line,textvariable=self.role,values=list(self.roles),state='readonly',width=16).pack(side='left',padx=8)
        self.known=tk.StringVar();self.actual=tk.StringVar();self.source=tk.StringVar(value='名义指令');self.source_note=tk.StringVar()
        for label,var in [('标定用已知XY mm（逗号）',self.known),('实际可读XY mm（可空）',self.actual),('参考来源/量具依据说明',self.source_note)]:
            line=ttk.Frame(frames[1]);line.pack(fill='x',pady=3);ttk.Label(line,text=label,width=33).pack(side='left');ttk.Entry(line,textvariable=var).pack(side='left',fill='x',expand=True)
        line=ttk.Frame(frames[1]);line.pack(fill='x',pady=3)
        ttk.Label(line,text='已知位置来源').pack(side='left');ttk.Combobox(line,textvariable=self.source,values=['名义指令','RTDE读数','独立基准','其他已知位置'],state='readonly',width=18).pack(side='left',padx=8)
        self.stationary=tk.BooleanVar(value=False);ttk.Checkbutton(line,text='我已确认本点停稳；Z/姿态及相机摆位保持一致',variable=self.stationary).pack(side='left')
        line=ttk.Frame(frames[1]);line.pack(fill='x',pady=8)
        self.capture_button=ttk.Button(line,text='已停稳，采样本点（仅相机）',command=self.capture);self.capture_button.pack(side='left')
        self.images_button=ttk.Button(line,text='用已有图像采样本点…',command=self.capture_images);self.images_button.pack(side='left',padx=8)
        self.stop_button=ttk.Button(line,text='停止采样',command=self.cancel_sampling);self.stop_button.pack(side='left')
        ttk.Label(frames[1],text='fit参与拟合；holdout为未参与拟合的内部复测；x_retest为已停稳且参考Y不变的X方向复测；center_repeat为返回同一已知中心的重复采样。额外复测保留全部点对，不用运动中的真实Y抖动校零。',wraplength=990).pack(anchor='w')
        ttk.Button(frames[2],text='使用全部已登记点拟合 G 与透视模型并查看误差',command=self.fit).pack(anchor='w')
        report_box=ttk.Frame(frames[2]);report_box.pack(fill='both',expand=True,pady=8)
        self.report_text=tk.Text(report_box,wrap='word',height=29,font=('Microsoft YaHei UI',10));self.report_text.pack(side='left',fill='both',expand=True)
        report_scroll=ttk.Scrollbar(report_box,orient='vertical',command=self.report_text.yview);report_scroll.pack(side='right',fill='y');self.report_text.configure(yscrollcommand=report_scroll.set)
        self.model=tk.StringVar(value='G')
        ttk.Label(frames[3],text='精度供参考，可继续。可选择任一可计算模型；误差、条件数和缺少独立复测都不是精度合格线。\n不能计算的模型保留原始样本，补点或切换可计算模型。平面模型不保证消除出平面运动、姿态变化或镜头畸变。',wraplength=980).pack(anchor='w',pady=15)
        for name,label in [('G','二维 G（简单兼容基线）'),('perspective','平面透视（绝对像素分别归一化后求差）')]:ttk.Radiobutton(frames[3],text=label,variable=self.model,value=name).pack(anchor='w',pady=8)
        ttk.Button(frames[3],text='保存新版本并使用（精度供参考，可继续）',command=self.save).pack(anchor='w',pady=16)
        ttk.Label(frames[3],text='每次保存生成唯一ID与新文件，保留旧标定、点对、登记和模型选择历史。保存后回到待验真，由人另行开始名义往返。',wraplength=980).pack(anchor='w')
        ttk.Label(outer,textvariable=self.status,wraplength=1020,foreground='#a52626').pack(anchor='w',pady=8)
        self._pump_token=self.window.after(60,self.pump)
        if plane=='YZ':
            self.window.title('YZ九点标定｜相机DA8770877｜锁X景深与姿态')
            def relabel(widget):
                for child in widget.winfo_children():
                    try:
                        text=child.cget('text')
                        if isinstance(text,str) and text:child.configure(text=text.replace('XY','YZ').replace('已停稳且参考Y不变的X方向','已停稳且参考Z不变的Y方向').replace('Z/姿态','X/姿态').replace('X尽量覆盖','Y尽量覆盖').replace('；Y取中心线及两侧','；Z取非负中心线及两侧').replace('Z和姿态尽量一致','X和姿态尽量一致').replace('停稳X向复测','停稳Y向复测').replace('真实Y抖动','真实Z抖动'))
                    except tk.TclError:pass
                    relabel(child)
            relabel(self.window);del relabel
            for key,label in [('command','指令YZ mm'),('known','已知YZ mm'),('actual','可读YZ mm')]:self.table.heading(key,text=label)

    @staticmethod
    def numbers(text,count,*,optional=False):
        if not text.strip() and optional:return None
        import math
        values=[float(x.strip()) for x in text.split(',')]
        if len(values)!=count or not all(math.isfinite(x) for x in values):raise ValueError(f'请输入{count}个有限数值，以逗号分隔')
        return values

    def metadata(self):
        settings=dict(resolution_wh=[int(v) for v in self.numbers(self.vars['resolution'].get(),2)],
                      roi=None,coordinate_system=COORDINATES,marker_definition=MARKER)
        if self.vars['roi'].get().strip():
            raw=self.numbers(self.vars['roi'].get(),4)
            if any(v!=int(v) for v in raw):raise ValueError('ROI须为整数像素')
            settings['roi']=[int(v) for v in raw]
        from .vision_backend.tracker import oldconfig
        settings.update(camera_matrix=copy.deepcopy(oldconfig.CAMERA_MATRIX),distortion=copy.deepcopy(oldconfig.DISTORTION_COEFFICIENTS))
        settings['gaussian_blur_kernel']=oldconfig.GAUSSIAN_BLUR_KERNEL
        return clean(dict(camera_serial=self.vars['camera_serial'].get().strip(),placement_id=self.vars['placement_id'].get().strip(),date=self.vars['date'].get().strip(),
                    tool_pose=self.vars['tool_pose'].get().strip(),lens=self.vars['lens'].get().strip(),image_settings=settings,
                    plane=self.plane,base_axes=['Y','Z'] if self.plane=='YZ' else ['X','Y']))

    def persist(self):save_json(self.directory/'session.json',self.session)

    def register(self):
        if self.worker and self.worker.is_alive():return
        try:
            metadata=self.metadata()
            if not metadata['placement_id'] or not metadata['tool_pose']:raise ValueError('请登记摆位ID与工具姿态/Z')
            if self.session['samples'] and any(metadata[k]!=self.session['metadata'].get(k) for k in ('image_settings','camera_serial','placement_id','tool_pose','lens')):
                raise ValueError('本会话已有点；相机/摆位/姿态/像素设置改变请新建会话，原数据保留')
            self.session['history'].append(dict(event='registration',metadata=metadata));self.session['metadata']=metadata
            self.report=None
            self.plan=grid_points(*(float(self.vars[k].get()) for k in ('x_start','x_end','y_center','y_half_span')))
            if self.plane=='YZ' and any(min(row['commanded_xy_mm'])<0 for row in self.plan):raise ValueError('YZ九点位置均须非负，请调整起端/中心/跨度')
            self.session['planned_points']=self.plan;self.persist();self.refresh_table()
            self.point_combo.configure(values=[r['point_id'] for r in self.plan]);self.point.set('P1');self.select_point()
            self.preview.delete('all')
            for i,row in enumerate(self.plan):
                x=75+(i%3)*130;y=30+(i//3)*65
                self.preview.create_oval(x-4,y-4,x+4,y+4,fill='#2876a0');self.preview.create_text(x,y+17,text=row['point_id']+' '+str(row['commanded_xy_mm'])+' mm')
            self.pages.select(1);self.status.set('九点预览已生成，不执行运动。先由现场人员移位并停稳，再采样；缺测可补采，已有点对不会覆盖。')
        except Exception as exc:self.report_failure('标定登记失败',exc)

    def new_session(self):
        if self.worker and self.worker.is_alive():return
        if self.session['samples']:self.persist()
        self.directory=ROOT/'calibrations'/('session_'+uuid.uuid4().hex);self.report=None
        self.session=dict(metadata={},samples=[],history=[],acquisition_method='operator controlled positioning; camera-only automatic sampling')
        self.register()

    def sampling_busy(self,value):
        if value:
            self.sampling_states=[]
            def visit(widget):
                for child in widget.winfo_children():
                    if isinstance(child,(ttk.Button,ttk.Checkbutton,ttk.Radiobutton,ttk.Combobox,ttk.Entry)) and child is not self.stop_button:
                        self.sampling_states.append((child,str(child.cget('state'))));child.configure(state='disabled')
                    visit(child)
            visit(self.window);del visit
        else:
            for widget,state in getattr(self,'sampling_states',[]):widget.configure(state=state)
            self.sampling_states=[]

    def select_row(self,*_):
        chosen=self.table.selection()
        if chosen and chosen[0] in [p['point_id'] for p in getattr(self,'plan',[])]:self.point.set(chosen[0]);self.select_point()

    def select_point(self,*_):
        row=next((r for r in getattr(self,'plan',[]) if r['point_id']==self.point.get()),None)
        if row:self.known.set(','.join(str(v) for v in row['commanded_xy_mm']));self.actual.set('');self.stationary.set(False)

    def refresh_table(self):
        self.table.delete(*self.table.get_children())
        for planned in getattr(self,'plan',[]):
            rows=[s for s in self.session['samples'] if s['point_id']==planned['point_id']]
            r=rows[-1] if rows else {}
            values=(planned['commanded_xy_mm'],r.get('known_xy_mm','未采'),r.get('actual_readable_xy_mm'),r.get('marker_px'),r.get('valid_frames'),r.get('scatter_px',{}).get('sample_std_xy'))
            self.table.insert('', 'end',iid=planned['point_id'],text=planned['point_id'],values=tuple(display(v) for v in values))
        for i,r in enumerate(self.session['samples']):
            if r.get('role')!='fit':self.table.insert('','end',iid='extra_'+str(i),text=r['role'],values=(r['commanded_xy_mm'],r['known_xy_mm'],r.get('actual_readable_xy_mm'),r.get('marker_px'),r.get('valid_frames'),r.get('scatter_px',{}).get('sample_std_xy')))

    def capture_images(self):
        if self.worker and self.worker.is_alive():return
        paths=filedialog.askopenfilenames(parent=self.window,title='同一停稳点的小段已有图像',filetypes=[('图像','*.png *.jpg *.bmp *.tif *.tiff')])
        if paths:self.capture(paths=paths)

    def capture(self,*,paths=None):
        if self.worker and self.worker.is_alive():return
        try:
            if not hasattr(self,'plan'):raise ValueError('先登记并生成点位')
            if blocked_reason(self.site['robot']['ip']):raise ValueError('存在未收尾的H会话，先核查旧锁并完成控制权交接')
            if not self.stationary.get():raise ValueError('请先由现场人员完成定位、确认停稳和控制权交接')
            metadata=self.metadata()
            if metadata!=self.session['metadata']:raise ValueError('登记内容已变化，请先登记更新；原点对保留')
            plan=next(r for r in self.plan if r['point_id']==self.point.get())
            row=dict(point_id=plan['point_id'],sample_id=uuid.uuid4().hex,role=self.roles.get(self.role.get(),self.role.get()),
                commanded_xy_mm=plan['commanded_xy_mm'],actual_readable_xy_mm=self.numbers(self.actual.get(),2,optional=True),
                actual_readable_recorded_by='operator transcribed; wizard has no RTDE connection',
                known_xy_mm=self.numbers(self.known.get(),2),known_source=self.source.get(),reference_basis=self.source_note.get(),
                position_executor='现场人员使用既有受控定位方式；向导无机器人发送会话',operator_stationary_confirmed=True,
                metadata_snapshot=copy.deepcopy(metadata))
            if row['known_source']=='RTDE读数' and row['actual_readable_xy_mm'] is None:raise ValueError('来源选RTDE时请录入实际可读位置，未读取不冒充实测')
            if row['known_source']=='RTDE读数':row['known_xy_mm']=row['actual_readable_xy_mm']
            if row['known_source']=='独立基准' and not row['reference_basis'].strip():raise ValueError('请记录独立基准依据；无需购买量具，可选其他已有参考')
            self.stop.clear();self.sampling_busy(True)
            site=copy.deepcopy(self.site);site['camera']['serial']=metadata['camera_serial']
            self.status.set('仅相机采样中；此时勿移位。当前无向导机器人连接；采完自动释放相机。')
            def worker():
                try:
                    result,image=self.image_sampler(paths,metadata['image_settings'],self.stop) if paths else self.camera_sampler(site,metadata['image_settings'],self.stop)
                    self.queue.put(('sample',(row,result,image)))
                except BaseException as exc:
                    report_fault('manual_calibration','采样失败',str(exc) or type(exc).__name__,exc=exc,
                                 source=self.directory,details={'result':row})
                    self.queue.put(('sample_error',(row,repr(exc))))
                finally:self.queue.put(('returned',None))
            self.worker=threading.Thread(target=worker,name='H-calibration-camera-only',daemon=False);self.worker.start()
        except Exception as exc:
            if not self.worker:self.sampling_busy(False)
            self.report_failure('未采样',exc)

    def pump(self):
        try:
            while True:
                name,value=self.queue.get_nowait()
                if name=='sample':
                    row,result,image=value
                    serial=result.get('actual_camera_serial')
                    if serial:
                        self.vars['camera_serial'].set(serial);self.session['metadata']['camera_serial']=serial
                    resolution=result.get('resolution_wh')
                    previous_shapes=[r['resolution_wh'] for r in self.session['samples'] if r.get('resolution_wh') and r.get('coordinate_compatible',True)]
                    if previous_shapes and resolution!=previous_shapes[0]:
                        result.update(coordinate_compatible=False,coordinate_error='本点图像分辨率与同组点不同；保留点但无法混用坐标系')
                    elif resolution:
                        self.vars['resolution'].set(','.join(str(v) for v in resolution));self.session['metadata']['image_settings']['resolution_wh']=resolution
                    row.update(result);self.session['samples'].append(row);self.report=None
                    self.session['history'].append(dict(event='point_sampled',sample_id=row['sample_id'],marker_definition=MARKER))
                    self.persist()
                    if image is not None:
                        cv2.imencode('.png',image)[1].tofile(str(self.directory/(row['sample_id']+'_representative.png')))
                    self.refresh_table();self.stationary.set(False)
                    self.status.set(f"{row['point_id']}：有效{row['valid_frames']}/{row['total_frames']}帧，绝对像素{row['marker_px']}；采样返回后可再移位。精度供参考。")
                    if row.get('acquisition_error'):
                        report_fault('manual_calibration','采样异常',row['acquisition_error'],source=self.directory,details={'result':row})
                        self.status.set(self.status.get()+' 采样异常：'+row['acquisition_error']+'；已取点与逐帧观测保留。')
                    if row['role']=='fit':
                        index=[r['point_id'] for r in self.plan].index(row['point_id'])
                        if index<8:self.point.set(self.plan[index+1]['point_id']);self.select_point()
                elif name=='sample_error':
                    row,error=value;row.update(marker_px=None,valid_frames=0,total_frames=0,acquisition_error=error)
                    self.session['samples'].append(row);self.report=None;self.persist();self.refresh_table();self.status.set('采样失败，点位/原因已保留：'+error)
        except Empty:pass
        if self.worker and not self.worker.is_alive():
            self.worker.join();self.worker=None;self.sampling_busy(False)
            if self.closing:self.finish_close();return
        self._pump_token=self.window.after(60,self.pump)

    def fit(self):
        if self.worker and self.worker.is_alive():self.status.set('等待当前相机采样释放后再拟合');return
        try:
            self.report=analyze_points(self.session);save_json(self.directory/'accuracy_report.json',self.report)
            self.session['history'].append(dict(event='fit_both_models',recommended=self.report['recommended']));self.persist()
            self.report_text.delete('1.0','end')
            self.report_text.insert('end','精度供参考，可继续。所有误差单位 µm，相对于登记的已知参考。\n独立复测优先；无复测则九点轮流留一，不称作绝对精度。\n')
            first,second=('Y','Z') if self.plane=='YZ' else ('X','Y')
            for name,result in self.report['models'].items():
                self.report_text.insert('end','\n'+('二维 G' if name=='G' else '平面透视')+'：\n')
                if not result['computable']:self.report_text.insert('end',result['reason']+'；原始点保留\n');continue
                for key,title in [('fit','拟合'),('validation','复测/留一')]:
                    stats=result[key];self.report_text.insert('end',f"{title}RMS {first}/{second}：{display(stats['rms_xy_um'])} µm；最大绝对值：{display(stats['max_abs_xy_um'])} µm\n")
                method=f'独立内部点或停稳{first}复测' if self.report['independent_holdout_samples'] else '九点轮流留一（独立复测未测）'
                condition=result['condition_number'];self.report_text.insert('end',f"方法：{method}；条件数：{condition:.6g}（仅提示）\n" if condition is not None else f'方法：{method}；条件数未定义（仅提示）\n')
                self.report_text.insert('end',f'沿{first}表观{second}偏差：'+display(result[f'apparent_{second}_error_on_static_{first}_um'])+'\n')
                repeat=result['center_repeat'];self.report_text.insert('end',('回中心次数：'+str(repeat['samples'])+f'；样本标准差 {first}/{second}：'+display(repeat['sample_std_xy_um'])+' µm' if isinstance(repeat,dict) else '回中心散布：'+repeat)+'\n')
            self.report_text.insert('end',f"\n样本总数 {self.report['samples']}；拟合点 {self.report['fit_samples']}；缺测点 {len(self.report['missing_points'])}\n参考来源：{', '.join(self.report['reference_sources'])}\n")
            region=self.report['applicable_region']
            if region:self.report_text.insert('end',f"像素覆盖：{display(region['pixel_min'])} 至 {display(region['pixel_max'])} px\n平面{first}{second}覆盖：{display(region['base_min_mm'])} 至 {display(region['base_max_mm'])} mm\n")
            for name,result in self.report['models'].items():
                if not result['computable']:continue
                self.report_text.insert('end',f'\n{name} 逐点拟合残差：\n')
                for row in result['fit']['residuals']:
                    residual=row['residual_xy_um'];self.report_text.insert('end',f"{row['point_id']}："+(f'{first} {residual[0]:+.6g} µm，{second} {residual[1]:+.6g} µm' if residual else '未测')+'\n')
            self.report_text.insert('end','\n完整点对、留出/留一残差及参考依据已保存到本会话 accuracy_report.json。两模型留出表现相近时推荐简单G；推荐不限制操作者选择。\n')
            self.model.set(self.report['recommended'] or 'G');self.pages.select(2);self.status.set('误差已保存；可选任一可计算模型，精度不阻止实验。')
        except Exception as exc:self.report_failure('原始点已保留，拟合不能完成',exc)

    def save(self):
        if self.worker and self.worker.is_alive():return
        try:
            if self.report is None:raise ValueError('请先拟合并查看误差')
            if self.metadata()!=self.session['metadata']:raise ValueError('登记内容已更改，请登记更新并重新拟合，原点对保留')
            self.session['history'].append(dict(event='operator_model_selection',model=self.model.get()))
            target,_=save_calibration(self.session,self.report,self.model.get(),ROOT/'calibrations/versions',previous_path=self.app.field_calibration.get())
            self.app.select_field_calibration(target);self.status.set('已另存并选用：'+str(target))
            self.app.status.set('新标定已保存并沿用；待验真，请由人另行开始首趟。精度供参考，可继续。');self.close()
        except Exception as exc:self.report_failure('保存标定失败',exc)

    def choose_existing(self):
        path=filedialog.askopenfilename(parent=self.window,title='选择同摆位现场标定',filetypes=[('标定JSON','*.json')])
        if path:
            try:self.app.select_field_calibration(path);self.close()
            except Exception as exc:self.report_failure('选择标定失败',exc)

    def load_session(self):
        if self.worker and self.worker.is_alive():return
        path=filedialog.askopenfilename(parent=self.window,title='继续session.json',filetypes=[('会话JSON','*.json')])
        if not path:return
        try:
            data=load_json(path);self.report=None;self.report_text.delete('1.0','end')
            if data.get('metadata',{}).get('plane','XY')!=getattr(self,'plane','XY'):raise ValueError('恢复会话的平面不匹配')
            self.directory=ROOT/'calibrations'/('session_'+uuid.uuid4().hex)
            self.session=copy.deepcopy(data);self.session['history'].append(dict(event='resume_from',path=str(Path(path).resolve())))
            metadata=data['metadata']
            for key in ('camera_serial','placement_id','date','tool_pose','lens'):self.vars[key].set(metadata.get(key,''))
            settings=metadata['image_settings'];self.vars['resolution'].set(','.join(str(v) for v in settings['resolution_wh']));self.vars['roi'].set(','.join(str(v) for v in settings['roi']) if settings.get('roi') else '')
            self.plan=data['planned_points'];self.point_combo.configure(values=[r['point_id'] for r in self.plan]);self.point.set('P1');self.select_point();self.refresh_table();self.persist();self.pages.select(1)
        except Exception as exc:self.report_failure('未载入',exc)

    def cancel_sampling(self):self.stop.set();self.status.set('已请求停止采样，等待相机释放；不发送机械臂停止命令，外部定位由现场人员控制。')
    def close(self):
        if self.worker and self.worker.is_alive():self.closing=True;self.cancel_sampling()
        else:self.finish_close()
    def finish_close(self):
        try:self.window.after_cancel(self._pump_token)
        except (AttributeError,tk.TclError):pass
        self.window.destroy();self.app.calibration_wizard=None;self.app._set_busy(False);self.app.refresh_field_status()
        if self.app.closing:self.app._destroy_window()
