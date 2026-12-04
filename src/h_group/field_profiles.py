"""Versioned operator facts, separate from controller settings and planned limits."""
from pathlib import Path
from datetime import datetime,timezone
from types import SimpleNamespace
import copy,math,uuid
from .common import load_json,save_json,sha_file,storage_path
from .queue_plan import make_plan,admission_errors,digest,registration_defaults
from .session_gate import CabinetLease

FACT_LABELS={'polyscope':'PolyScope版本','installation':'安装/工具身份','safety_settings':'示教器安全设置身份',
    'active_tcp':'实际活动TCP（6项，m/rad）','total_mass_kg':'含夹具实际总质量 kg','cog_m':'实际重心（3项，m）',
    'allowed_command_mm_s':'现场批准的最高指令速度 mm/s','allowed_acceleration_m_s2':'现场批准的最高加速度 m/s²',
    'added_mass_kg':'本套实际附加质量 kg','weight_id':'配重实物名称/编号'}

class FieldProfiles:
    def __init__(self,root,site):
        self.root=storage_path(root);self.site=site;self.directory=self.root/'configs/field_profiles'
        self.placement_path=self.root/'calibrations/placement_active.json'
        try:self.placement=load_json(self.placement_path)['placement_id']
        except (OSError,KeyError,ValueError):
            try:self.placement=load_json(self.root/'calibrations/selected.json')['placement_id']
            except (OSError,KeyError,ValueError):self.placement='PLACEMENT_'+uuid.uuid4().hex[:12]
    def change_placement(self):
        self.placement='PLACEMENT_'+uuid.uuid4().hex[:12]
        save_json(self.placement_path,dict(placement_id=self.placement,changed_at=datetime.now(timezone.utc).isoformat()))
    def physical_epoch(self):
        try:return load_json(self.directory/'physical_context_changed.json')['id']
        except (OSError,KeyError,ValueError):return None
    def invalidate_physical(self):
        save_json(self.directory/'physical_context_changed.json',dict(id=uuid.uuid4().hex,reason='operator marked installation/tool changed',at=datetime.now(timezone.utc).isoformat()))
        self.change_placement()
    def load(self,batch='A'):
        try:
            pointer=load_json(self.directory/f'selected_{batch}.json');path=self.root/pointer['path']
            if sha_file(path)!=pointer['sha256']:raise ValueError('现场档案摘要变化')
            row=load_json(path)
            if row.get('controller_ip')!=self.site['robot']['ip']:raise ValueError('现场档案不是同一控制柜')
        except (OSError,KeyError,ValueError):
            try:row=load_json(self.root/'configs/h2_site_registration.json')
            except (OSError,ValueError):row={}
            if row.get('loaded') is not (batch=='B'):row={}
        row=copy.deepcopy(row)
        epoch=self.physical_epoch()
        if epoch is not None and row.get('physical_context_epoch')!=epoch:
            row.update(field_verified=False,active_tcp=None,total_mass_kg=None,cog_m=None,installation='')
        if row.get('placement_id')!=self.placement:row.update(clearance_verified=False,clearance_source='')
        row.update(placement_id=self.placement,loaded=batch=='B',controller_ip=self.site['robot']['ip'])
        if batch=='B' and row.get('clearance_verified') is not True:
            prior=self.load('A')
            for key in ('field_verified','clearance_verified','clearance_source'):row[key]=prior.get(key)
        return registration_defaults(make_plan(batch,plane='YZ'),row)
    def missing(self,row,batch='A',*,speed=5.,acceleration=.1):
        missing=[]
        for key,needed in [('allowed_command_mm_s',speed),('allowed_acceleration_m_s2',acceleration)]:
            value=row.get(key)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<needed:missing.append(key)
        weight=row.get('added_mass_kg')
        if batch=='B' and (isinstance(weight,bool) or not isinstance(weight,(int,float)) or not math.isfinite(weight) or weight<=0):missing.append('added_mass_kg')
        if row.get('field_verified') is not True:missing.append('physical_tool_verified')
        if row.get('clearance_verified') is not True or not row.get('clearance_source'):missing.append('clearance_verified')
        if row.get('camera_roi_offset_px') is None:missing.append('camera_roi_offset_px')
        return missing
    def save(self,row,batch='A'):
        row=registration_defaults(make_plan(batch,plane='YZ'),copy.deepcopy(row));row.update(controller_ip=self.site['robot']['ip'],placement_id=self.placement,
            loaded=batch=='B',recorded_at=datetime.now(timezone.utc).isoformat(),source='本批最大指令档自动填入；净空/配重由人员确认；TCP/负载/重心在建连后读回',
            pose_basis=row.get('pose_basis') or 'RTDE实际基座TCP m/rad；每次连接重新核对',
            robot_model='UR10 CB3',camera_geometry_source=row.get('camera_geometry_source') or 'MVS/运行时相机读回；读不到时人员核对',
            added_mass_kg=row.get('added_mass_kg',0.) if batch=='B' else 0.,probe_acceleration_m_s2=1.8)
        if row.get('synthetic'):row['source']='SIMULATED operator facts for offline acceptance; not field approval'
        row['physical_context_epoch']=self.physical_epoch()
        if self.missing(row,batch):raise ValueError('现场必要事实未齐：'+','.join(self.missing(row,batch)))
        check=make_plan(batch,plane='YZ')
        errors=admission_errors(check,row)
        if errors:raise ValueError('；'.join(errors))
        row['physical_binding']=digest({k:row.get(k) for k in ('controller_ip','installation','active_tcp','total_mass_kg','cog_m','weight_id','placement_id')})
        path=self.directory/(batch+'_'+uuid.uuid4().hex+'.json');save_json(path,row)
        save_json(self.directory/f'selected_{batch}.json',dict(path=path.relative_to(self.root).as_posix(),sha256=sha_file(path)))
        save_json(self.placement_path,dict(placement_id=self.placement));return row

def inspect_receive_facts(ip,motion_cfg,stop,run_directory,*,receiver_factory=None,gate_root=None):
    """Receive only; no Control and no inference from a set payload to a real object."""
    from .guard_registration import stationary_samples
    facts={}
    if receiver_factory is None:
        from .receive_connection import open_receive_only
        receiver_factory=lambda address:open_receive_only(address,stop,diagnostic=lambda value:facts.update(connection=value))
    lease=CabinetLease(ip,run_directory,gate_root);lease.acquire()
    def factory(address):
        receive=receiver_factory(address)
        for name,method in [('active_tcp','getTCPOffset'),('controller_payload_kg','getPayload'),('controller_cog_m','getPayloadCog')]:
            try:value=getattr(receive,method)();facts[name]=dict(value=value,source='RTDE Receive.'+method,status='readback' if value is not None else 'unavailable')
            except (AttributeError,RuntimeError,TypeError):facts[name]=dict(value=None,source='API unavailable',status='unavailable')
        return receive
    succeeded=False;receive_evidence=[]
    try:
        states=stationary_samples(ip,motion_cfg,stop,receiver_factory=factory,require_program_stopped=False,diagnostic=receive_evidence.append)
        facts['base_pose']=dict(value=list(states[-1].actual_tcp_pose),source='fresh stationary RTDE',host_ns=states[-1].host_ns,robot_timestamp_s=states[-1].robot_timestamp_s)
        succeeded=True;return facts
    except Exception as exc:
        exc.fault_details=dict(result=facts,cleanup=receive_evidence[-1] if receive_evidence else None)
        raise
    finally:
        if succeeded or receive_evidence and receive_evidence[-1].get('receive_closed') is True:lease.release()
        else:lease.pending('只读事实采集失败，接收释放状态待核查',sticky=True)
