"""Cabinet exclusion and audited generation-checked manual recovery; no SDK imports."""
import hashlib,json,os,threading,time,uuid
from contextlib import contextmanager
from pathlib import Path
from .common import ROOT
GATE_ROOT=ROOT.parent/'.h_hardware_sessions'
MESSAGE='连接待现场核查，旧会话待处置'
_MUTEXES={};_LOCAL={};_ISOLATED=[]

def process_identity(pid):
    try:
        if os.name=='nt':
            import ctypes
            from ctypes import wintypes
            api=ctypes.WinDLL('kernel32',use_last_error=True)
            api.OpenProcess.restype=wintypes.HANDLE
            api.GetProcessTimes.argtypes=[wintypes.HANDLE]+[ctypes.POINTER(wintypes.FILETIME)]*4
            api.CloseHandle.argtypes=[wintypes.HANDLE]
            handle=api.OpenProcess(0x1000,False,int(pid))
            if not handle:return None if ctypes.get_last_error()==87 else 'unknown'
            try:
                stamps=[wintypes.FILETIME() for _ in range(4)]
                if not api.GetProcessTimes(handle,*[ctypes.byref(s) for s in stamps]):return 'unknown'
                return str((stamps[0].dwHighDateTime<<32)|stamps[0].dwLowDateTime)
            finally:api.CloseHandle(handle)
        return Path(f'/proc/{int(pid)}/stat').read_text().split(') ',1)[1].split()[19]
    except (OSError,ValueError,TypeError):return None

def gate_path(ip,root=None):
    return Path(root or GATE_ROOT)/(hashlib.sha256(ip.strip().lower().encode()).hexdigest()+'.json')

@contextmanager
def cabinet_mutex(path):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    with _MUTEXES.setdefault(str(path.resolve()),threading.RLock()):
        with path.with_suffix('.mutex').open('a+b') as f:
            f.seek(0,2)
            if not f.tell():f.write(b'0');f.flush()
            f.seek(0);deadline=time.monotonic()+2
            while True:
                try:
                    if os.name=='nt':
                        import msvcrt
                        msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
                    else:
                        import fcntl
                        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    break
                except OSError:
                    if time.monotonic()>deadline:raise RuntimeError('其他进程正在核查此柜会话，请稍后重试')
                    time.sleep(.01)
            try:yield
            finally:
                f.seek(0)
                if os.name=='nt':msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
                else:fcntl.flock(f,fcntl.LOCK_UN)

def _write(path,data):
    temp=path.with_suffix('.update.tmp')
    with temp.open('w',encoding='utf-8') as f:json.dump(data,f,ensure_ascii=False);f.flush();os.fsync(f.fileno())
    os.replace(temp,path)

def blocked_reason(ip,root=None):return MESSAGE if gate_path(ip,root).exists() else None

def inspect_lock(ip,root=None):
    path=gate_path(ip,root)
    with cabinet_mutex(path):
        if not path.exists():return None
        raw=path.read_bytes();data=json.loads(raw)
        if data.get('controller','').strip().lower()!=ip.strip().lower():raise RuntimeError('锁的控制柜标识不符')
        if type(data.get('pid')) is not int or data['pid']<=0 or not data.get('run_directory'):raise RuntimeError('旧锁缺可核查的 PID 或试次目录，不能解除')
        return dict(path=str(path),data=data,fingerprint=hashlib.sha256(raw).hexdigest())

def recovery_status(snapshot):
    data=snapshot['data'];session=_LOCAL.get(data.get('lease_id'))
    if isinstance(session,BatchLeaseState):return session.recovery_status()
    if session is not None:
        threads=[getattr(session,n,None) for n in ('_stop_worker','_cleanup_worker')]
        recorder=getattr(session,'recorder',None)
        if recorder:threads.append(getattr(recorder,'_thread',None))
        threads.extend(getattr(session,'data_workers',[]))
        if session.robot:threads.append(getattr(session.robot,'_guard_thread',None))
        if session.signals.phase!='finished' or any(t and t.is_alive() for t in threads):
            return False,'该柜仍有活动试次、停止/清理或监控线程'
        channels=(session.cleanup_report.get('communications') or {}).get('interfaces',{})
        if any(r.get('connected_after') is True for r in channels.values()):
            return False,'原会话仍确认连接，不能强清；请现场处置原连接'
        return True,'已结束会话可在二次现场确认后隔离旧所有者'
    identity=process_identity(data.get('pid'))
    if identity is not None and (not data.get('process_identity') or identity==data['process_identity'] or identity=='unknown'):
        return False,'旧进程仍在，无法证明其发送者已退出；请回原界面核查'
    return True,'已识别孤儿锁；仍需操作者现场确认'

def manual_unlock(snapshot,*,field_confirmed,operator_confirmed,reason):
    if field_confirmed is not True or operator_confirmed is not True or not reason.strip():raise RuntimeError('缺两次现场确认及处置原因')
    path=Path(snapshot['path'])
    with cabinet_mutex(path):
        if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest()!=snapshot['fingerprint']:
            raise RuntimeError('锁已变化或换人，取消解除，请重新核查')
        okay,why=recovery_status(snapshot)
        if not okay:raise RuntimeError(why)
        data=snapshot['data'];session=_LOCAL.get(data.get('lease_id'))
        if isinstance(session,BatchLeaseState):session.isolate()
        if session is not None and session.robot is not None:
            session.robot.motion_permitted=False
            if session.robot._robot is not None:_ISOLATED.append(session.robot._robot);session.robot._robot=None
            session.cleanup_report['manual_isolated']=True
        receipt=dict(action='manual_unlock',time_ns=time.time_ns(),controller=data['controller'],old_run_directory=data.get('run_directory'),
                     old_run_id=data.get('run_id') or Path(data.get('run_directory','unknown')).name,old_lease_id=data.get('lease_id'),
                     old_reason=data.get('reason'),reason=reason,operator_pid=os.getpid(),field_confirmed=True,operator_confirmed=True,
                     no_control_connection_created=True,no_motion_sent=True)
        log=path.parent/'manual_recovery.jsonl'
        with log.open('a',encoding='utf-8') as f:f.write(json.dumps(receipt,ensure_ascii=False)+chr(10));f.flush();os.fsync(f.fileno())
        path.unlink()
        if session is not None:session.lease.owned=False
        _LOCAL.pop(data.get('lease_id'),None)
        return receipt

class CabinetLease:
    def __init__(self,ip,run_dir,root=None):
        self.path=gate_path(ip,root);self.owned=False
        self.data=dict(controller=ip,pid=os.getpid(),process_identity=process_identity(os.getpid()),lease_id=uuid.uuid4().hex,
                       run_directory=str(run_dir),run_id=Path(run_dir).name,status='active',created_ns=time.time_ns())
    def attach(self,session):_LOCAL[self.data['lease_id']]=session
    def _matches(self):
        return self.path.exists() and json.loads(self.path.read_bytes()).get('lease_id')==self.data['lease_id']
    def acquire(self):
        with cabinet_mutex(self.path):
            if self.path.exists():raise RuntimeError(MESSAGE+': '+str(self.path))
            _write(self.path,self.data);self.owned=True
    def pending(self,reason,*,sticky=False):
        with cabinet_mutex(self.path):
            if not self.owned or not self._matches():self.owned=False;return
            self.data.update(status='unresolved',reason=reason)
            if sticky:self.data['manual_recovery_required']=True
            _write(self.path,self.data)
    def release(self):
        with cabinet_mutex(self.path):
            if self.owned and self._matches() and json.loads(self.path.read_bytes()).get('manual_recovery_required'):
                self.data['manual_recovery_required']=True;return
            if self.owned and self._matches():self.path.unlink()
            self.owned=False;_LOCAL.pop(self.data['lease_id'],None)


class BatchLeaseState:
    """One process lease spans all devices, handoffs, idle gaps and cleanup."""
    def __init__(self,ip,run_dir,root=None):
        self.lease=CabinetLease(ip,run_dir,root);self.children=[];self.finished=False;self.robot=None
        self.lease.acquire();self.lease.attach(self)
    def borrow(self,session,root=None):
        if not self.lease.owned or not self.lease._matches() or gate_path(self.lease.data['controller'],root)!=self.lease.path:raise RuntimeError('批次同柜权属失效/交接目录不符')
        self.children.append(session);return BorrowedLease(self,session)
    def finish(self):
        self.finished=True
        bad=any(s.cleanup_report.get('pending') or s.cleanup_report.get('errors') or not s.release_allowed() for s in self.children)
        if bad:self.lease.pending('batch_stop_or_cleanup_requires_manual_recovery',sticky=True)
        else:self.lease.release()
    def recovery_status(self):
        if not self.finished:return False,'同柜整批仍活动，包含趟间等待与设备交接'
        for s in self.children:
            threads=[getattr(s,n,None) for n in ('_stop_worker','_cleanup_worker')]
            threads.extend(getattr(s,'data_workers',[]))
            if s.recorder:threads.append(getattr(s.recorder,'_thread',None))
            if s.robot:threads.append(getattr(s.robot,'_guard_thread',None))
            if any(t and t.is_alive() for t in threads):return False,'批次停止/清理线程尚未退出'
            if not getattr(s,'_robot_disconnected',False):return False,'批次原连接尚未确认释放'
        return True,'批次已结束且连接释放；需人工双确认处置拒停/超时等锁存原因'
    def isolate(self):
        for s in self.children:
            if s.robot:
                s.robot.motion_permitted=False
                if s.robot._robot is not None:_ISOLATED.append(s.robot._robot);s.robot._robot=None


class BorrowedLease:
    def __init__(self,batch,session):self.batch=batch;self.session=session;self.active=True;self.path=batch.lease.path;self.data=batch.lease.data
    @property
    def owned(self):return self.active and self.batch.lease.owned
    @owned.setter
    def owned(self,value):self.active=bool(value)
    def _matches(self):return self.batch.lease._matches()
    def attach(self,session):pass
    def release(self):self.active=False
    def pending(self,reason,*,sticky=False):self.batch.lease.pending(reason,sticky=True)
