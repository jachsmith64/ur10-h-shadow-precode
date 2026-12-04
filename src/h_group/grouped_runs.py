"""One displayed group, one fresh click; no queued authorization for later groups."""
from dataclasses import dataclass
import threading,time,uuid

RANGES={'A':((1,3,'H1 基准'),(4,6,'+Y 低速折返'),(7,9,'+Y 中速折返'),(10,12,'+Y 高速折返'),
    (13,15,'+Y 高加速度探针'),(16,18,'+Z 刚度对比'),(19,20,'+Y 连续换向'),
    (21,23,'135° 低档'),(24,26,'135° 高档'),(27,29,'90° 低档'),(30,32,'90° 高档'),
    (33,35,'45° 低档'),(36,38,'45° 高档'),(39,40,'90° 圆角'),(41,44,'混合轨迹')),
    'B':((1,4,'带载静止与 +Y 折返'),(5,7,'带载 90°'))}

@dataclass(frozen=True)
class TrialGroup:
    index:int
    title:str
    trial_ids:tuple

def groups_for(plan):
    return tuple(TrialGroup(i,title,tuple(f'{plan.batch}{n:02}' for n in range(a,b+1)))
        for i,(a,b,title) in enumerate(RANGES[plan.batch]))

def group_display(plan,group):
    rows=[r for r in plan.trials if r.trial_id in group.trial_ids]
    bands=sorted(set(b for r in rows for b in r.bands));directions=sorted(set('Y' if p[0] else 'Z' for r in rows for p in r.points if p!=(0.,0.)))
    if group.index==0 and plan.batch=='A':detail='静止8秒；+Y13mm往返；5mm/s，0.10/0.05m/s²；空载'
    else:detail=' / '.join('+'+d for d in directions)+'；'+', '.join(f'{v:g}mm/s、{a:g}m/s²' for v,a in bands)+('；带载' if plan.batch=='B' else '；空载')
    return dict(index=group.index,title=group.title,trials=len(rows),trial_ids=list(group.trial_ids),
        button=f'运行下一组 · {group.title} · {len(rows)} 趟',detail=detail,scale=plan.scale)

class GroupGate:
    def __init__(self,groups,cancelled):
        self.groups=groups;self.cancelled=cancelled;self.condition=threading.Condition();self.index=0
        self.token=uuid.uuid4().hex;self.granted=False;self.consumed=set();self.clicks=[]
    def grant(self,index,token):
        with self.condition:
            valid=(not self.cancelled.is_set() and index==self.index and token is not None and token==self.token and not self.granted)
            self.clicks.append(dict(index=index,token=token,accepted=valid,host_ns=time.perf_counter_ns()))
            if valid:self.granted=True;self.token=None;self.condition.notify_all()
            return valid
    def wait(self,index):
        with self.condition:
            while not self.granted:
                if self.cancelled.is_set():raise InterruptedError('组授权已取消')
                self.condition.wait(.05)
            if index!=self.index or index in self.consumed:raise RuntimeError('重复/错组授权')
            self.granted=False;self.consumed.add(index)
    def arm_next(self,index):
        with self.condition:
            self.index=index;self.token=uuid.uuid4().hex;self.granted=False
            return self.token
    def revoke(self):
        with self.condition:self.token=None;self.granted=False;self.condition.notify_all()
