"""Gain release cases using the frozen CB3 pipeline. One state update per control tick."""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import hashlib,inspect,json,shutil,sys,textwrap,types
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'limits'))
import limit_sim as lib
from experiment import engine,g2,sfc,ENGINE_ORIGINAL,plant,OUT
B=2474.341204290723
MU=2*11067.865785030821
N=1.5
REF=3400.
class Rule:
    def __init__(self,kind,parameter,law,high,nom,gate=False):
        self.kind,self.parameter,self.law,self.high,self.nom,self.gate=kind,parameter,law,high,nom,gate
        self.arm=None;self.sign=0;self.prev=0.;self.low=False;self.quiet=0;self.done=False
    def update(self,t,v):
        above=B+N*MU*abs(v)**(N-1)>REF
        arm_event=off_event=False
        if self.kind in ('plan','capplan','safeLplan'):
            if not self.done and t>=self.nom+self.parameter:
                off_event=True;self.done=True;self.low=True
            enabled=(not self.done and (t>=self.nom or not self.gate))
        elif self.kind in ('reverse','fall','timer'):
            if not self.low and self.arm is None and above:
                self.arm=t;self.sign=np.sign(v);arm_event=True
            if self.arm is not None and t>self.arm and not self.low:
                if (self.kind=='reverse' and v*self.sign<=0) or (self.kind=='fall' and abs(v)<abs(self.prev)) or (self.kind=='timer' and t-self.arm>=8*self.parameter):
                    off_event=True;self.low=True;self.quiet=0
            if self.low:
                self.quiet=0 if above else self.quiet+1
                if self.quiet>=8:self.low=False;self.arm=None;self.quiet=0
            enabled=not self.low and (self.arm is not None or not self.gate)
        else:enabled=True
        self.prev=v
        if self.law=='S':
            b=B;mu=MU*float(enabled)
            if not enabled and self.kind=='capplan':
                # Integral of the clipped tangent. Equivalent mu never exceeds MU.
                cap=3350.-B
                u=abs(v);transition=(cap/(N*MU))**(1/(N-1))
                mu=MU if u<=transition else (MU*transition**N+cap*(u-transition))/u**N
        else:
            b=self.high if enabled else 3350. if self.kind=='safeLplan' and self.done else B;mu=0.
        return b,mu,arm_event,off_event
def run(args):
    tr,kind,par,law,high,gate,tap=args
    name=f'{tr}_{law}{high}_{kind}{par}_g{int(gate)}_p{tap}'
    d=H/'jobs'/name;d.mkdir(parents=True,exist_ok=True)
    if (d/'summary.json').exists():return
    for sub in ['red_locks.json',f'targets/{tr}/locked.npz']:
        dest=d/sub;dest.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(lib.experiment.NATIVE/'mother'/sub,dest)
    if tr.endswith('R02'):
        fn=lib.experiment.run_nls.setup_trial
        if not getattr(fn,'subset',False):
            src=inspect.getsource(fn);old='{k: array_identity(v) for k,v in inputs.items()} == identity["input_arrays"]'
            assert src.count(old)==1;ns=vars(lib.experiment.run_nls).copy()
            exec(src.replace(old,'all(array_identity(v) == identity["input_arrays"][k] for k,v in inputs.items())'),ns)
            ns['setup_trial'].subset=True;lib.experiment.run_nls.setup_trial=ns['setup_trial']
    engine.ROOT=g2.MOTHER=d
    factory=types.FunctionType(plant.__code__,dict(plant.__globals__,OUT=d))
    c=factory()
    orig=lib.archived(tr);base=lib.archived('X_P05_R01'); fd=orig['Fd_N'].copy()
    k=int(np.flatnonzero(orig['turn_mask']&(fd!=0))[0]-1);i=np.flatnonzero(base['turn_mask']&(base['Fd_N']!=0))[0]-1
    assert not np.any(fd[k+32:k+65]);fd[k:k+65]=5*np.interp(np.arange(65)/2,np.arange(33),base['Fd_N'][i:i+33])
    if tap:fd[tap:tap+8]+=.05
    nom=int(round(float(np.load(lib.experiment.NATIVE/'mother'/'data'/tr/'common.npz')['nominal_turn_s'])*1000))
    rule=Rule(kind,par,law,high,nom,gate);current=[B,MU];log={}
    def sense(t,v):
        values=rule.update(t,v);current[:]=values[:2];log[t]=values
    def replay(steps,V):
        check=Rule(kind,par,law,high,nom,gate)
        records=np.array([check.update(int(t),v) for t,v in zip(steps,V)])
        np.testing.assert_allclose(records,np.array([log[int(t)] for t in steps]),rtol=0,atol=0)
        return records
    src=textwrap.dedent(inspect.getsource(ENGINE_ORIGINAL))
    marker="self.register_gain_sample(spec,command['compute'],result['e'])"
    assert src.count(marker)==1;src=src.replace(marker,"update_gain(command['compute'],result['v'])")
    marker='    discrepancies={}'
    src=src.replace(marker,"    gain=replay_gain(steps,V)\n    fb=-gain[:,0]*V\n    fs=-gain[:,1]*abs(V)**(parameters['n']-1)*V\n"+marker)
    marker="    np.testing.assert_allclose(compact['F_shear'],branch_shear"
    src=src.replace(marker,'    branch_shear=-gain[:,1]*abs(V)**(parameters[\'n\']-1)*V\n'+marker)
    ns=dict(vars(engine),update_gain=sense,replay_gain=replay);exec(src,ns);c.run=types.MethodType(ns['run'],c)
    native=sfc.force_terms
    def controlled(e,v,K,b,mu,n,mode,gamma=1.):
        return native(e,v,K,current[0],current[1],n,mode,gamma)
    spec=lib.experiment.get_record()[1]['W' if law=='S' else 'L'].copy()
    spec.update(id=name,K=5000,B0=B if law=='S' else high,n=N,mu=MU if law=='S' else 0.,camera_delay_ms=4,relief=list(args))
    try:
        sfc.force_terms=controlled;row,a=c.simulate(tr,spec,fd)
    finally:sfc.force_terms=native
    step=a['step'];v=a['sample_v_m_s'];gain=replay(step,v)
    assert row['Fd_sha256']==hashlib.sha256(fd.tobytes()).hexdigest()
    np.testing.assert_array_equal(a['applied_source_compute'],step)
    slope=gain[:,0]+N*gain[:,1]*abs(v)**(N-1)
    if kind=='capplan':
        low=step>=nom+par
        slope[low]=np.minimum(3350.,B+N*MU*abs(v[low])**(N-1))
    np.savez_compressed(d/'trace.npz',step=step,t=a['t'],pos=a['physical_e_um']-orig['ref_um'][:len(a['t'])],v=a['physical_v'],vr=v,F=a['F_requested'],shear=a['F_shear'],base_force=a['F_linear'],spring=a['F_spring'],B=gain[:,0],mu=gain[:,1],arm=gain[:,2],off=gain[:,3],slope=slope)
    summary=dict(args=args,k=k,nom=nom,status=row['status'],sats=row['saturation_steps'],guard=row['guard'],nsteps=len(a['t']),peak=row['metrics']['turn']['abs_peak_um'] if row['status']=='clean' else None,hash=row['Fd_sha256'])
    (d/'summary.json').write_text(json.dumps(summary,indent=1));print(name,row['status'],summary['peak'],flush=True)
if __name__=='__main__':
    lib.prepare()
    jobs=json.loads(Path(sys.argv[1]).read_text())
    with ProcessPoolExecutor(max_workers=4) as pool:list(pool.map(run,jobs))
