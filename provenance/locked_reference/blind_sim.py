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
sys.path.insert(0,str(H.parent/'relief'))
from run import Rule as LastRule
TOP=7500.
POLICIES={
    'L3400':('none',0,'L',3400,False),
    'L5500':('fall',0,'L',5500,True),
    'Szero':('fall',0,'S',2,False),
    'S3350':('fall',0,'S',2,False),
    'Stimer':('timer',3,'S',2,False),
}
def clipped_mu(speed, ceiling):
    threshold=((ceiling-B)/(N*MU))**(1/(N-1))
    if speed<=threshold:
        return MU
    shear=MU*threshold**N+(ceiling-B)*(speed-threshold)
    return shear/speed**N

class Rule:
    def __init__(self,policy):
        kind,par,law,high,gate=POLICIES[policy]
        self.policy=policy
        self.clock=LastRule(kind,par,law,high,0,gate)
    def update(self,t,v):
        b,mu,arm,off=self.clock.update(t,v)
        natural=B+N*MU*abs(v)**(N-1)
        top=False
        slope=b
        if self.policy.startswith('S'):
            if not self.clock.low or self.policy=='S3350':
                ceiling=3350. if self.clock.low else TOP
                mu=clipped_mu(abs(v),ceiling)
                slope=min(natural,ceiling)
                top=not self.clock.low and natural>TOP
        return b,mu,arm,off,slope,top,self.clock.low

def run(args):
    tr,policy,amp,width,tap=args
    kind,par,law,high,gate=POLICIES[policy]
    name=f'{tr}_{policy}_A{amp:g}_T{width}_P{tap}'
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
    assert not np.any(fd[k+32:k+width+1])
    fd[k:k+width+1]=amp*np.interp(np.arange(width+1)*32/width,np.arange(33),base['Fd_N'][i:i+33])
    if tr.endswith('01') and amp==1 and width==32:np.testing.assert_array_equal(fd,orig['Fd_N'])
    if tap:fd[tap:tap+8]+=.05
    nom=int(round(float(np.load(lib.experiment.NATIVE/'mother'/'data'/tr/'common.npz')['nominal_turn_s'])*1000))
    rule=Rule(policy);current=[B,MU];log={}
    def sense(t,v):
        values=rule.update(t,v);current[:]=values[:2];log[t]=values
    def replay(steps,V):
        check=Rule(policy)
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
    slope=gain[:,4]
    np.testing.assert_allclose(a['F_requested'],a['F_shear']+a['F_linear']+a['F_spring'],rtol=1.e-12,atol=1.e-12)
    assert np.all(slope<=TOP)
    np.savez_compressed(d/'trace.npz',step=step,t=a['t'],pos=a['physical_e_um']-orig['ref_um'][:len(a['t'])],v=a['physical_v'],vr=v,F=a['F_requested'],shear=a['F_shear'],base_force=a['F_linear'],spring=a['F_spring'],B=gain[:,0],mu=gain[:,1],arm=gain[:,2],off=gain[:,3],slope=slope,top=gain[:,5],low=gain[:,6],ext=fd[:len(a['t'])])
    summary=dict(args=args,k=k,nom=nom,status=row['status'],sats=row['saturation_steps'],guard=row['guard'],nsteps=len(a['t']),peak=row['metrics']['turn']['abs_peak_um'] if row['status']=='clean' else None,hash=row['Fd_sha256'])
    (d/'summary.json').write_text(json.dumps(summary,indent=1));print(name,row['status'],summary['peak'],flush=True)
if __name__=='__main__':
    lib.prepare()
    jobs=json.loads(Path(sys.argv[1]).read_text())
    with ProcessPoolExecutor(max_workers=5) as pool:list(pool.map(run,jobs))
