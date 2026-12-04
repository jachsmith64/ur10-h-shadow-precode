"""Pure source excerpts from user supplied per-tick reference bundle.
No simulation, renderer, worker pool, file system setup, sys.path modifications,
or unrequested comparison groups are imported here.
"""
import numpy as np
SOURCE_BUNDLE_SHA256="10e53d6c997e188a8cfe27b470cfc2b5e6f6a38caaa26b888f4f35e20ab55ddb"
B=2474.341204290723
MU=2*11067.865785030821
N=1.5
REF=3400.
TOP=7500.
POLICIES={'L3400':('none',0,'L',3400,False),'Szero':('fall',0,'S',2,False)}
class ReliefRule:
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
        self.clock=ReliefRule(kind,par,law,high,0,gate)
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

def force_terms(e: float, v: float, K: float, B0: float, mu: float, n: float,
                mode: str, gamma: float = 1.0) -> dict[str, float]:
    """把 F_SFC 拆成三项，用于验证“非线性项是否真的被激活”。

    返回 {"F_K", "F_B", "F_shear", "F_total"}，单位 N，均为已带符号的实际贡献。
    """
    F_K = -K * e
    F_B = -B0 * v
    F_shear = -(gamma * mu) * (abs(v) ** (n - 1.0)) * v
    if mode == "A0":
        F_K = F_B = F_shear = 0.0
    elif mode == "Alinear":
        F_shear = 0.0
    elif mode != "ASFC":
        raise ValueError(f"未知模式：{mode}")
    return {"F_K": F_K, "F_B": F_B, "F_shear": F_shear,
            "F_total": F_K + F_B + F_shear}
