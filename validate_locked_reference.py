"""Check two independent reference streams. Never invokes simulation or hardware."""
from pathlib import Path
import csv,json,sys,math
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
import numpy as np
from h_group.common import load_json,save_json,sha_file
from h_group.control_math import Controllers
from h_group.locked_math import SOURCE_BUNDLE_SHA256
def validate():
    params=load_json(ROOT/'configs/h_config.json')['controller'];rows=[]
    for policy,name in [('L3400','linear'),('Szero','sfc')]:
        path=ROOT/f'provenance/locked_reference/{policy}_R01_5x64.csv';controller=Controllers(params)
        groups={'state':['arm','off','low'],'coefficients':['B','mu_eff'],'forces':['F_spring_N','F_linear_N','F_shear_N','F_requested_N'],'tangent':['tangent']}
        max_error={k:0. for g in groups.values() for k in g};mismatches=[];count=0
        with path.open(encoding='utf-8-sig') as f:
            for r in csv.DictReader(f):
                out=controller.update(float(r['e_m']),float(r['v_m_s']),float(r['t_ms']))[name];count+=1
                actual=dict(arm=float(out['arm_event']),off=float(out['off_event']),low=float(out['low']),B=out['B_ns_m'],mu_eff=out['mu_eff'],F_spring_N=out['spring_n'],F_linear_N=out['linear_damping_n'],F_shear_N=out['shear_n'],F_requested_N=out['request_force_n'],tangent=out['tangent_ns_m'])
                # Ordered checks: state -> coefficients -> individual/total force -> tangent.
                for group,keys in groups.items():
                    for k in keys:
                        expected=float(r[k]);diff=abs(actual[k]-expected);max_error[k]=max(max_error[k],diff)
                        ok=actual[k]==expected if group=='state' else math.isclose(actual[k],expected,rel_tol=1e-12,abs_tol=1e-12)
                        if not ok:mismatches.append({'row':count,'t_ms':r['t_ms'],'group':group,'field':k,'actual':actual[k],'expected':expected})
        rows.append({'policy':policy,'csv':str(path),'csv_sha256':sha_file(path),'rows':count,'passed':not mismatches,'max_abs_error':max_error,'mismatches_first_20':mismatches[:20]})
    receipt={'all_passed':all(x['passed'] for x in rows),'reference_bundle_sha256':SOURCE_BUNDLE_SHA256,'locked_math_sha256':sha_file(ROOT/'src/h_group/locked_math.py'),'controller_wrapper_sha256':sha_file(ROOT/'src/h_group/control_math.py'),'tolerance':'state exactly equal; coefficients/forces/tangent rtol=atol=1e-12','reset_rule':'reset once at each policy own CSV start; no cross-policy trajectory reuse','policies':rows}
    save_json(ROOT/'validation/locked_reference_validation.json',receipt);return receipt
if __name__=='__main__':
    result=validate();print(json.dumps(result,ensure_ascii=False,indent=2));raise SystemExit(0 if result['all_passed'] else 1)
