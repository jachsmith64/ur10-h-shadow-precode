"""Recover an interrupted/failed run into a diagnostic ZIP. Never deletes RAW.
Existing CSV/RAW bytes and stop_summary are preserved. Incomplete data stays
explicitly incomplete; this utility cannot turn a failed trial into completed.
"""
from pathlib import Path
import argparse,hashlib,json,os,sys,time,uuid,zipfile
sys.path.insert(0,str(Path(__file__).resolve().parent/'src'))
from h_group.common import load_json,save_json,sha_file
def recover(directory):
    root=Path(directory).resolve()
    if not (root/'request.json').is_file():raise ValueError('不是H试次目录')
    receipt=root/'recovery_receipt.json'
    if receipt.exists():
        r=load_json(receipt);p=Path(r['zip'])
        if p.is_file() and sha_file(p)==r['sha256']:return r
    raw=[{'path':str(p),'bytes':p.stat().st_size} for p in root.rglob('*') if p.is_file() and p.name.endswith(('.raw','.raw.tmp'))]
    if not (root/'stop_summary.json').exists():save_json(root/'stop_summary.json',{'run_id':root.name,'outcome':'recovered_incomplete','first_trigger':{'module':'recovery','condition_code':'original_stop_summary_missing','host_ns':None},'correction_sent':False,'RAW_state_at_pack':raw})
    save_json(root/'recovery_summary.json',{'outcome':'recovered_incomplete','original_summary_preserved':True,'raw_retained':raw,'verification_scope':'ZIP bytes/hashes only; partial CSVs are preserved, not certified complete','recovery_host_ns':time.perf_counter_ns()})
    files=[p for p in root.rglob('*') if p.is_file() and not p.name.endswith(('.raw','.raw.tmp','.zip','.zip.tmp')) and p.name not in ['recovery_receipt.json','recovery_checksums.json']]
    checks={p.relative_to(root).as_posix():sha_file(p) for p in files};save_json(root/'recovery_checksums.json',checks);files.append(root/'recovery_checksums.json')
    folder=root.parent/'packages';folder.mkdir(exist_ok=True);target=folder/f'H_CB3_{root.name}_{uuid.uuid4().hex[:6]}_REPLAY_recovered_incomplete.zip';tmp=target.with_suffix('.zip.tmp')
    with zipfile.ZipFile(tmp,'x',compression=zipfile.ZIP_DEFLATED) as z:
        for p in files:z.write(p,p.relative_to(root).as_posix())
    with zipfile.ZipFile(tmp) as z:
        if z.testzip() is not None:raise OSError('Recovery ZIP CRC failed')
        for n,h in checks.items():
            if hashlib.sha256(z.read(n)).hexdigest()!=h:raise OSError(n+' hash mismatch')
    os.replace(tmp,target);result={'zip':str(target),'sha256':sha_file(target),'raw_deleted':False,'state':'recovered_incomplete'};save_json(receipt,result);return result
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory');args=p.parse_args();print(json.dumps(recover(args.directory),ensure_ascii=False,indent=2))
