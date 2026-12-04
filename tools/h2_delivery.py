"""Build a small source/review delivery without changing git tags or baselines."""
from pathlib import Path
import hashlib,json,re,subprocess,sys,zipfile
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from h_group.common import save_json,load_json,sha_file
OUT=ROOT/'validation/h2'


def git(*args):return subprocess.check_output(['git',*args],cwd=ROOT)


def audit():
    baseline='30dab94958ccd3b4e667e34b5633420ddd90eff9'
    names=git('ls-tree','-r','--name-only',baseline).decode().splitlines()
    protected=[p for p in names if p.startswith('tests/') or p in ('src/h_group/control_math.py','src/h_group/locked_math.py')]
    hashes=[]
    for name in protected:
        old=hashlib.sha256(git('show',baseline+':'+name)).hexdigest();current=sha_file(ROOT/name)
        hashes.append(dict(file=name,baseline_sha256=old,current_sha256=current,identical=old==current))
    if not all(r['identical'] for r in hashes):raise RuntimeError('Protected algorithms/original tests changed')
    versions=[]
    for folder,commit in [('H_UR10_CB3_SHADOW_V1_R4','b1a9165ff3441f8c8b320a3781928d5a1a64d1c3'),('H_UR10_CB3_SHADOW_V1_R4_1','20f14867f78506f04c4826e0a4da579e5a920dc7'),('H_UR10_CB3_SHADOW_V1_R4_2',baseline)]:
        path=ROOT.parent/folder
        head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=path).decode().strip()
        versions.append(dict(directory=str(path),HEAD=head,expected=commit,algorithms={p:sha_file(path/'src/h_group'/p) for p in ('control_math.py','locked_math.py')}))
    cases={}
    for phase,directory in [('before',OUT/'baseline_before/r42_acceptance'),('after',ROOT/'validation/r42_acceptance')]:
        cases[phase]={}
        for p in directory.glob('*.log'):
            text=p.read_text(encoding='utf-8',errors='replace');n=re.search(r'Ran (\d+) tests?',text)
            cases[phase][p.name]=dict(tests=int(n[1]) if n else None,passed=('\nOK\n' in text or p.name=='locked.log' and "True" in text or p.name.startswith(('practice','replay')) and 'Blocked device or network attempts: []' in text),sha256=sha_file(p))
    files=git('ls-files','-z').decode().split('\0')+git('ls-files','--others','--exclude-standard','-z').decode().split('\0')
    files=sorted({s for s in files if s and (ROOT/s).is_file()})
    manifest=[dict(file=s,sha256=sha_file(ROOT/s),bytes=(ROOT/s).stat().st_size) for s in files]
    original_run=load_json(OUT/'source_at_acceptance.json')
    differences=[p for p,h in original_run.items() if sha_file(ROOT/p)!=h]
    reporting=load_json(OUT/'reporting_acceptance.json')
    if not reporting['passed'] or any(sha_file(ROOT/p)!=h for p,h in reporting['source_manifest'].items()):raise RuntimeError('Final reporting tests do not match current sources')
    if set(differences)-{'src/h_group/characteristic_batch.py','src/h_group/ui.py'}:raise RuntimeError('Untested change outside final reporting delta')
    record=dict(source_base=baseline,branch=git('branch','--show-current').decode().strip(),baseline_directories=versions,protected_hashes=hashes,
        baseline_checks=cases,H2=load_json(OUT/'acceptance.json'),reporting_followup=reporting,full_flow_source_manifest=original_run,
        source_changes_verified_by_reporting_followup=differences,source_manifest=manifest,
        existing_defaults_preserved=all(git('show',baseline+':'+p)==(ROOT/p).read_bytes() for p in ('configs/h_config.json','configs/h_site.json','configs/h_xy_calibration.json')),
        formal_scientific_freeze=False,hardware_validation='未执行；现场人员启动',dependency_changes=False)
    save_json(OUT/'delivery_receipt.json',record)
    return files,record


def build():
    files,record=audit()
    if not record['H2']['passed']:raise RuntimeError('H2 acceptance not passed')
    if any(len(cases)!=11 or not all(r['passed'] for r in cases.values()) for cases in record['baseline_checks'].values()):raise RuntimeError('Original before/after acceptance incomplete or failed')
    patch=OUT/'changes.patch';patch.write_bytes(git('diff','--binary',record['source_base']))
    out=ROOT.parent/'H2_开环摸底_开发审核_20261203.zip'
    extra=[p for p in OUT.iterdir() if p.is_file() and p.suffix in ('.json','.log','.patch','.png','.md')]
    extra+=list((OUT/'baseline_before/r42_acceptance').glob('*.log'))
    extra+=list((ROOT/'validation/r42_acceptance').glob('*.log'))
    extra+=list((OUT/'pipeline').glob('*receipt.json'))
    baseline_bundle=ROOT.parent/'H_R42_review.bundle'
    receipt=OUT/'pipeline/full_queue_receipt.json'
    if receipt.exists():
        for entry in load_json(receipt):
            summary=entry['summary'];example=next(r for r in summary['trials'] if r['planned']['family']=='H2' and r['sent_reset'])
            extra+=list(Path(example['directory']).glob('*.json'))+list(Path(example['directory']).glob('*.csv'))
            extra+=list(Path(example['directory']).glob('*.png'))
    abort=OUT/'pipeline/aborted_receipt.json'
    if abort.exists():extra+=list(Path(load_json(abort)['root']).glob('*'))
    with zipfile.ZipFile(out,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for s in files:z.write(ROOT/s,'工程/'+s)
        if baseline_bundle.is_file():z.write(baseline_bundle,'重建/H_R42_review.bundle')
        for p in sorted(set(extra)):
            if p.is_file():z.write(p,'审核证据/'+p.relative_to(ROOT/'validation').as_posix())
    with zipfile.ZipFile(out) as z:
        if z.testzip() is not None:raise RuntimeError('delivery ZIP CRC failed')
        for row in record['source_manifest']:
            if hashlib.sha256(z.read('工程/'+row['file'])).hexdigest()!=row['sha256']:raise RuntimeError('delivery source hash mismatch')
    print(json.dumps(dict(zip=str(out),bytes=out.stat().st_size,sha256=sha_file(out),source_files=len(files)),ensure_ascii=False))


if __name__=='__main__':raise SystemExit('历史XY候选封包脚本；当前YZ请运行 tools/yz_delivery.py。')
