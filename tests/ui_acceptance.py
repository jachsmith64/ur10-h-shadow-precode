"""Drive the actual Tk buttons/task entry while withdrawn; never selects hardware.
Exercises practice, real E/A replay, duplicate-start and close-during-trial.
"""
from pathlib import Path
import json,socket,subprocess,sys,threading,time,tkinter as tk,zipfile,gc
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from h_group.ui import App,MODES,BANDS
from h_group.common import save_json,load_json
records=[]
def one(mode,close_during=False):
    root=tk.Tk();root.withdraw();app=App(root);app.mode.set(next(k for k,v in MODES.items() if v==(mode,False)));app.on_mode()
    app.output.set(str(ROOT/'validation/ui_runs'/mode));app.band.set(list(BANDS)[1] if close_during else list(BANDS)[0])
    beats=[];start=time.perf_counter();closed_while_busy=[False];duplicate_rejected=[False]
    def heartbeat():
        beats.append(time.perf_counter())
        if root.winfo_exists():root.after(20,heartbeat)
    def begin():
        app.start_button.invoke();first=app.worker;app.start();duplicate_rejected[0]=app.worker is first
        if close_during:root.after(1050,close)
        else:root.after(60,wait_done)
    def close():closed_while_busy[0]=app.busy;app.on_close()
    def wait_done():
        if not app.busy and app.result:app.on_close()
        elif time.perf_counter()-start>45:app.on_stop();raise RuntimeError('UI acceptance timeout')
        else:root.after(60,wait_done)
    root.after(20,heartbeat);root.after(60,begin)
    with patch.object(socket.socket,'connect',side_effect=AssertionError('UI offline acceptance may not connect hardware/network')):root.mainloop()
    if app.worker:app.worker.join(5)
    assert app.result is not None and app.result.get('zip'),app.result
    assert not app.worker.is_alive() and not app.worker.daemon
    assert duplicate_rejected[0]
    with zipfile.ZipFile(app.result['zip']) as z:
        assert z.testzip() is None;s=json.loads(z.read('stop_summary.json'))
        assert s['baseline_verified'] is True and s['correction_sent'] is False
    assert app.result['outcome']==('aborted' if close_during else 'completed'),app.result
    if close_during:assert closed_while_busy[0] and s['first_trigger']['condition_code']=='manual_stop'
    gaps=[b-a for a,b in zip(beats,beats[1:])]
    record={'mode':mode,'close_during':close_during,'duplicate_start_rejected':duplicate_rejected[0],'window_closed_only_after_finally':not app.worker.is_alive(),'GUI_heartbeat_count':len(beats),'max_GUI_heartbeat_gap_ms':max(gaps,default=0)*1000,'elapsed_s':time.perf_counter()-start,'result':app.result}
    save_json(ROOT/'validation'/f'UI_case_{mode}_{int(close_during)}.json',record);print(mode,'close' if close_during else 'normal',app.result['outcome'],app.result['zip'],flush=True)
    del app,root;gc.collect()
if __name__=='__main__':
    if len(sys.argv)>1:
        mode,closing=sys.argv[1].split(':');one(mode,closing=='1')
        live=[t.name for t in threading.enumerate() if t.name.startswith('H-')];assert not live,live
    else:
        for mode,closing in [('practice',0),('replay',0),('practice',1)]:
            p=subprocess.run([sys.executable,__file__,f'{mode}:{closing}'],capture_output=True,text=True,encoding='utf-8',timeout=60)
            print(p.stdout,flush=True)
            if p.returncode or p.stderr:raise RuntimeError(f'UI case {mode}:{closing} returned {p.returncode}: {p.stderr}')
            records.append(load_json(ROOT/'validation'/f'UI_case_{mode}_{closing}.json'))
        save_json(ROOT/'validation/UI_acceptance.json',records)
