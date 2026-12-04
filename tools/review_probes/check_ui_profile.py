"""Inspect the plan compiled by the production UI callback before any worker runs."""

from field_probes import HERE, CANDIDATE, Fixture, CharacteristicRunner, make_plan, QueuePath, O, save_json, load_json, admission_errors
from h_group.batch import field_context
from h_group.ui import App
from types import SimpleNamespace
from pathlib import Path
import tempfile, json
from unittest.mock import patch

def value(x):
    return SimpleNamespace(get=lambda: x)
out = {}
with tempfile.TemporaryDirectory(dir=HERE) as tmp:
    with Fixture(Path(tmp)) as f:
        for mode in ('missing', 'XY', 'YZ'):
            cfg = dict(f.context.cfg)
            if mode == 'missing':
                cfg.pop('experiment_plane')
            else:
                cfg['experiment_plane'] = mode
            work = Path(tmp) / ('site_' + mode + '.json')
            save_json(work, cfg)
            registration = dict(f.registration('A'), allowed_observed_mm_s=150.0)
            regfile = Path(tmp) / 'reg.json'
            save_json(regfile, registration)
            status = []
            view = SimpleNamespace(runtime_plane='YZ', busy=False, closing=False, char_registration=value(str(regfile)), config_relative=str(work), field_calibration=value(f.context.calibration_path), output=value(f.context.output_root), status=SimpleNamespace(set=status.append), queue=SimpleNamespace(put=lambda *_: None), _targets=lambda *_: None, char_progress=SimpleNamespace(configure=lambda **kw: None), _set_busy=lambda *_: None, _characteristic_worker=lambda: None)
            with patch('h_group.ui.threading.Thread') as thread:
                # Prevent any actual worker/connection. Preserve real GUI dispatcher, field binding and plan creation.
                App.start_characteristic(view, 'A')
            if hasattr(view, 'characteristic'):
                run = view.characteristic
                cmd = QueuePath(run.plan, 'A04', O).command()
                out[mode] = dict(UI_mode=view.runtime_plane, planned_plane=run.plan.plane, admission_errors=admission_errors(run.plan, registration), first_A04_offset_mm=[round((cmd[0][i] - O[i]) * 1000, 6) for i in range(3)], real_motion_sent=0)
            else:
                out[mode] = dict(rejected=True, status=status)
print(json.dumps(out, ensure_ascii=False))
(HERE / 'ui_profile_probe.json').write_text(json.dumps(out, ensure_ascii=False, indent=2))
