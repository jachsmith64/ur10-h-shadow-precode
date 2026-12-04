"""Serial UI scheduling only. No device handles and no changes to R4 trial files."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
import copy
import json
import math
import statistics
import subprocess
import threading
import time
import uuid
import zipfile

from .common import load_json, resolve, save_json, sha_file
from .configuration import Calibration, Request, read_config
from .runner import Signals
from .session_gate import blocked_reason, inspect_lock
from .trajectory import NominalXRoundTrip,nominal_type

BAND_NAMES = {'standard': '标准', 'gentle': '偏缓'}


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def plan_runs(standard, gentle, interval):
    def count(value):
        text = str(value).strip()
        if not text.isdecimal():
            raise ValueError('趟数须为非负整数')
        return int(text)
    a, b = count(standard), count(gentle)
    delay = float(interval)
    if not math.isfinite(delay) or delay < 0:
        raise ValueError('趟间间隔须为有限非负秒数')
    if a + b < 1:
        raise ValueError('至少选择一趟')
    bands = []
    while a or b:
        if a:
            bands.append('standard'); a -= 1
        if b:
            bands.append('gentle'); b -= 1
    return tuple(bands), delay


@dataclass(frozen=True)
class Context:
    config_path: str
    calibration_path: str
    output_root: str
    cfg: dict
    site: dict
    calibration: dict

    @property
    def ip(self):
        return self.site['robot']['ip']

    def request(self, band, capture_only=False):
        return Request(mode='hardware', band=band, config_path=self.config_path,
                       calibration_path=self.calibration_path,
                       output_root=self.output_root, capture_only=capture_only)


def field_context(config_path, calibration_path, output_root='', *, motion=True,required_plane=None):
    cfg = read_config(config_path)
    site = load_json(resolve(cfg['site_file']))
    cal = Calibration(load_json(resolve(calibration_path)))
    if required_plane=='YZ':
        from .configuration import require_yz_binding
        require_yz_binding(cfg,site,cal,label=str(resolve(config_path)),motion=motion)
    if motion:
        cal.require_field('YZ' if cfg.get('experiment_plane')=='YZ' else None)
        configured = site['camera'].get('serial')
        if configured and configured != cal.data['camera_serial']:
            raise ValueError('现场相机配置与标定序列号不一致')
    return Context(str(resolve(config_path)), str(resolve(calibration_path)),
                   str(resolve(output_root or cfg['output_roots']['hardware'])),
                   copy.deepcopy(cfg), copy.deepcopy(site), copy.deepcopy(cal.data))


def reviewed_proof(path, context):
    """Read package evidence; the human, not this function, reviews its science."""
    path = Path(path).resolve(strict=True)
    with zipfile.ZipFile(path) as archive:
        if archive.testzip() is not None:
            raise ValueError('验真ZIP的CRC不通过')
        def member(name):
            return json.loads(archive.read(name).decode('utf-8-sig'))
        summary = member('stop_summary.json')
        cal = member('frozen_calibration.json')
        site = member('frozen_site_source.json')
        trajectory = member('trajectory.json')
    if (summary.get('mode') != 'hardware' or summary.get('capture_only') is not False
            or summary.get('outcome') != 'completed'
            or summary.get('correction_sent') is not False or not summary.get('run_id')):
        raise ValueError('必须选择已完成的hardware名义验真包（非静止采集）')
    if site['robot']['ip'] != context.ip or cal != context.calibration:
        raise ValueError('验真包必须与本批使用同柜、同现场标定、相机和摆位')
    band = summary.get('band')
    if band not in BAND_NAMES or trajectory != nominal_type(context.cfg)(trajectory['frozen_start_pose'], band).to_dict():
        # JSON stores tuples as lists; normalize the expected path.
        expected = json.loads(json.dumps(nominal_type(context.cfg)(trajectory['frozen_start_pose'], band).to_dict())) if band in BAND_NAMES else None
        if trajectory != expected:
            raise ValueError('验真包缺少对应的R4名义往返轨迹')
    return dict(run_id=summary['run_id'], zip=str(path), band=band,
                controller=context.ip, calibration_id=cal['calibration_id'],
                zip_sha256=sha_file(path), human_review='operator declaration at batch confirmation')


def confirmation_text(kind, bands, interval, context, proofs):
    basis = '\n'.join(f"{p['run_id']}\n{p['zip']}" for p in proofs) or '首趟验真授权：结束后停止，等待人工送审'
    cal = context.calibration
    details = (f'依据：\n{basis}\n\n控制柜：{context.ip}\n标定ID：{cal.get("calibration_id")}\n'
               f'相机：{cal.get("camera_serial")}；摆位：{cal.get("placement_id")}\n'
               '+X单程13 mm；5 mm/s；标准整段0.10 / 偏缓整段0.05 m/s²\n'
               f'顺序：{" → ".join(BAND_NAMES[b] for b in bands)}\n共{len(bands)}趟；收尾返回后间隔{interval:g}秒\n'
               '机械臂执行名义往返，抑振补偿只计算。每趟仍完整执行R4预检、停止和归档。\n\n')
    if context.cfg.get('experiment_plane')=='YZ':details=details.replace('+X单程','+Y单程')+'\nYZ：Z向影子，固定100mm球；TCP>150mm/s连续4个新柜样本保护。\n'
    return details + ('首趟包已审阅，摆位未变，我在急停旁值守，同意执行以上批次。' if kind == 'batch'
                      else '我已现场核查安全，急停旁值守，同意以上验真计划；完成后人工送审，不自动连跑。')


class NominalAuthorization:
    """One callback per bound Request/Signals, scoped to one approved plan."""
    def __init__(self, context, bands, cancelled):
        self.context = context
        self.bands = tuple(bands)
        self.cancelled = cancelled
        self.lock = threading.RLock()
        self.active = None
        self.used = set()
        self.reason = None
        self.revoked = False

    def revoke(self):
        with self.lock:
            self.revoked = True

    def bind(self, index, request, signals):
        with self.lock:
            if self.revoked or self.cancelled.is_set() or self.active is not None:
                raise RuntimeError('授权已撤销或存在未返回的试次')
            self.active = (index, request, signals)

        def confirm(_prompt):
            with self.lock:
                try:
                    if (self.revoked or self.cancelled.is_set() or signals.stop.is_set()
                            or self.active is None or self.active[0] != index
                            or self.active[1] is not request or self.active[2] is not signals
                            or index in self.used):
                        raise ValueError('过期、停止或重复的名义确认请求')
                    if (request != self.context.request(self.bands[index])
                            or request.mode != 'hardware' or request.capture_only):
                        raise ValueError('请求与本批授权序号/档位不一致')
                    root = Path(signals.art.root)
                    if load_json(root/'request.json') != asdict(request):
                        raise ValueError('冻结Request与本趟对象不一致')
                    if load_json(root/'frozen_h_config.json') != self.context.cfg:
                        raise ValueError('H配置已变化，须重新确认批次')
                    if load_json(root/'frozen_site_source.json') != self.context.site:
                        raise ValueError('控制柜或现场配置已变化')
                    if load_json(root/'frozen_calibration.json') != self.context.calibration:
                        raise ValueError('标定、相机或摆位已变化')
                    camera = load_json(root/'camera_identity.json')
                    if camera.get('actual_enumerated_serial') != self.context.calibration['camera_serial']:
                        raise ValueError('本趟枚举相机与授权不一致')
                    trajectory = load_json(root/'trajectory.json')
                    expected = json.loads(json.dumps(nominal_type(self.context.cfg)(
                        trajectory['frozen_start_pose'], self.bands[index]).to_dict()))
                    if trajectory != expected:
                        raise ValueError('冻结轨迹与授权名义往返参数不一致')
                    self.used.add(index)
                    return True
                except Exception as exc:
                    self.reason = str(exc)
                    self.revoked = True
                    self.cancelled.set()
                    return False
        return confirm

    def returned(self, index):
        with self.lock:
            self.active = None
            return index in self.used and not self.revoked


def result_evidence(result, signals, index, band, exception=None):
    result = result if isinstance(result, dict) else {}
    directory = getattr(getattr(signals, 'art', None), 'root', None) or result.get('directory')
    directory = Path(directory).resolve() if directory else None
    diagnostics = []
    def read(name):
        try:
            return load_json(directory/name) if directory and (directory/name).is_file() else {}
        except Exception as exc:
            diagnostics.append(f'{name}: {exc}')
            return {}
    stop = read('stop_summary.json')
    outcome = 'exception' if exception else result.get('outcome', 'exception')
    archive = Path(result['zip']).resolve() if result.get('zip') else None
    if not archive or not archive.is_file():
        candidates = sorted(directory.glob('*_failed.zip')) + sorted(directory.glob('*_aborted.zip')) if directory else []
        archive = next((p for p in candidates if p.is_file()), None)
    row = dict(index=index + 1, band=band, run_id=result.get('run_id') or stop.get('run_id'),
               outcome=outcome, directory=str(directory) if directory else None,
               zip=str(archive) if archive else None,
               warnings=stop.get('warnings', result.get('warnings', [])),
               first_trigger=stop.get('first_trigger'),
               archive_error=result.get('archive_error') or stop.get('archive_error'),
               exception_original=exception,
               raw_cleanup=result.get('raw_cleanup') or read('raw_cleanup_receipt.json'),
               reversal_window_y=read('metrics.json').get('reversal_window_y'),
               evidence_read_errors=diagnostics,
               fallback_files=[str(directory/n) for n in ('stop_summary.json', 'events.jsonl', 'session_cleanup.json')
                               if directory and (directory/n).is_file()])
    row['warning_codes'] = sorted({w.get('code', 'unknown') for w in row['warnings']})
    cal=read('frozen_calibration.json')
    row['calibration_info']=dict(calibration_id=cal.get('calibration_id'),model=cal.get('model','G'),
                                accuracy=cal.get('accuracy'),reference_sources=cal.get('accuracy',{}).get('reference_sources'))
    return row


def repeatability(rows):
    out = {}
    for band in BAND_NAMES:
        values = []
        for row in rows:
            metric = row.get('reversal_window_y') or {}
            peak = metric.get('peak_abs_um')
            if (row['band'] == band and row['outcome'] == 'completed'
                    and metric.get('comparison_eligible') is True
                    and metric.get('status') not in ('lower_bound', 'unknown')
                    and isinstance(peak, (int, float)) and not isinstance(peak, bool)
                    and math.isfinite(peak) and peak >= 0):
                values.append(peak)
        out[band] = dict(valid_runs=len(values), mean_um=statistics.mean(values) if values else None,
                         sample_std_um=statistics.stdev(values) if len(values) >= 2 else None)
    return out


class BatchRunner:
    """One non-daemon UI worker owns all calls; cancellation shares dispatch lock."""
    def __init__(self, context, bands, interval, *, kind, task_entry, approved,
                 proofs=(), notify=lambda *_: None, signals_factory=Signals):
        self.context, self.bands, self.interval = context, tuple(bands), interval
        if not self.bands or any(b not in BAND_NAMES for b in self.bands):
            raise ValueError('计划档位无效')
        if not isinstance(interval, (int, float)) or not math.isfinite(interval) or interval < 0:
            raise ValueError('计划间隔无效')
        if kind not in ('batch', 'verify', 'capture'):
            raise ValueError('未知计划')
        self.kind, self.task_entry, self.approved = kind, task_entry, approved
        self.proofs, self.notify, self.signals_factory = copy.deepcopy(list(proofs)), notify, signals_factory
        self.cancelled = threading.Event()
        self.lock = threading.RLock()
        self.active = None
        self.manual_sent = set()
        self.authorization = NominalAuthorization(context, bands, self.cancelled)
        self.directory = None
        self.summary = None
        self.confirmed_at = utc_now() if approved else None

    def cancel(self):
        with self.lock:
            self.cancelled.set()
            self.authorization.revoke()
            signals = self.active
            if signals is not None and id(signals) not in self.manual_sent:
                self.manual_sent.add(id(signals))
                if not signals.stop.is_set():
                    signals.manual_stop()

    def persist(self, state, reason=None):
        self.summary.update(state=state, reason=reason, updated_at_utc=utc_now())
        rows = self.summary['runs']
        self.summary['counts'] = dict(planned=len(self.bands), started=len(rows),
            completed=sum(r['outcome'] == 'completed' for r in rows),
            with_warnings=sum(bool(r['warnings']) for r in rows), not_started=len(self.bands)-len(rows))
        self.summary['not_started'] = [dict(index=i+1, band=b) for i, b in enumerate(self.bands) if i >= len(rows)]
        self.summary['repeatability'] = repeatability(rows)
        save_json(self.directory/'batch_summary.json', self.summary)
        self.notify('batch_summary', copy.deepcopy(self.summary))

    def pending_lock(self):
        reason = blocked_reason(self.context.ip)
        if reason:
            snapshot = inspect_lock(self.context.ip)
            data = snapshot['data'] if snapshot else {}
            self.summary['old_session'] = dict(reason=reason, directory=data.get('run_directory'),
                                                run_id=data.get('run_id'), label='上次会话')
        return reason

    def run(self):
        if not self.approved or (self.kind == 'batch' and not self.proofs):
            raise ValueError('无人工确认或已审验真包；启动数为零')
        # Revalidate selected proof files after the modal confirmation, before any dispatch.
        if self.kind == 'batch':
            for proof in self.proofs:
                if reviewed_proof(proof['zip'], self.context) != proof:
                    raise ValueError('验真依据已变化')
        self.directory = Path(self.context.output_root)/'batches'/('H_batch_'+uuid.uuid4().hex[:12])
        self.directory.mkdir(parents=True, exist_ok=False)
        self.summary = dict(batch_id=self.directory.name, kind=self.kind,
            created_at_utc=utc_now(), confirmation_time_utc=self.confirmed_at,
            human_confirmation='operator accepted exact displayed plan', reviewed_proofs=self.proofs,
            controller=self.context.ip, calibration_id=self.context.calibration.get('calibration_id'),
            camera_serial=self.context.calibration.get('camera_serial'),
            placement_id=self.context.calibration.get('placement_id'),
            calibration_model=self.context.calibration.get('model','G'),
            calibration_accuracy=self.context.calibration.get('accuracy'),
            calibration_reference_sources=self.context.calibration.get('accuracy',{}).get('reference_sources'),
            planned_order=list(self.bands), interval_s=self.interval, runs=[],
            summary_path=str(self.directory/'batch_summary.json'))
        try:
            self.persist('created')
            for index, band in enumerate(self.bands):
                if self.cancelled.is_set():
                    break
                reason = self.pending_lock()
                if reason:
                    self.persist('halted', reason)
                    return self.summary
                request = self.context.request(band, self.kind == 'capture')
                signals = self.signals_factory(lambda name, value, i=index:
                    self.notify('trial_notice', dict(index=i+1, name=name, value=value)))
                with self.lock:
                    if self.cancelled.is_set():
                        break
                    self.active = signals
                    confirm = self.authorization.bind(index, request, signals) if self.kind != 'capture' else (lambda _: False)
                self.notify('trial_started', dict(index=index+1, total=len(self.bands), band=band, signals=signals))
                with self.lock:
                    if self.cancelled.is_set():
                        self.active = None
                        self.authorization.returned(index)
                        break
                result, exception = None, None
                try:
                    # Cancellation after dispatch goes to THIS fresh Signals. R4 checks it
                    # before opening/sending. No later index can pass the dispatch lock.
                    result = self.task_entry(request, signals=signals, confirm=confirm)
                except BaseException as exc:
                    exception = repr(exc)
                finally:
                    with self.lock:
                        self.active = None
                    confirmed = self.authorization.returned(index) if self.kind != 'capture' else True
                row = result_evidence(result, signals, index, band, exception)
                self.summary['runs'].append(row)
                self.notify('trial_returned', dict(row=row, result=result))
                reason = self.pending_lock()
                if row['outcome'] != 'completed' or reason or not confirmed:
                    self.authorization.revoke()
                    self.persist('halted', reason or row['first_trigger'] or row['archive_error'] or exception or self.authorization.reason or
                                 ('本趟未经过有效的一次名义确认' if not confirmed else
                                  exception or row['archive_error'] or row['first_trigger'] or row['outcome']))
                    return self.summary
                self.persist('running')
                if self.cancelled.is_set():
                    break
                if index + 1 < len(self.bands):
                    deadline = time.monotonic() + self.interval
                    while not self.cancelled.is_set():
                        left = deadline - time.monotonic()
                        if left <= 0:
                            break
                        self.notify('batch_wait', dict(after_index=index+1, remaining_s=left))
                        self.cancelled.wait(min(left, .1))
            self.persist('cancelled' if self.cancelled.is_set() else
                         'waiting_review' if self.kind == 'verify' else 'completed',
                         '操作者取消余下计划' if self.cancelled.is_set() else None)
            return self.summary
        except BaseException as exc:
            self.cancel()
            # Never dispatch after a failed atomic summary write. Previous per-run files stay.
            self.notify('batch_storage_error', dict(error=repr(exc), directory=str(self.directory),
                        last_run=self.summary['runs'][-1] if self.summary['runs'] else None))
            raise
        finally:
            self.authorization.revoke()


def locate_in_explorer(path):
    path = Path(path).resolve(strict=True)
    if path.is_file():
        subprocess.Popen(['explorer.exe', '/select,', str(path)])
    else:
        subprocess.Popen(['explorer.exe', str(path)])
