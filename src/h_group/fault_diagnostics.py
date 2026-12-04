"""Persist the latest operator fault without rewriting the original evidence."""
from datetime import datetime
import json
import os
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile
from threading import Lock
import traceback
import numpy as np

from .common import ROOT, clean, storage_path


FAULT_PATH = (ROOT.parent if ROOT.parent == Path('D:/UR10_Data/H_GROUP') else ROOT / 'validation') / '最新故障诊断.json'
_write_lock = Lock()


def exception_trace(exc):
    return ''.join(traceback.format_exception(exc))[-8000:]


def _compact(value, depth=0):
    if depth >= 9:
        return '见原详细结果'
    if isinstance(value, dict):
        return {
            str(key): _compact(item, depth + 1)
            for key, item in list(value.items())[:72]
            if key not in ('recent_calls', 'rows', 'samples', 'probe_samples', 'history', 'trials', 'warnings')
        }
    if isinstance(value, (list, tuple)):
        if len(value) > 8:
            return dict(count=len(value), last=[_compact(item, depth + 1) for item in value[-2:]])
        return [_compact(item, depth + 1) for item in value]
    if isinstance(value,np.ndarray):
        return _compact(value.tolist(),depth) if value.size <= 16 else dict(shape=list(value.shape), count=value.size)
    if isinstance(value, str):
        return value[:2400]
    return clean(value)


def report_fault(entry, title, reason, *, exc=None, trace=None, source=None, details=None):
    """Atomically replace the receipt. A reporting error must preserve the first failure."""
    temporary = None
    try:
        target = storage_path(FAULT_PATH)
        report = dict(timestamp=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                      entry=entry, title=title, reason=str(reason),
                      traceback=exception_trace(exc) if exc is not None else trace,
                      source_result_path=str(source) if source is not None else None,
                      details=_compact(details or {}))
        with _write_lock:
            target.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode='w', encoding='utf-8', newline='\n', dir=target.parent,
                                    prefix='.H-fault-', suffix='.tmp', delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False, default=str)
                stream.write('\n')
            os.replace(temporary, target)
        return True
    except (OSError, TypeError, ValueError) as error:
        print(f'[H组故障诊断] 保存失败：{error}', file=sys.stderr, flush=True)
        return False
    finally:
        if temporary is not None and temporary.exists():
            try:
                temporary.unlink()
            except OSError:
                pass
