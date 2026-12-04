"""Reentrant sole-Control arbitration; pending stop wins the next handoff."""
from contextlib import contextmanager
import threading,time


class ControlPendingStop(RuntimeError):pass


class ControlGate:
    def __init__(self,stop_event):
        self.stop_event=stop_event
        self.condition=threading.Condition();self.owner=None;self.depth=0;self.stop_done=False
        self.priority_waiters=0;self.rows=[]
    def __enter__(self):self.acquire();return self
    def __exit__(self,exc_type,*_):self.release(completed_normally=exc_type is None)
    def acquire(self,priority=False,label='control'):
        ident=threading.get_ident()
        with self.condition:
            if self.owner==ident:self.depth+=1;return True
            if priority:self.priority_waiters+=1
            try:
                while True:
                    if self.stop_event.is_set() and not self.stop_done and not priority:
                        raise ControlPendingStop('Control停止已挂起，拒绝普通调用等待；停止优先于下一次交接')
                    if self.owner is None and (priority or not self.priority_waiters):break
                    self.condition.wait(.002)
                self.owner=ident;self.depth=1;self.started=time.perf_counter_ns()
                self.priority_owner=priority;self.label=label
                return True
            finally:
                if priority:
                    self.priority_waiters-=1
                    self.condition.notify_all()
    def release(self,*,completed_normally=True):
        with self.condition:
            if self.owner!=threading.get_ident():raise RuntimeError('Control release by non-owner')
            self.depth-=1
            if self.depth:return
            end=time.perf_counter_ns()
            self.rows.append(dict(operation=self.label,entered_ns=self.started,returned_ns=end,
                hold_ms=(end-self.started)/1e6,priority=self.priority_owner,completed_normally=completed_normally))
            self.rows=self.rows[-256:]
            if self.priority_owner:self.stop_done=True
            self.owner=None;self.condition.notify_all()
    def timing_report(self):
        with self.condition:
            active=(dict(operation=self.label,entered_ns=self.started,priority=self.priority_owner)
                    if self.owner is not None else None)
            return dict(active_call=active,recent_calls=list(self.rows))
    @contextmanager
    def priority(self,label='stop'):
        self.acquire(priority=True,label=label)
        try:yield self
        finally:self.release()
    @contextmanager
    def operation(self,label):
        self.acquire(label=label)
        try:yield self
        except BaseException:
            self.release(completed_normally=False)
            raise
        else:self.release()


def priority_context(robot,label='stop'):
    lock=robot._control_lock
    return lock.priority(label) if isinstance(lock,ControlGate) else lock

def ordinary_context(robot,label):
    lock=robot._control_lock
    return lock.operation(label) if isinstance(lock,ControlGate) else lock
