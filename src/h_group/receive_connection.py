"""A/C Receive parameters and pre-motion retries, without a Control interface."""
import socket
import time
from sj_pretest.vendor import config


class ReceiveCleanupUnknown(RuntimeError):
    def __init__(self, message, receiver):
        super().__init__(message)
        self.receiver=receiver


def open_receive_only(ip,stop,*,receiver_factory=None,tcp_probe=None,diagnostic=lambda _:None):
    frequency=float(config.ROBOT_RTDE_FREQUENCY)
    attempts=int(config.ROBOT_RTDE_CONNECT_ATTEMPTS)
    delay=float(config.ROBOT_RTDE_CONNECT_RETRY_DELAY_S)
    timeout=float(config.ROBOT_CONNECT_TIMEOUT_S)
    report=dict(ip=ip,port=30004,frequency=frequency,maximum_attempts=attempts,retry_delay_s=delay,
                TCP_timeout_s=timeout,attempts=[],no_control_created=True,motion_sends=0,
                basis='A/C URRobot.connect(require_control=False): RTDEReceiveInterface(ip, frequency), default output recipe')
    try:
        if stop.is_set():raise InterruptedError('只读连接已取消')
        try:
            probe=(tcp_probe or socket.create_connection)((ip,30004),timeout=timeout)
            probe.close()
            report['TCP_reachable']=True
        except OSError as exc:
            report['TCP_reachable']=False
            raise ConnectionError(f'控制柜 {ip}:30004 未连通：{exc}。请检查控制柜电源、网线、电脑有线IPv4及到该IP的路由。') from exc
        if receiver_factory is None:
            import rtde_receive
            receiver_factory=rtde_receive.RTDEReceiveInterface
        last=None
        for attempt in range(1,attempts+1):
            if stop.is_set():raise InterruptedError('只读连接已取消')
            receive=None;row=dict(attempt=attempt,started_host_ns=time.perf_counter_ns())
            report['attempts'].append(row)
            try:
                # Same two constructor arguments as the successful A/C implementation.
                receive=receiver_factory(ip,frequency)
                if not receive.isConnected():raise RuntimeError('RTDE Receive建立后报告未连接')
                row.update(status='connected',finished_host_ns=time.perf_counter_ns())
                return receive
            except Exception as exc:
                last=exc;row.update(status='failed',error=repr(exc))
                if receive is not None:
                    try:
                        receive.disconnect()
                        if receive.isConnected() is not False:raise RuntimeError('Receive释放未证实')
                        row['receive_closed']=True
                    except Exception as cleanup:
                        row.update(receive_closed=False,cleanup_error=repr(cleanup))
                        raise ReceiveCleanupUnknown('只读连接释放待核查，取消重试',receive) from cleanup
                if attempt<attempts and stop.wait(delay):raise InterruptedError('只读连接重试已取消')
        raise RuntimeError(f'RTDE只读连接连续{attempts}次失败，目标{ip}:30004；最后错误：{last}') from last
    finally:
        diagnostic(report)
