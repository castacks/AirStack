"""Bounded parent for one owned diagnostic child; never signals a SUT process.

JSON request on stdin: source, deadline_s. Run inside the designated container.
The parent survives escalation, drains bounded output, waits and verifies reaping.
No retries, container controls, ROS imports or process-name/PID selection APIs.
"""
import base64
import hashlib
import json
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import time


def main():
    request = json.loads(sys.stdin.buffer.read(131073))
    source = request['source']
    deadline = request['deadline_s']
    if not isinstance(source, str) or len(source.encode()) > 65536:
        raise ValueError('child source bound')
    if type(deadline) not in (int, float) or not 0 < deadline <= 210:
        raise ValueError('deadline bound')
    started = time.monotonic()
    started_wall = time.time_ns()
    interrupted = []
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda signum, frame: interrupted.append(signum))
    child = subprocess.Popen([sys.executable, '-B', '-c', source],
                             stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, start_new_session=True)
    pgid = os.getpgid(child.pid)
    if pgid != child.pid or pgid == os.getpgrp():
        raise RuntimeError('owned child session verification failed')
    identity = Path('/proc')/str(child.pid)/'stat'
    initial_stat = identity.read_text()
    mux = selectors.DefaultSelector()
    buffers = {'stdout': bytearray(), 'stderr': bytearray()}
    limits = {'stdout': 65536, 'stderr': 16384}
    for name, pipe in [('stdout', child.stdout), ('stderr', child.stderr)]:
        os.set_blocking(pipe.fileno(), False)
        mux.register(pipe, selectors.EVENT_READ, name)
    reason = None
    signals = []
    term_at = None
    kill_at = None
    overflow = False
    while True:
        now = time.monotonic()
        rc = child.poll()
        if reason is None:
            if interrupted:
                reason = 'PARENT_STOP_REQUEST'
            elif overflow:
                reason = 'OUTPUT_LIMIT'
            elif now-started >= deadline and rc is None:
                reason = 'CLIENT_DEADLINE'
        if rc is None and reason and term_at is None:
            os.killpg(pgid, signal.SIGTERM)
            signals.append({'signal': 'SIGTERM', 'owned_group': pgid,
                            'elapsed_s': now-started})
            term_at = now
        if rc is None and term_at is not None and now-term_at >= 1 and kill_at is None:
            os.killpg(pgid, signal.SIGKILL)
            signals.append({'signal': 'SIGKILL', 'owned_group': pgid,
                            'elapsed_s': now-started})
            kill_at = now
        if kill_at is not None and now-kill_at >= 1 and rc is None:
            reason = 'CHILD_REAP_TIMEOUT'
            break
        for key, _ in mux.select(0.025):
            chunk = os.read(key.fileobj.fileno(), 8192)
            if not chunk:
                mux.unregister(key.fileobj)
                key.fileobj.close()
                continue
            name = key.data
            remaining = limits[name]-len(buffers[name])
            buffers[name].extend(chunk[:remaining])
            if len(chunk) > remaining:
                overflow = True
        if rc is not None and not mux.get_map():
            break
        if now-started > deadline+3:
            reason = 'PARENT_BOUND_EXCEEDED'
            break
    try:
        rc = child.wait(timeout=0.25)
        reaped = True
    except subprocess.TimeoutExpired:
        rc = None
        reaped = False
    proc_absent = not Path('/proc', str(child.pid)).exists()
    try:
        os.killpg(pgid, 0)  # existence check only; never signals another group
        group_absent = False
    except ProcessLookupError:
        group_absent = True
    report = {'schema': 'rrm-owned-client/v1', 'parent_pid': os.getpid(),
              'child_pid': child.pid, 'child_pgid': pgid,
              'child_initial_proc_stat': initial_stat,
              'started_wall_ns': started_wall, 'finished_wall_ns': time.time_ns(),
              'elapsed_steady_s': time.monotonic()-started,
              'child_source_sha256': hashlib.sha256(source.encode()).hexdigest(),
              'deadline_s': deadline, 'stop_reason': reason,
              'signals_to_owned_group_only': signals, 'child_returncode': rc,
              'child_reaped': reaped, 'child_proc_absent': proc_absent,
              'owned_group_absent': group_absent, 'output_overflow': overflow,
              'retry_count': 0, 'raw_output_encoding': 'base64',
              'output': {k: {'bytes': len(v), 'sha256': hashlib.sha256(v).hexdigest(),
                             'data': base64.b64encode(v).decode()}
                         for k, v in buffers.items()}}
    report['cleanup_status'] = ('PASS' if reaped and proc_absent and group_absent
                                and not overflow else 'FAIL')
    print(json.dumps(report, allow_nan=False), flush=True)
    return 0 if report['cleanup_status'] == 'PASS' else 2


if __name__ == '__main__':
    sys.exit(main())
