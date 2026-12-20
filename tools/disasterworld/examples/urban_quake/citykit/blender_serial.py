#!/usr/bin/env python3
"""Optional Linux launcher for local Blender validation on a shared workstation."""
import fcntl
import os
from pathlib import Path
import resource
import subprocess
import sys
import tempfile
from time import monotonic


GIB = 1024**3


def available():
    for line in Path('/proc/meminfo').read_text().splitlines():
        if line.startswith('MemAvailable:'):
            return int(line.split()[1])*1024
    raise RuntimeError('Linux MemAvailable required')


def main():
    # All jobs launched through this script share a per-user lock.
    lock_dir = Path(tempfile.gettempdir()) / f'disasterworld-blender-{os.getuid()}'
    lock_dir.mkdir(mode=0o700, exist_ok=True)
    with (lock_dir / 'serial.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('Queued behind another Blender job', flush=True)
            fcntl.flock(lock, fcntl.LOCK_EX)
        headroom = 16*GIB
        limit = available() - headroom
        soft, hard = resource.getrlimit(resource.RLIMIT_AS)
        if soft != resource.RLIM_INFINITY:
            limit = min(soft, limit)
        if limit < 4*GIB:
            sys.exit('Too little memory available for a local Blender validation job')
        def cap():
            resource.setrlimit(resource.RLIMIT_AS, (limit, hard))
            resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
        env = dict(os.environ, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1', MALLOC_ARENA_MAX='3')
        print(f'Blender virtual address limit {limit/GIB:.1f} GiB, reserving 16 GiB at launch',flush=True)
        exe = os.environ.get('DW_BLENDER_BIN','blender')
        with subprocess.Popen([exe,*sys.argv[1:]],env=env,preexec_fn=cap,
                              pass_fds=(lock.fileno(),)) as job:
            start = monotonic()
            next_status = start + 60
            while job.poll() is None:
                try:
                    job.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    free = available()
                    now = monotonic()
                    if now >= next_status:
                        print(f'Blender PID {job.pid} running for {int(now-start)} s, '
                              f'{free/GIB:.1f} GiB system memory available', flush=True)
                        next_status = now + 60
                    if free < headroom:
                        job.terminate()
                        try:
                            job.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            job.kill()
                        sys.exit('Stopped this Blender job because system memory headroom fell below 16 GiB')
            return job.returncode


if __name__ == '__main__':
    sys.exit(main())
