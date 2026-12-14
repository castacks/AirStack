"""Phase-marked engineering-only CUDA and publication memory diagnostic."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tide-t75d"))
from guards import NativeGuard, Scratch, sha

KEYS = ("anon","kernel","file","inactive_file","file_dirty","file_writeback","pgfault",
        "pgmajfault","pgscan","pgsteal","pgscan_direct","pgsteal_direct","workingset_refault_file")


def cgroup():
    relative = Path("/proc/self/cgroup").read_text().strip().split(":")[-1]
    return Path("/sys/fs/cgroup"+relative)


def snapshot():
    cg = cgroup()
    stat = {k:int(v) for k,v in (line.split() for line in (cg/"memory.stat").read_text().splitlines())}
    return dict(wall=time.time(), monotonic=time.monotonic(), current=int((cg/"memory.current").read_text()),
                limit=int((cg/"memory.max").read_text()),stat={k:stat.get(k) for k in KEYS},
                events=(cg/"memory.events").read_text(),pressure=(cg/"memory.pressure").read_text(),
                io_pressure=(cg/"io.pressure").read_text(),host_memory=Path("/proc/pressure/memory").read_text(),
                host_io=Path("/proc/pressure/io").read_text())


def monitor(output, args):
    with output.open("x",buffering=1) as log, subprocess.Popen(args) as process:
        while True:
            print(json.dumps(snapshot()),file=log)
            if (status := process.poll()) is not None:
                return status
            time.sleep(.15)


def diagnostic(work, source, checkpoint):
    import torch
    from native import Native
    from publication import Publication
    work.mkdir(mode=0o700)
    with (work/"phases.jsonl").open("x",buffering=1) as log:
        @contextmanager
        def phase(name, **details):
            print(json.dumps(dict(name=name,edge="start",**details,**snapshot())),file=log)
            try:
                yield
            finally:
                print(json.dumps(dict(name=name,edge="end",**details,**snapshot())),file=log)

        with phase("idle"):
            time.sleep(12)
        with phase("load engineering checkpoint and set up CUDA"):
            require_sha = "475e37816ce22a1189820aad6b47bd73a1a158c83f13ed6f1b52e48c36e1d418"
            if sha(checkpoint) != require_sha:
                raise RuntimeError("incorrect T75B checkpoint")
            starting = torch.load(checkpoint,map_location="cpu",mmap=True,weights_only=True)
            starting |= dict(t=0.,step=0,dt=0.)
            guard = NativeGuard()
            native = Native(ROOT,source,None,guard,engineering_state=starting)
            del starting
            dt = native.solver.suggest_dt()
            guard.t0,guard.turnover = dt/2,40*dt
            guard.reference = {"t":guard.t0,"turnover":guard.turnover,"fixture":True}
            torch.cuda.synchronize()
        with phase("allocate private scratch"):
            scratch = Scratch(work,1_200_000_000)
        with scratch:
            with phase("CUDA compute only"):
                row,_ = native.step()
                torch.cuda.synchronize()
            event = guard.observe(row,1.,55_000)
            pub = Publication(work,scratch,native.state_at_step,native.scalar_at_step,guard)
            original_sync, original_save, original_sha = os.fsync, torch.save, pub.export.sha

            def sync(fd):
                path = os.readlink(f"/proc/self/fd/{fd}")
                with phase("fsync", path=Path(path).name):
                    return original_sync(fd)

            def save(blob, stream, *args, **kwargs):
                with phase("serialize tensors", full_state="u_hat" in blob):
                    return original_save(blob,stream,*args,**kwargs)

            def digest(path):
                with phase("read file for digest",path=Path(path).name):
                    return original_sha(path)

            os.fsync,torch.save,pub.export.sha = sync,save,digest
            try:
                with phase("checkpoint publication"):
                    guard.commit(*pub.persist(row,event))
            finally:
                os.fsync,torch.save,pub.export.sha = original_sync,original_save,original_sha
        with phase("settle"):
            time.sleep(12)
    print(json.dumps(dict(frame=guard.next_index,checkpoint=sha(work/"checkpoint0001.pt"),
                          device=torch.cuda.get_device_properties(0).name)))


if __name__ == "__main__":
    if sys.argv[1] == "monitor":
        sys.exit(monitor(Path(sys.argv[2]),sys.argv[3:]))
    diagnostic(*map(Path,sys.argv[2:]))
