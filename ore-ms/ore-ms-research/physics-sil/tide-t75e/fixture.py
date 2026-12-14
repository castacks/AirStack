"""Five-step CUDA integration fixture based on the sealed T75B engineering state."""
import dataclasses
import gc
import json
from pathlib import Path
import resource
import shutil
import sys
import time

import numpy as np
import torch

D = Path(__file__).resolve().parents[1]/"tide-t75d"
sys.path.insert(0,str(D))
from guards import Abort, NativeGuard, Scratch, preserve_failure, sha, supervise
from native import Native
from publication import Publication

ROOT = D.parent
BASELINE = "475e37816ce22a1189820aad6b47bd73a1a158c83f13ed6f1b52e48c36e1d418"


from witness import witnessed


def main(source, baseline, work):
    assert sha(baseline) == BASELINE
    state = torch.load(baseline,map_location="cpu",mmap=True,weights_only=True)
    state = state | dict(t=0.,step=0,dt=0.)
    work.mkdir(mode=0o700)
    reference, branch = work/"reference", work/"branch"
    reference.mkdir()
    branch.mkdir()
    guard = NativeGuard()
    native = Native(ROOT,source,None,guard,engineering_state=state)
    dt = native.solver.suggest_dt()
    guard.t0,guard.turnover = dt/2,40*dt
    guard.reference = {"t":guard.t0,"turnover":guard.turnover,"fixture":True}
    names = []
    witnesses = {}
    timings = []
    begin = time.monotonic()
    with Scratch(work,4_000_000_000) as scratch:
        def make_publisher(root):
            return Publication(root,scratch,native.state_at_step,native.scalar_at_step,guard)

        pub = make_publisher(reference)

        def rows():
            while True:
                row, _ = native.step()
                yield row,time.monotonic()-begin,55_000,None

        def persist(row,event):
            if row.number in (1,5):
                witnesses[row.number] = witnessed(native.state_at_step(row.number),row)
            start = time.monotonic()
            receipt = pub.persist(row,event)
            timings.append(time.monotonic()-start)
            if row.number == 1:
                for path in reference.iterdir():
                    shutil.copyfile(path,branch/path.name)
            return receipt

        def unexpected(error, pending):
            raise RuntimeError(f"unexpected fixture failure at {pending}") from error

        supervise(guard,rows(),persist,unexpected,None,lambda:None,
                  stop=lambda:native.solver.n_steps == 1)
        supervise(guard,rows(),persist,unexpected,None,lambda:None,
                  stop=lambda:native.solver.n_steps == 5)
        end_state = {key:value.detach().cpu().clone() if isinstance(value,torch.Tensor) else value
                     for key,value in native.state_at_step(5).items()}
        control_trace = tuple(guard.rows)
        del state
        gc.collect()

        def restore():
            nonlocal pub,guard
            pub = make_publisher(branch)
            path = branch/"checkpoint0001.pt"
            saved = pub.export.restore_checkpoint(path)
            guard = NativeGuard.restore(branch,saved)
            pub.guard = guard
            assert saved["schedule"] == guard.reference
            assert saved["cursor"]["seen"] == guard.next_index
            native.guard = guard
            torch.manual_seed(1234)
            torch.cuda.manual_seed(4321)
            np.random.seed(42)
            import random
            random.seed(43)
            native.restore_state(saved)
            current = native.state_at_step(1)
            for key in ("ou_rng","cuda_rng","torch_rng"):
                assert torch.equal(saved[key],current[key])
            for key in ("python_rng","numpy_rng"):
                assert saved[key] == current[key]
            pub.cursor = saved["cursor"].copy()
            pub.latest = (path,sha(path))

        restore()
        original = pub.export.commit_step

        def inject(root,diag,cursor,frame=None,opportunity=None):
            def fail():
                (root/"frame0002.pt.partial").write_bytes(b"injected prefix")
                raise Abort("injected interruption before step receipt")
            return original(root,diag,cursor,frame,opportunity,fail if frame is not None else None)

        pub.export.commit_step = inject
        def seal(error,pending):
            path,digest = pub.latest
            committed = [p.name for p in branch.iterdir() if p.name.startswith("checkpoint0001")
                         or p.name in ("frame0000.pt","step0001.json")]
            preserve_failure(branch,error,pending,path.name,digest,committed)

        try:
            supervise(guard,rows(),pub.persist,seal,None,lambda:None,
                      stop=lambda:native.solver.n_steps == 5)
        except Abort as error:
            assert str(error) == "injected interruption before step receipt"
        else:
            raise AssertionError("failure injection fell through")
        failure = json.loads((branch/"failure.json").read_text())
        assert failure["checkpoint"] == "checkpoint0001.pt" and not (branch/"step0003.json").exists()
        orphan = sha(branch/"frame0001.pt")
        restore()
        supervise(guard,rows(),pub.persist,unexpected,None,lambda:None,
                  stop=lambda:native.solver.n_steps == 5)
        names = sorted(p.name for p in reference.iterdir())
        assert all(sha(reference/name) == sha(branch/name) for name in names)
        assert sha(branch/"frame0001.pt") == orphan
        assert tuple(guard.rows) == control_trace
        for key,value in native.state_at_step(5).items():
            if isinstance(value,torch.Tensor):
                assert torch.equal(value.cpu(),end_state[key]),key
            else:
                assert value == end_state[key],key
    t = [r.t for r in guard.rows]
    from guards import balance_errors
    results = dict(steps=5, frames=guard.next_index, native_times=t, witnesses=witnesses,
                   balances=balance_errors(guard.rows), checkpoint_sha=sha(reference/"checkpoint0001.pt"),
                   equal_files=names, failure=failure, pub_seconds=timings,
                   cuda_peak_allocated=torch.cuda.max_memory_allocated(),
                   cuda_peak_reserved=torch.cuda.max_memory_reserved(),
                   rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    (work/"receipt.json").write_text(json.dumps(results,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main(*map(Path,sys.argv[1:]))
