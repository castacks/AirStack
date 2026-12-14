"""Production object count with a bounded mix of full and small transport objects."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tide-t75d"))
from guards import archive_batch, sha, transfer_budget

def probe(fixture, output, remote):
    output.mkdir(mode=0o700)
    frame = next(fixture.glob("frame*.pt"))
    checkpoint = next(fixture.glob("checkpoint*.pt"))
    # The small runs isolate file scheduling overhead. Full-size objects measure data transfer.
    small = output.parent/"probe-small.bin"
    with frame.open("rb") as stream:
        small.write_bytes(stream.read(262144))
    for index in range(1201):
        os.link(frame if index < 24 else small,output/f"frame{index:04d}.pt")
    for index in range(7):
        os.link(checkpoint, output/f"checkpoint{index:02d}.pt")
    names = sorted(p.name for p in output.iterdir())
    groups = {"bulk":[p for p in names if "checkpoint" in p or int(p[5:9]) < 24],
              "count":[p for p in names if "frame" in p and int(p[5:9]) >= 24]}
    evidence = {}
    for group,paths in groups.items():
        calls = []
        retried = False
        def measured(command, **kwargs):
            nonlocal retried
            # Abort the first client invocation before any mutation, then retry the
            # complete immutable batch. A separate replay checks committed objects.
            start = time.monotonic()
            if group == "bulk" and command[1] == "copy" and not retried:
                retried = True
                raise subprocess.TimeoutExpired(command, 0)
            subprocess.run(command, **kwargs)
            calls.append(dict(op=command[1], seconds=time.monotonic()-start))
        destination = remote+"/"+group
        start = time.monotonic()
        try:
            manifest = archive_batch(output,paths,destination,1100,measured)
        except subprocess.TimeoutExpired:
            if group != "bulk" or not retried or calls:
                raise
            manifest = archive_batch(output,paths,destination,1100,measured)
        elapsed = time.monotonic()-start
        evidence[group] = dict(objects=len(paths),bytes=sum((output/n).stat().st_size for n in paths),
                               elapsed=elapsed, calls=calls, injected_retry=retried)
        assert len(manifest)==len(paths)
    replay = groups["bulk"][0]
    # Replay a full group so its manifest is identical to the existing seal.
    archive_batch(output,groups["bulk"],remote+"/bulk",1100)
    bulk,count = evidence["bulk"],evidence["count"]
    up = bulk["bytes"]/bulk["calls"][0]["seconds"]
    down = bulk["bytes"]/(bulk["elapsed"]-bulk["calls"][0]["seconds"])
    overhead = count["elapsed"]/count["objects"]
    try:
        estimate = transfer_budget(up,down,overhead,600,1208)
        error = None
    except RuntimeError as exc:
        estimate = 100e9/up+100e9/down+overhead*1208+600
        error = str(exc)
    return dict(groups=evidence,up_bps=up,verified_down_bps=down,seconds_per_object=overhead,
                reserve_retry_seconds=600,projection_seconds=estimate,guard_error=error,
                archive=remote,replay_sha256=sha(output/replay))

if __name__ == "__main__":
    output = Path(sys.argv[2])
    result = probe(Path(sys.argv[1]),output,sys.argv[3])
    (output.parent/"archive.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
