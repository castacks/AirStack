"""Audit finished attempt seals and score only an eligible T76 history."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"tide-t75d"))
from guards import archive_batch, is_digest, sha


def read_json(path):
    return json.loads(path.read_text())


def box_manifest(remote, run):
    files = subprocess.check_output(["rclone","lsf",remote,"--recursive","--files-only"],
                                    text=True,timeout=120).splitlines()
    archive = {}
    for index in sorted(name for name in files if Path(name).name=="SHA256SUMS"):
        data = subprocess.check_output(["rclone","cat",remote+"/"+index],text=True,timeout=120)
        directory = Path(index).parent
        for line in data.splitlines():
            digest, name = line.split("  ",1)
            target = (directory/name).as_posix()
            if Path(name).name!=name or not is_digest(digest) or target not in files or target in archive:
                raise ValueError(f"invalid Box seal entry {target}")
            local = run/name if directory.parts[0]!="scoring" else run/"scoring"/name
            if not local.is_file() or sha(local)!=digest:
                raise ValueError(f"Box seal differs from local output {target}")
            archive[target] = digest
    if set(files)!=(set(archive)|{name for name in files if Path(name).name=="SHA256SUMS"}):
        raise ValueError("Box archive contains unsealed or missing payloads")
    return archive


def finish(run, process_dir, deadline):
    exit_file = process_dir/"authorized-attempt.exit"
    while not exit_file.is_file():
        time.sleep(10)
    code = int(exit_file.read_text())
    launch = read_json(run/"launch.json")
    remote = launch["release"]["archive_remote"]
    result = dict(exit_status=code, remote=remote, scoring="INELIGIBLE")
    if (run/"failure.json").exists():
        result["failure"]=read_json(run/"failure.json")
    if (run/"stop-diagnostics.json").exists():
        result["stop_diagnostics"]=read_json(run/"stop-diagnostics.json")
    if code==0:
        qualified = read_json(run/"qualification.json")
        result["qualification"]=qualified
        if qualified["result"]["stationarity"]:
            try:
                from score_run import run_score
                out = run/"scoring"
                run_score(run,out)
                archive_batch(out,["frozen-models.json","results.json"],remote+"/scoring",
                              max(1,min(7200,deadline-time.time()-300)))
                result["scoring"]="COMPLETE"
            except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as error:
                result.update(scoring="FAILED",scoring_error=str(error))
    try:
        result["verified_archive"]=box_manifest(remote,run)
    except (OSError,ValueError,subprocess.SubprocessError) as error:
        result["verification_error"]=str(error)
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("process_dir",type=Path)
    p.add_argument("receipt",type=Path)
    p.add_argument("deadline",type=float)
    opts=p.parse_args()
    data=finish(opts.run,opts.process_dir,opts.deadline)
    with opts.receipt.open("x") as stream:
        json.dump(data,stream,indent=2,allow_nan=False)
        stream.write("\n")
