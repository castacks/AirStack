"""Single-attempt T76 entry. Scientific execution requires a PD release digest."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
import re
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tarfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT/"tide-t75d"))
from guards import (Abort, GIB, NativeGuard, Scratch, archive_batch, is_digest,
                    preserve_failure, require, sha, supervise, transfer_budget, verify_sources)

EVIDENCE = {"cuda", "d1_d4", "resources", "scheduler", "scoring", "transport"}
CODE_FILES = tuple(
    f"{folder}/{name}" for folder, names in (
        ("tide-t75d", ("guards.py", "native.py", "publication.py")),
        ("tide-t75e", ("launch.py", "fixture.py", "witness.py")),
    ) for name in names
)


def utc(value):
    parsed = datetime.fromisoformat(value)
    return parsed.replace(tzinfo=timezone.utc) if parsed.tzinfo is None else parsed


def command(*args):
    return subprocess.check_output(args, text=True, timeout=20)


def artifact(record, base):
    require(is_digest(record.get("sha256")), "missing artifact pin")
    path = (base/record["path"]).resolve()
    require(path.is_file() and sha(path) == record["sha256"], "release evidence digest mismatch")
    return path


def scheduler_gate(evidence, release):
    """Honor the PD exception only for the named workflow and device."""
    bound = (evidence.get("uuid") == release["device_uuid"] and
             evidence.get("workflow_uuid") == release["workflow_uuid"] and
             bool(evidence.get("valid_until")) and
             utc(evidence["valid_until"]).timestamp()-time.time() >= 54_000)
    if evidence.get("disposition") == "PASS":
        require(bound and evidence.get("exclusive") is True,
                "scheduler exclusivity evidence absent or stale")
        return
    require(evidence.get("disposition") == "PD_EXCEPTION" and bound and
            evidence.get("exclusive") is False and evidence.get("api_status") == 403 and
            evidence.get("scope") == "scheduler_exclusivity_evidence_only" and
            evidence.get("authority") == "Program Director" and
            evidence.get("requires_workflow_gpu_and_no_competitors") is True and
            release["workflow"] == "airstack-dev-372" and
            release["workflow_uuid"] == "cceca84f4f1b49468db9916bef230210" and
            release["device_uuid"] == "GPU-17194e29-090d-757c-9af0-2b3687c5fee8" and
            evidence["valid_until"] == release.get("workflow_deadline_utc"),
            "scheduler exclusivity evidence or PD exception absent, out of scope or stale")


def scoring_gate(evidence, base):
    require(evidence.get("frozen") is True, "scoring implementation is not frozen")
    manifest = artifact(evidence["manifest"], base)
    files = json.loads(manifest.read_text())
    required = {"tide-t76/scoring.py", "tide-t76/score_run.py", "tide-t76/scoring-lock.json",
                "tide-t76/test_scoring.py", "tide-t76/validate_t74.py",
                "tide-t76/archived-overlap.json", "tide-t76/SCORING.md",
                "tide-t74/analyze.py", "tide-t74/results.json",
                "tide-t75/PROTOCOL.md", "tide-t75/receipt.json", "../m08/config.json"}
    require(set(files) == required, "incomplete scoring freeze manifest")
    commit = evidence.get("freeze_commit", "")
    require(re.fullmatch(r"[0-9a-f]{40}",commit), "missing scoring freeze commit")
    for name,digest in files.items():
        file = (ROOT/name).resolve()
        require(file.is_relative_to(ROOT.parent) and sha(file)==digest,
                f"frozen scoring input changed: {name}")
        # Match the committed copy, rather than just pinning uncommitted work.
        git_path = file.relative_to(ROOT.parents[2])
        raw = subprocess.check_output(["git","-C",str(ROOT), "show",f"{commit}:{git_path}"], timeout=20)
        require(sha256(raw).hexdigest()==digest, f"scoring file absent from freeze commit: {name}")
    validation = json.loads((ROOT/"tide-t76"/"archived-overlap.json").read_text())
    require(validation.get("archive_metrics_reproduced") is True and
            validation.get("archived_parameters_reproduced") is True and
            validation.get("verified_frame_hashes") == 182, "archived scoring validation incomplete")


def release_gate(path, digest):
    require(path is not None and is_digest(digest), "PD release file and approved digest required")
    require(path.is_file() and sha(path) == digest, "PD release SHA-256 mismatch")
    release = json.loads(path.read_text())
    require(release.get("schema") == "T76-PD-release-v1" and
            release.get("decision") == "AUTHORIZE_T76_ONE_ATTEMPT" and
            release.get("authority") == "Program Director", "explicit PD execution release required")
    require(utc(release["expires_utc"]) > datetime.now(timezone.utc), "PD release expired")
    require(release.get("workflow") == "airstack-dev-372" and release.get("workflow_uuid") and
            release.get("device_uuid", "").startswith("GPU-"), "missing workflow/device binding")
    prefix = "ore_ms:ore-ms/ore-ms-research/T76-"
    remote = release.get("archive_remote", "")
    require(remote.startswith(prefix) and remote.removeprefix(prefix).isalnum(),
            "dedicated T76 archive destination required")
    require(set(release.get("evidence", {})) == EVIDENCE, "incomplete release gate evidence")
    proof = {}
    for key in ("scheduler", "cuda", "d1_d4", "resources", "transport", "scoring"):
        pin = release["evidence"][key]
        evidence = json.loads(artifact(pin,path.parent).read_text())
        require(evidence.get("gate") == key, f"incorrect release evidence: {key}")
        if key == "scheduler":
            scheduler_gate(evidence, release)
        else:
            require(evidence.get("disposition") == "PASS", f"release gate unresolved: {key}")
        proof[key] = evidence
    require(proof["cuda"].get("uuid") == release["device_uuid"] and
            proof["cuda"].get("exact_restart") is True, "integrated restart evidence missing")
    require(proof["d1_d4"].get("all_pass") is True, "numerical release incomplete")
    scoring_gate(proof["scoring"],path.parent)
    require(set(release.get("code",{})) == set(CODE_FILES), "incomplete wrapper source pins")
    for name,value in release["code"].items():
        require(sha(ROOT/name) == value, f"wrapper source changed: {name}")
    transport = proof["transport"]
    transfer_budget(transport["upload_bps"],transport["verified_readback_bps"],
                    transport["seconds_per_object"],transport["retry_seconds"],transport["objects"])
    indexes = {}
    for scope in ("execution","archive"):
        pin = release["seed_indexes"][scope]
        indexes[scope] = artifact(pin,path.parent),pin["sha256"]
    return release,proof,indexes


def memory():
    cgroup = Path("/sys/fs/cgroup"+Path("/proc/self/cgroup").read_text().strip().split(":")[-1])
    limit = int((cgroup/"memory.max").read_text())
    current = int((cgroup/"memory.current").read_text())
    stat = {k:int(v) for k,v in (line.split() for line in (cgroup/"memory.stat").read_text().splitlines())}
    events = {k:int(v) for k,v in (line.split() for line in (cgroup/"memory.events").read_text().splitlines())}
    full = next(line for line in (cgroup/"memory.pressure").read_text().splitlines() if line.startswith("full "))
    return dict(limit=limit,current=current,inactive_file=stat["inactive_file"],
                potentially_clean_cache=max(0,stat["inactive_file"]-stat["file_dirty"]-stat["file_writeback"]),
                anon=stat["anon"],kernel=stat["kernel"],oom=events["oom"],oom_kill=events["oom_kill"],
                full_avg10=float(full.split()[1].split("=")[1]))


def gpu(expected, own_pid=None):
    rows = [row.strip().split(", ") for row in command("nvidia-smi","--query-gpu=uuid,memory.free",
                                                     "--format=csv,noheader,nounits").splitlines()]
    require(len(rows)==1 and rows[0][0]==expected,"GPU device binding mismatch")
    consumers = command("nvidia-smi","--query-compute-apps=pid","--format=csv,noheader,nounits").split()
    require(all(pid==str(own_pid) for pid in consumers),"unexpected GPU compute process")
    return int(rows[0][1])*2**20


def live_gate(osmo, release, resources, scheduler=None):
    workflow = json.loads(command(osmo,"workflow","query",release["workflow"],"--format-type","json"))
    require(workflow["status"]=="RUNNING" and workflow["uuid"]==release["workflow_uuid"] and
            any(task.get("pod_name")==socket.gethostname() for group in workflow["groups"]
                for task in group["tasks"]), "live workflow-to-pod binding")
    deadline = utc(workflow["start_time"]).timestamp()+float(workflow["exec_timeout"])
    require(deadline-time.time()>=54_000,"less than 15 hours remaining")
    if scheduler and scheduler["disposition"] == "PD_EXCEPTION":
        import yaml

        require(deadline == utc(release["workflow_deadline_utc"]).timestamp(),
                "live workflow deadline differs from the approved exception")
        # The OSMO renderer can mask the first word of a public key and leave
        # text that is invalid YAML. That field plays no role in resource proof.
        raw = command(osmo, "workflow", "spec", release["workflow"])
        raw = re.sub(r"(?m)^( +)SSH_PUB_KEY:.*(?:\n\1 +[^\n]*)*", r'\1SSH_PUB_KEY: "omitted"', raw)
        try:
            spec = yaml.safe_load(raw)["workflow"]
        except yaml.YAMLError:
            raise Abort("could not parse the live OSMO resource spec") from None
        tasks = [task for group in spec["groups"] for task in group["tasks"]]
        require(len(tasks) == 1 and tasks[0]["name"] == "workspace",
                "workflow GPU task layout changed")
        request = spec["resources"][tasks[0]["resource"]]
        require(request.get("gpu") == 1 and request.get("platform") == "rtxpro5000",
                "approved workspace GPU request changed")
    require(gpu(release["device_uuid"])>=18*GIB,"less than 18 GiB free GPU memory")
    ram = memory()
    need = resources["working_set_headroom_bytes"]
    require(isinstance(need,int) and need>0 and ram["limit"]-ram["current"]+
            ram["potentially_clean_cache"]>=need and ram["full_avg10"]<=1.0,
            "cgroup memory budget or pressure")
    free = json.loads(command("rclone","about","ore_ms:","--json"))["free"]
    require(free>=100_000_000_000,"Box quota below 100 GB")
    parent,name = release["archive_remote"].rsplit("/",1)
    listing = command("rclone","lsf",parent,"--dirs-only").splitlines()
    require(name+"/" not in listing,"attempt archive already exists")
    return deadline,ram


def production_plan():
    from guards import CHECKPOINTS
    return {"frame_count":1201,"checkpoint_indices":sorted(CHECKPOINTS),
            "frame_paths":[f"frame{i:04d}.pt" for i in range(1201)],
            "checkpoint_step_rule":"native step of first crossing at listed target index",
            "target_rule":"t0 + 0.05*j*T_ref","frame_bound_bytes":68_000_000,
            "checkpoint_bound_bytes":1_000_000_000}


def persist_json(path, record):
    with path.open("x") as stream:
        json.dump(record,stream,indent=2,allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def archive_prefix(root, prefix, remote, deadline, scratch):
    """Package journal files, send payloads in bounded-size immutable batches."""
    journals = [name for name in prefix if name.startswith("step")]
    rest = sorted(set(prefix)-set(journals))
    if journals:
        scratch.before_write(sum((root/name).stat().st_size+2048 for name in journals)+1_048_576)
        packed = root/"native-journal.tar.gz"
        with tarfile.open(packed,"x:gz") as bundle:
            for name in journals:
                bundle.add(root/name,arcname=name,recursive=False)
        rest.append(packed.name)
    scratch.before_write(2_500_000_000)
    batch = []
    size = 0
    chunk_id = 0
    for name in rest:
        length = (root/name).stat().st_size
        if batch and length+size > 2_000_000_000:
            archive_batch(root,batch,f"{remote}/batch-{chunk_id:03}",deadline-time.time())
            chunk_id += 1
            batch,size = [],0
        batch.append(name)
        size += length
    if batch:
        archive_batch(root,batch,f"{remote}/batch-{chunk_id:03}",deadline-time.time())


def committed_prefix(root):
    """Keep committed spin-up and sampling rows even before the first checkpoint."""
    names = []
    last = 0
    for path in sorted(root.glob("step*.json"),key=lambda p:int(p.stem[4:])):
        number = int(path.stem[4:])
        if number != last+1:
            break
        row = json.loads(path.read_text())
        require(row["diagnostic"]["step"]==number, "failure-prefix sequence mismatch")
        event = row["opportunity"]
        if event and event.get("file"):
            frame = root/event["file"]
            if not frame.is_file() or sha(frame)!=event["sha256"]:
                break
            names.append(frame.name)
        names.append(path.name)
        candidate = root/f"checkpoint{number:04}.pt"
        if candidate.exists() and candidate.with_suffix(".sha256").exists():
            if sha(candidate)==candidate.with_suffix(".sha256").read_text().strip():
                names.extend((candidate.name,candidate.with_suffix(".sha256").name))
        last = number
    return last,names


def execute(root,source,release,proof,indexes,deadline,ram):
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG",":4096:8")
    os.environ.setdefault("OMP_NUM_THREADS","4")
    os.environ.setdefault("MKL_NUM_THREADS","4")
    os.environ.setdefault("OPENBLAS_NUM_THREADS","1")
    from native import Native
    from publication import Publication
    from witness import witnessed
    os.mkdir(root,mode=0o700)  # Existing attempt directories fail closed.
    persist_json(root/"launch.json",dict(release=release,plan=production_plan(),memory=ram))
    archive_batch(root,["launch.json"],release["archive_remote"]+"/preflight",120)
    begun = time.monotonic()
    stopped = False

    def term(_signum,_frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM,term)
    with Scratch(root) as scratch:
        guard = NativeGuard()
        native = Native(ROOT,source,indexes,guard)
        initial = {}
        for name, tensor in (("velocity",native.solver.u_hat),("scalar",native.scalar.theta_hat),
                             ("forcing",native.solver.forcing.b_hat)):
            initial[name] = sha256(memoryview(tensor.detach().cpu().contiguous().numpy()).cast("B")).hexdigest()
        persist_json(root/"initial.json",dict(source=native.pins,config=native.config,initial=initial))
        archive_batch(root,["initial.json"],release["archive_remote"]+"/initial",120)
        pub = Publication(root,scratch,native.state_at_step,native.scalar_at_step,guard)
        witnesses = {}
        monitor_at = 0.

        def monitor():
            nonlocal monitor_at
            require(not stopped,"termination requested")
            require(deadline-time.time()>=10_800 and time.monotonic()-begun<=43_200,
                    "compute or preservation time budget")
            if time.monotonic()>=monitor_at:
                sampled = memory()
                require(sampled["oom"]==ram["oom"] and sampled["oom_kill"]==ram["oom_kill"] and
                        sampled["full_avg10"]<=1.0 and sampled["limit"]-sampled["current"]+
                        sampled["potentially_clean_cache"]>=GIB,"cgroup pressure or memory event")
                gpu(release["device_uuid"],os.getpid())
                monitor_at = time.monotonic()+10

        def rows():
            while True:
                row,reference = native.step()
                yield row,time.monotonic()-begun,deadline-time.time(),reference

        def persist(row,event):
            if event and event["checkpoint"]:
                free = json.loads(command("rclone","about","ore_ms:","--json"))["free"]
                require(free>=100_000_000_000,"Box quota below preservation budget")
                witnesses[event["index"]] = witnessed(native.state_at_step(row.number),row)
            return pub.persist(row,event)

        def finish():
            spectrum,eta = native.terminal_spectrum()
            plan = production_plan()
            actual = sorted(p.name for p in root.glob("frame*.pt"))
            require(actual==plan["frame_paths"],"production frame roster differs")
            checkpoint_steps = []
            for path in sorted(root.glob("step*.json")):
                row = json.loads(path.read_text())
                event = row["opportunity"]
                if event and event["target_index"] in plan["checkpoint_indices"]:
                    checkpoint_steps.append(row["diagnostic"]["step"])
            expected = [f"checkpoint{step:04d}.pt" for step in checkpoint_steps]
            require({p.name for p in root.glob("checkpoint*.pt")}==set(expected),"checkpoint roster differs")
            return spectrum,eta,set(witnesses)==set(plan["checkpoint_indices"])

        def failure(error,pending):
            path,digest = pub.latest or (None,None)
            last,committed = committed_prefix(root)
            observed = guard.rows[-1] if guard.rows else None
            from dataclasses import asdict
            persist_json(root/"stop-diagnostics.json",dict(reason=str(error),committed_through=last,
                         last_observed=asdict(observed) if observed else None,
                         spinup_blocks=guard.screen,column_order=["K","half_variance","injection",
                             "dissipation","production","diffusion","divergence","keta","keta_b",
                             "low_energy","added_energy"]))
            if path is not None and path.name not in committed:
                path,digest = None,None
            committed.extend(("launch.json","initial.json","stop-diagnostics.json"))
            prefix = preserve_failure(root,error,pending,path.name if path else None,digest,committed)
            archive_prefix(root,prefix,release["archive_remote"]+"/failure",
                           min(deadline-3600,time.time()+7200),scratch)

        result = supervise(guard,rows(),persist,failure,finish,monitor)
        persist_json(root/"qualification.json",dict(result=result,witnesses=witnesses,reference=guard.reference))
        files = [p.name for p in root.iterdir() if p.is_file() and not p.name.endswith(".partial")]
        archive_prefix(root,files,release["archive_remote"]+"/terminal",
                       min(deadline-3600,time.time()+7200),scratch)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release",type=Path)
    parser.add_argument("--release-sha256")
    parser.add_argument("--source",type=Path)
    parser.add_argument("--attempt",type=Path)
    parser.add_argument("--osmo",default="osmo")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--execute",action="store_true")
    modes.add_argument("--plan",action="store_true")
    args = parser.parse_args(argv)
    if args.plan:
        print(json.dumps(production_plan(),indent=2))
        return
    try:
        release,proof,indexes = release_gate(args.release,args.release_sha256)
        require(args.source is not None and args.attempt is not None,"source and private attempt path required")
        verify_sources(ROOT,args.source,indexes)
        deadline,ram = live_gate(args.osmo,release,proof["resources"],proof["scheduler"])
        if args.execute:
            execute(args.attempt,args.source,release,proof,indexes,deadline,ram)
        else:
            print(json.dumps(dict(preflight="PASS",deadline=deadline,memory=ram)))
    except (Abort,OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as error:
        parser.exit(2,f"T76 refused or stopped: {error}\n")


if __name__ == "__main__":
    main()
