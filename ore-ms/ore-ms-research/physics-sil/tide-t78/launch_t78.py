"""Guarded single-attempt launcher. Preparation mode performs no DNS."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

from execution import HERE, Guard, Native78, TerminalPublication
from eligibility import score
from guards import Abort, GIB, Scratch, archive_batch, preserve_failure, require, sha, supervise
from launch import archive_prefix, command, committed_prefix, gpu, memory, persist_json, production_plan
from release_gate import authorization, no_competing_gpu_processes, preflight, preparation
import sys
sys.path.insert(0,str(HERE.parent/"tide-t76"))
from finish_attempt import box_manifest


def execute(root,source,release,manifest,deadline,ram,pins):
    for key,value in (("CUBLAS_WORKSPACE_CONFIG",":4096:8"),("OMP_NUM_THREADS","4"),
                      ("MKL_NUM_THREADS","4"),("OPENBLAS_NUM_THREADS","1")):
        os.environ.setdefault(key,value)
    root.mkdir(mode=0o700)
    remote = release["archive_remote"]
    begun = time.monotonic()
    stopped = False

    def term(_signal,_frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM,term)
    with Scratch(root) as scratch:
        persist_json(root/"launch.json",dict(release=release,plan=production_plan(),preparation=manifest,
                                            memory=ram,attempt_id=uuid4().hex))
        archive_batch(root,["launch.json"],remote+"/preflight",120)
        guard=Guard()
        native=Native78(source,guard,pins)
        initial={}
        for name,tensor in (("velocity",native.solver.u_hat),("scalar",native.scalar.theta_hat),
                            ("forcing",native.solver.forcing.b_hat)):
            initial[name]=sha256(memoryview(tensor.detach().cpu().contiguous().numpy()).cast("B")).hexdigest()
        persist_json(root/"initial.json",dict(source=pins,config=native.config,initial=initial))
        persist_json(root/"witness000000.json",native.pressure())
        archive_batch(root,["initial.json","witness000000.json"],remote+"/initial",120)

        next_poll=0.
        def monitor():
            nonlocal next_poll
            require(not stopped,"termination requested")
            require(deadline-time.time()>=10800 and time.monotonic()-begun<=43200,
                    "compute or preservation time budget")
            if time.monotonic()>=next_poll:
                m=memory()
                require(m["oom"]==ram["oom"] and m["oom_kill"]==ram["oom_kill"] and
                        m["full_avg10"]<=1.0 and m["limit"]-m["current"]+
                        m["potentially_clean_cache"]>=GIB,"cgroup pressure or memory event")
                gpu(release["device_uuid"],os.getpid())
                no_competing_gpu_processes(release["device_uuid"],os.getpid())
                next_poll=time.monotonic()+10

        def preserve_t0(names):
            free=json.loads(command("rclone","about","ore_ms:","--json"))["free"]
            require(free>=100_000_000_000,"Box quota below preservation budget")
            available=min(deadline-time.time()-10800,43200-(time.monotonic()-begun))
            return archive_batch(root,names,remote+"/spinup",available)

        provenance=dict(launch_sha256=sha(root/"launch.json"),initial_sha256=sha(root/"initial.json"),sources=pins)
        publisher=TerminalPublication(root,scratch,native.state_at_step,native.scalar_at_step,
                                      guard,native.witness,preserve_t0,provenance)

        def rows():
            while True:
                row,reference=native.step()
                yield row,time.monotonic()-begun,deadline-time.time(),reference

        def publish(row,event):
            if row is not guard.crossing and event and event["checkpoint"]:
                free=json.loads(command("rclone","about","ore_ms:","--json"))["free"]
                # The verified t0 objects consume part of the already budgeted 100 GB.
                stored=sum((root/n).stat().st_size for n in publisher.terminal_seal["files"]) if publisher.terminal_seal else 0
                require(free>=100_000_000_000-stored,"Box quota below preservation budget")
            return publisher.persist(row,event)

        def failure(error,pending):
            last,names=committed_prefix(root)
            observed=guard.rows[-1] if guard.rows else None
            persist_json(root/"hard-stop.json",dict(reason=str(error),committed_through=last,
                         last_observed=asdict(observed) if observed else None))
            names.extend(p.name for p in root.iterdir() if p.is_file() and
                (p.name.startswith("witness") or p.name in {"launch.json","initial.json","hard-stop.json",
                 "t0-receipt.json","t0-durable.json","equilibration.json","spinup-journal.tar.gz"}))
            checkpoint,digest=publisher.latest or (None,None)
            if checkpoint is not None and checkpoint.name not in names:
                seal=checkpoint.with_suffix(".sha256")
                if (publisher.terminal_seal and publisher.terminal_seal["stage"]=="PRE_SAMPLING_REJECTION"
                        and seal.read_text().strip()==digest):
                    names.extend((checkpoint.name,seal.name))
                else:
                    checkpoint=digest=None
            sealed=preserve_failure(root,error,pending,checkpoint.name if checkpoint else None,digest,names)
            archive_prefix(root,sealed,remote+"/failure",min(deadline-3600,time.time()+7200),scratch)

        def finish():
            require(publisher.terminal_seal is not None and
                    set(publisher.witnesses)==set(range(0,1201,200)),"missing durable checkpoint evidence")
            require((native.block_counts>0).all(),"missing sampling block spectra")
            spectrum,eta=native.terminal_spectrum()
            return spectrum,eta,True

        result=supervise(guard,rows(),publish,failure,finish,monitor)
        # Inherited point-deviation flag remains an audit field, with no Layer C authority.
        result["t75_block_diagnostic_stationarity"]=result.pop("stationarity")
        persist_json(root/"spectra-blocks.json",dict(counts=native.block_counts.tolist(),
                     spectra=(native.block_spectra/native.block_counts[:,None]).tolist()))
        persist_json(root/"qualification.json",dict(schema="T78-qualification-v1",layer_a="PASS",
            checks={k:True for k in ("D1_D4","finite","cadence","resolution","balances","A2_A4","witnesses")},
            result=result,witnesses=publisher.witnesses,reference=guard.reference))
        files=[p.name for p in root.iterdir() if p.is_file() and not p.name.endswith(".partial")]
        try:
            archive_prefix(root,files,remote+"/terminal",min(deadline-3600,time.time()+7200),scratch)
            manifest_verified=box_manifest(remote,root)
        except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as error:
            persist_json(root/"hard-stop.json",dict(reason=str(error),phase="terminal archive"))
            raise
        sealed={key.rsplit("/",1)[1]:digest for key,digest in manifest_verified.items()
                if key.startswith("terminal/")}
        persist_json(root/"terminal-seals.json",dict(schema="T78-terminal-readback-v1",archive=remote+"/terminal",
                                                    objects=sealed))
        archive_batch(root,["terminal-seals.json"],remote+"/receipts",min(120,deadline-time.time()-3600))
    out=root/"scoring"
    result_path=score(root,out)
    archive_batch(out,["frozen-models.json",result_path.name],remote+"/scoring",min(600,deadline-time.time()))


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preparation",type=Path,default=HERE/"release-preparation.json")
    parser.add_argument("--authorization",type=Path)
    parser.add_argument("--authorization-sha256")
    parser.add_argument("--source",type=Path)
    parser.add_argument("--attempt",type=Path)
    parser.add_argument("--osmo",default="osmo")
    parser.add_argument("--execute",action="store_true")
    args=parser.parse_args(argv)
    try:
        manifest=preparation(args.preparation)
        if not args.execute:
            print(json.dumps(dict(preparation="verified",execution_authorized=False)))
            return
        approval,scheduler=authorization(args.authorization,args.authorization_sha256,args.preparation)
        require(args.source is not None and args.attempt is not None and not args.attempt.exists(),
                "pinned source and fresh private attempt path required")
        release,deadline,ram,pins=preflight(manifest,approval,scheduler,args.osmo,args.source)
        release.update(pd_authorization_sha256=args.authorization_sha256,
                       preparation_sha256=sha(args.preparation),scheduler=approval["scheduler"],
                       scheduler_evidence=scheduler)
        execute(args.attempt,args.source,release,manifest,deadline,ram,pins)
    except (Abort,OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as error:
        parser.exit(2,f"T78 refused or stopped: {error}\n")


if __name__=="__main__":
    main()
