"""Prepare or validate T78 release evidence separately from authorization."""
from datetime import datetime, timezone
import json
import re
import time
from xml.etree import ElementTree

from execution import HERE, ROOT, SEEDS
from eligibility import SCORER_MANIFEST_SHA, verify_frozen_scorer
from guards import is_digest, require, sha, transfer_budget, verify_source_files
from launch import command, live_gate, utc

MANIFEST_SCHEMA = "T78-release-preparation-v1"
WORKFLOW_372 = "airstack-dev-372"
WORKFLOW_372_UUID = "cceca84f4f1b49468db9916bef230210"
DEVICE_372_UUID = "GPU-17194e29-090d-757c-9af0-2b3687c5fee8"
LEASE_372 = "2026-12-15T16:30:42.422116+00:00"
LATEST_ENTRY_372 = "2026-12-15T01:30:42+00:00"
HTTP_403_RECEIPT = {
    "path":"../tide-t75c/README.md",
    "sha256":"67443e0fa6787248240dc6fc1199fa2b95a24e28e159632d953da04b3ca4735f",
}
SHARED = ("tide-t75d/guards.py","tide-t75d/native.py","tide-t75d/publication.py",
          "tide-t75e/launch.py","tide-t75e/witness.py","tide-t76/finish_attempt.py")


def checked(root,pin):
    path=(root/pin["path"]).resolve()
    require(path.is_relative_to(ROOT.parent) and sha(path)==pin["sha256"],"release artifact pin mismatch")
    return path


def check_seed_indexes(path):
    receipt=json.loads(path.read_text())
    require(tuple(receipt["target"])==SEEDS and receipt["scope"]=="available execution and Box indexes",
            "wrong seed nonuse receipt")
    for key in ("execution","archive"):
        runs=receipt[key]
        require(runs and any(r["id"].startswith("T76") for r in runs),"incomplete seed index")
        for row in runs:
            require(len(row["seeds"])==3 and all(type(n) is int for n in row["seeds"])
                    and set(SEEDS).isdisjoint(row["seeds"]),f"seed collision: {row['id']}")
    require(set(SEEDS).isdisjoint(receipt["excluded_campaign_indices"]),"campaign seed collision")


def preparation(path):
    manifest=json.loads(path.read_text())
    require(manifest["schema"]==MANIFEST_SCHEMA and manifest["execution_authorized"] is False
            and manifest["scorer_manifest_sha256"]==SCORER_MANIFEST_SHA
            and tuple(manifest["seeds"])==SEEDS,"invalid preparation manifest")
    plan=manifest["plan"]
    require(plan==dict(spinup=60,frames=1201,checkpoint_indices=list(range(0,1201,200)),
                spinup_seconds=14400,spinup_steps=30000,compute_seconds=43200,
                compute_steps=120000,readback_seconds=7200,margin_seconds=3600,
                scratch_bytes=110_000_000_000,archive_bytes=100_000_000_000),
            "frozen T78 attempt budget or roster changed")
    remote=manifest["archive_remote"]
    require(re.fullmatch(r"ore_ms:ore-ms/ore-ms-research/T78-[A-Za-z0-9]+",remote),"unsafe T78 destination")
    mandatory={"execution.py","eligibility.py","release_gate.py","launch_t78.py","screen.py",
               "PROTOCOL.md","freeze.json","solver-design.yaml","test_release.py","test_eligibility.py","test_execution.py"}
    require(set(manifest["implementation"])==mandatory,"incomplete T78 implementation pins")
    for name,digest in manifest["implementation"].items():
        require(sha(HERE/name)==digest,f"release implementation changed: {name}")
    require(set(manifest["shared_implementation"])==set(SHARED),"incomplete inherited implementation pins")
    for name,digest in manifest["shared_implementation"].items():
        require(sha(ROOT/name)==digest,f"inherited implementation changed: {name}")
    freeze=json.loads((HERE/"freeze.json").read_text())
    for name,digest in freeze["sha256"].items():
        require(sha(ROOT/name)==digest,f"frozen T78 input changed: {name}")
    verify_frozen_scorer()
    check_seed_indexes(checked(HERE,manifest["seed_nonuse"]))
    checked(HERE,manifest["allocation_review"])
    receipts=manifest["unchanged_receipts"]
    for entry in receipts.values():
        checked(HERE,entry)
    transport=json.loads(checked(HERE,receipts["transport"]).read_text())
    transfer_budget(transport["upload_bps"],transport["verified_readback_bps"],
                    transport["seconds_per_object"],transport["retry_seconds"],max(1240,transport["objects"]))
    d=json.loads(checked(HERE,receipts["d1_d4"]).read_text())
    require(all(d[f"D{i}_pass"] is True for i in range(1,5)),"D1–D4 receipt")
    return manifest


def authorization(path,digest,manifest_path):
    require(path is not None and is_digest(digest) and sha(path)==digest,"separate PD authorization required")
    proof=json.loads(path.read_text())
    require(proof.get("schema")=="T78-PD-release-v1" and proof.get("decision")=="AUTHORIZE_T78_ONE_ATTEMPT"
            and proof.get("authority")=="Program Director"
            and proof.get("preparation_sha256")==sha(manifest_path)
            and utc(proof["expires_utc"])>datetime.now(timezone.utc),"invalid or expired T78 PD release")
    scheduler=json.loads(checked(HERE,proof["scheduler"]).read_text())
    require(scheduler.get("workflow_uuid")==proof["workflow_uuid"] and scheduler.get("uuid")==proof["device_uuid"]
            and scheduler.get("device_model")=="RTX PRO 5000 Blackwell" and
            proof["workflow"] and proof["device_uuid"].startswith("GPU-") and
            utc(scheduler["valid_until"]).timestamp()-time.time()>=54_000,
            "scheduler UUID attribution and exclusivity required")
    if scheduler.get("disposition")=="PD_EXCEPTION":
        require(scheduler.get("schema")=="T78-scheduler-exception-v1"
                and scheduler.get("authority")=="Program Director"
                and scheduler.get("scope")=="T78_scheduler_exclusivity_verification_only"
                and scheduler.get("exclusive") is False and scheduler.get("api_status")==403
                and scheduler.get("requires_workflow_gpu_and_no_competitors") is True
                and (proof["workflow"],proof["workflow_uuid"],proof["device_uuid"])==
                    (WORKFLOW_372,WORKFLOW_372_UUID,DEVICE_372_UUID)
                and proof["workflow_deadline_utc"]==scheduler["valid_until"]==LEASE_372
                and utc(proof["expires_utc"])<=utc(LATEST_ENTRY_372)
                and scheduler.get("historical_http_403")==HTTP_403_RECEIPT,
                "T78 scheduler exception absent or out of scope")
        checked(HERE,HTTP_403_RECEIPT)
    else:
        require(scheduler.get("disposition")=="PASS" and scheduler.get("exclusive") is True,
                "scheduler UUID attribution and exclusivity required")
    return proof,scheduler


def no_competing_gpu_processes(device, own_pid=None):
    # Include graphics clients such as Kit, which the compute-only query omits.
    tree=ElementTree.fromstring(command("nvidia-smi","-q","-x"))
    devices=tree.findall("gpu")
    require(len(devices)==1 and devices[0].findtext("uuid")==device
            and devices[0].find("processes") is not None,"GPU process attribution unavailable")
    processes=devices[0].findall("processes/process_info")
    require(all(row.findtext("pid")==str(own_pid) for row in processes),"competing GPU process")


def preflight(manifest,approval,scheduler,osmo,source):
    bound={k:approval[k] for k in ("workflow","workflow_uuid","device_uuid","workflow_deadline_utc")}
    bound["archive_remote"]=manifest["archive_remote"]
    deadline,ram=live_gate(osmo,bound,dict(working_set_headroom_bytes=manifest["working_set_headroom_bytes"]),
                           scheduler=scheduler)
    require(deadline==utc(bound["workflow_deadline_utc"]).timestamp(),"workflow expiry differs from PD release")
    no_competing_gpu_processes(bound["device_uuid"])
    index=json.loads(checked(HERE,manifest["seed_nonuse"]).read_text())
    listing=set(command("rclone","lsf",index["archive_parent"]).splitlines())
    destination=bound["archive_remote"].rsplit("/",1)[1]
    require(not ({destination,destination+"/"} & listing),"attempt archive already exists")
    # Entries added since review can contain previously unindexed seed uses.
    require(listing<=set(index["archive_listing"]),"refresh seed nonuse for new Box entries")
    require(utc(scheduler["valid_until"]).timestamp()>=time.time()+54_000,"scheduler evidence lifetime")
    pins=verify_source_files(ROOT,source) | {
        "tide-t78/solver-design.yaml":manifest["implementation"]["solver-design.yaml"],
        "tide-t78/PROTOCOL.md":manifest["implementation"]["PROTOCOL.md"],
        "tide-t76/scoring-freeze.json":manifest["scorer_manifest_sha256"],
    }
    # Honor the evidence validity horizon even if OSMO's lease extends beyond it.
    return bound,min(deadline,utc(scheduler["valid_until"]).timestamp()),ram,pins
