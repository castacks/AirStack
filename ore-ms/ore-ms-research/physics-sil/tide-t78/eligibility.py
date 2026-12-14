"""T78-eligibility-v1 around the unchanged T76 scoring functions."""
import argparse
from dataclasses import asdict
from importlib.metadata import version
import json
import math
from pathlib import Path
import sys
import tarfile

import numpy as np

from execution import HERE, ROOT
from guards import CHECKPOINTS, require, sha
from screen import screen

sys.path.insert(0,str(ROOT/"tide-t76"))
import score_run as frozen
from scoring import development_uncertainty

VERSION = "T78-eligibility-v1"
SCORER_COMMIT = "c611e13a85a0f4ab7615891e438196d3965c5a3e"
SCORER_MANIFEST_SHA = "c008d74c3916045cbdd3efce28c940b97b56a2835a6d4bffcf599cabacf5b91d"


def verify_frozen_scorer():
    manifest = ROOT/"tide-t76/scoring-freeze.json"
    require(sha(manifest)==SCORER_MANIFEST_SHA,"frozen scorer manifest changed")
    for name,digest in json.loads(manifest.read_text()).items():
        require(sha(ROOT/name)==digest,f"frozen scorer input changed: {name}")


def pressure_pass(values):
    return all(math.isfinite(values[name]) and 0<=values[name]<=1e-8 for name in ("poisson","gradient"))


def sealed_roster(run):
    """Validate metadata and every serialized payload seal before tensor decoding."""
    require(not (run/"failure.json").exists() and not (run/"hard-stop.json").exists(),
            "hard numerical or operational failure")
    completion = frozen.receipt(run/"qualification.json")
    require(completion.get("schema")=="T78-qualification-v1" and completion.get("layer_a")=="PASS",
            "T78 numerical qualification required")
    required_checks = {"D1_D4","finite","cadence","resolution","balances","A2_A4","witnesses"}
    checks = completion.get("checks",{})
    require(set(checks)==required_checks and all(check is True for check in checks.values()),
            "incomplete or failed numerical qualification")
    qualification,opportunities = frozen.roster(run)
    require(len(opportunities)==1201,"incomplete native opportunity roster")
    result = qualification["result"]
    require(math.isfinite(result["a2_percent"]) and result["a2_percent"]>=99.5,
            "invalid A2 receipt")
    durable = frozen.receipt(run/"terminal-seals.json")
    launch = frozen.receipt(run/"launch.json")
    require(durable["schema"]=="T78-terminal-readback-v1" and
            durable["archive"]==launch["release"]["archive_remote"]+"/terminal",
            "terminal archive read-back receipt required")
    names = {"qualification.json","t0-durable.json","t0-receipt.json","equilibration.json",
             "native-journal.tar.gz","initial.json","launch.json"}
    frames = {event["file"]:event["sha256"] for _,event in opportunities}
    names.update(frames)
    checkpoints = {}
    for j in sorted(CHECKPOINTS):
        row,_ = opportunities[j]
        step = row["step"]
        ck = f"checkpoint{step:04}.pt"
        seal = f"checkpoint{step:04}.sha256"
        witness = f"witness{step:06}.json"
        names.update((ck,seal,witness))
        proof = frozen.receipt(run/witness)
        measured = proof["values"]
        require(proof["step"]==step and proof["t"]==row["t"] and
                measured==qualification["witnesses"][str(j)] and
                pressure_pass(measured["pressure"]),
                "checkpoint witness missing or mismatched")
        checkpoints[ck] = (run/seal).read_text().strip()
    names |= {"witness000000.json","spectra-blocks.json"}
    objects = durable["objects"]
    require(names<=set(objects),"incomplete sealed archive roster")
    require({p.name for p in run.glob("frame*.pt")}==set(frames) and
            {p.name for p in run.glob("checkpoint*.pt")}==set(checkpoints),
            "extra or missing native outputs")
    for name in names:
        file = run/name
        require(file.is_file() and not file.is_symlink() and sha(file)==objects[name],
                f"archive seal mismatch: {name}")
    require(all(objects[n]==h for n,h in (frames|checkpoints).items()),"frame or checkpoint digest mismatch")
    require(pressure_pass(frozen.receipt(run/"witness000000.json")),"invalid initial pressure witness")
    t0 = frozen.receipt(run/"t0-receipt.json")
    t0_durable = frozen.receipt(run/"t0-durable.json")
    require(t0["stage"]=="J0" and t0["step"]==opportunities[0][0]["step"]
            and t0["sha256"]==checkpoints[t0["checkpoint"]]==t0_durable["sha256"]
            and t0_durable["files"][t0["checkpoint"]]==t0["sha256"],"missing durable j=0 seal")
    journals = {p.name for p in run.glob("step*.json")}
    with tarfile.open(run/"native-journal.tar.gz") as bundle:
        seen = set()
        for item in bundle:
            require(item.isfile() and item.name in journals and item.name not in seen,
                    "invalid native journal archive member")
            require(bundle.extractfile(item).read()==(run/item.name).read_bytes(),
                    "archived native journal differs from scoring ledger")
            seen.add(item.name)
        require(seen==journals,"incomplete archived native journal")
    return qualification,opportunities


def score(run,out):
    verify_frozen_scorer()
    for library,expected in frozen.LOCK["versions"].items():
        require(version(library)==expected,f"scoring dependency changed: {library}")
    qualification,opp = sealed_roster(run)
    energy = np.array([[row["kinetic"],row["half_variance"]] for row,_ in opp])
    equilibrium = screen(energy)
    infer = equilibrium["disposition"]=="EQUIVALENT"
    z,y,x = frozen.anchors()
    ref = qualification["reference"]
    times = (np.array([row["t"] for row,_ in opp])-ref["t"])/ref["turnover"]
    out.mkdir(mode=0o700)
    first = frozen.zero_shot()
    cal = frozen.development(run,opp,times,z,y,x)
    reason = None
    try:
        second = cal.fit()
        dev = development_uncertainty(cal)
        coeff = cal.coeff.copy()
        coeff[:,:,0] -= second.dc
        power = frozen.t74.PARSEVAL*abs(coeff)**2
        fractions = [float(power[:,:,sl].sum()/power.sum()) for sl in frozen.t74.BANDS]
        del coeff,power
    except frozen.Unsupported as exc:
        reason = str(exc)
        second = dev = fractions = None
    frozen.save(out/"frozen-models.json",dict(Tier1=asdict(first),Tier2=asdict(second) if second else None,
                reference=ref,development_uncertainty=dev,development_failure=reason))
    del cal
    ids = np.arange(400,1201)
    # Holdout decoder starts after the development-only fit is on disk.
    lines = frozen.load_lines(run,opp,ids,z,y)
    args = (ids,times[ids],lines,z,x)
    k,h = energy[ids].T
    tier1 = frozen.assess(*args,first,k,h,infer)
    tier2 = (frozen.assess(*args,second,k,h,infer,dev=dev) if second else
             dict(decision=dict(disposition="INCONCLUSIVE",reasons=[reason])))
    verdicts = [v["decision"]["disposition"] for v in (tier1,tier2)]
    qualified = infer and verdicts==["PASS","PASS"]
    disposition = ("SUPPORTED" if qualified else
                   "NOT SUPPORTED" if infer and "FAIL" in verdicts else "INCONCLUSIVE")
    name = "results.json" if infer else "descriptive-results.json"
    frozen.save(out/name,dict(interface=VERSION,frozen_scorer=SCORER_COMMIT,
        mode="INFERENCE" if infer else "DESCRIPTIVE",equilibrium=equilibrium,
        qualified_replication=qualified,disposition=disposition,numerical=qualification["checks"],
        numerical_results=qualification["result"],Tier1=tier1,Tier2=tier2,
        development_band_fractions=fractions))
    return out/name


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    cli.add_argument("out",type=Path)
    args=cli.parse_args()
    print(score(args.run,args.out))
