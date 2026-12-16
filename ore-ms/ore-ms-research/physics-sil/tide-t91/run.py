"""T91 executes the independent current-image and atmospheric branches."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

from projection_adapter import DOMAIN, HERE, ROOT, raster

M09 = ROOT/"m09"
M10 = ROOT/"m10"
T54 = M10/"forecast-consumer"
T08 = HERE.parent/"predictive-interface/contract.py"
T90 = HERE.parent/"tide-t90"
MODES = ("RGB","LWIR")
CLOCK = "t91-synthetic-epoch"


def canonical(value):
    return json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()


def sha(payload):
    return hashlib.sha256(payload).hexdigest()


def digest(path):
    return sha(path.read_bytes())


def read(path):
    return json.loads(path.read_bytes())


def write(path,value):
    path.write_bytes(canonical(value))


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def table(path, records):
    with path.open("w",newline="") as file:
        writer = csv.DictWriter(file,tuple(records[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def cli(script,*args,code=0):
    proc = subprocess.run([sys.executable,"-B",str(script),*map(str,args)],capture_output=True)
    if proc.returncode != code or proc.stderr:
        raise RuntimeError((script.name,proc.returncode,proc.stderr.decode()))
    return proc.stdout


def forecast(out):
    source = T90/"issue.json"
    original = read(source)
    issue = original | {"id":"t91-fixed-001"}
    write(out/"issue.json",issue)
    cli(T90/"conditioning.py","--provider",issue["domain"],out/"issue.json",out/"posterior.json")
    assert (out/"posterior.json").read_bytes() == (T90/"posterior.json").read_bytes()
    result = read(out/"posterior.json")
    assert result["status"] == "conditioned"
    return issue, {"ess":result["conditioning_ess"],"status":result["status"],
                   "posterior_sha256":digest(out/"posterior.json"),
                   "support":issue["support"],"target_ns":issue["cutoff_ns"]+2_000_000_000,
                   "valid_for_t90_model":True,"eligible_t08_payload":False,
                   "publication_reason":"unqualified_nominal_t08_provider_and_spectral_mapping",
                   "arrival_ns":None}


def m09(out,issue):
    checkpoint = M09/"checkpoints/physics-768-901.json"
    folder = out/"checkpoint"
    folder.mkdir()
    target = folder/checkpoint.name
    target.write_bytes(checkpoint.read_bytes())
    positive, = rows(T54/"fixtures/m08-issues.csv")
    cases = [dict(positive, split="holdout"), dict(zip(positive,(
        "domain_unknown",issue["id"],"holdout",*issue["codes"]),strict=True))]
    table(out/"m09-input.csv",cases)
    cli(M09/"infer.py",out/"m09-input.csv",folder,out/"m09.csv")
    scores = rows(out/"m09.csv")
    guard, = [row for row in scores if row["case"]=="domain_unknown"]
    matched = [row for row in scores if row["case"]=="matched"]
    assert guard["status"]=="abstain" and guard["flags"]=="domain_unknown"
    assert len(matched)==3 and all(row["status"]=="issued" and len(json.loads(row["location"]))==5
                                  for row in matched)
    assert all(len(json.loads(row["scale"]))==5 for row in matched)
    params = read(checkpoint)["parameters"]
    return {"sha256":digest(checkpoint),"guard":guard,
            "matched_shapes":[[len(json.loads(r["location"])),len(json.loads(r["scale"]))] for r in matched],
            "parameter_shapes":[list(np.array(leaf).shape) for leaf in params],
            "matched_receipt_sha256":digest(out/"m09.csv"),
            "candidate_head":False,"candidate_checkpoint_created":False,
            "output_kind":"horizon-wise atmospheric marginal parameters"}


def current(out,domain):
    source,stage = out/"raster",out/"stage"
    source.mkdir()
    stage.mkdir()
    codes,masks,truth,native,frames = [],[],[],[],[]
    center_ranges = []
    for idx,seed in enumerate((9101,9102)):
        present = idx == 0
        code,mask,raw,first,length = raster(seed,present,domain=domain)
        expected = np.zeros(first.shape,dtype=bool)
        if present:
            expected[11:14,15:18] = True
        assert np.array_equal(first=="target",expected)
        assert abs(length[12,16]-(10 if present else 12)) < 1e-9
        codes.append(code)
        masks.append(mask)
        native.append(raw)
        truth.append(expected)
        center_ranges.append(float(length[12,16]))
        frames.append({"id":idx,"split":"holdout","rgb_ms":1995,"lwir_ms":1995,
                       "registration_valid":1,"range_m":"","material_qualified":0})
    np.save(source/"codes.npy",codes,allow_pickle=False)
    np.save(source/"masks.npy",masks,allow_pickle=False)
    np.save(out/"native.npy",native,allow_pickle=False)
    np.save(out/"truth.npy",truth,allow_pickle=False)
    table(source/"frames.csv",frames)
    cli(M10/"preflight/baseline.py",source,out/"frontends.csv")
    frontends = rows(out/"frontends.csv")
    candidates = [row for row in frontends if row["arm"] in ("B01","B02")]
    table(stage/"candidates.csv",candidates)
    for name in ("frames.csv","masks.npy"):
        (stage/name).write_bytes((source/name).read_bytes())
    deployment = M10/"experiment/evidence/deployment.json"
    state = read(deployment)
    write(out/"proposal-model.json",state["model"])
    cli(M10/"experiment/isolate.py",stage,out/"proposal-model.json",out/"proposals.csv",
        "--deny-read",out/"truth.npy")
    proposals = [row for row in rows(out/"proposals.csv") if row["arm"]=="A01"]
    bins = read(M10/"experiment/protocol.json")["bins"]
    bin_index = min(int(float(proposals[0]["score"])*bins),bins-1) if proposals[0]["x"] else None
    bin_prob = state["qualification"]["A01"]["mapping"][bin_index] if bin_index is not None else None
    cli(M10/"experiment/isolate.py",stage,deployment,out/"a01.csv",
        "--issue","--deny-read",out/"truth.npy")
    decisions = [r for r in rows(out/"a01.csv") if r["arm"]=="A01"]
    baseline, negative = decisions
    table(out/"primary-a01.csv",[baseline])
    error = None
    if baseline["status"] == "issue":
        error = float(np.hypot(float(baseline["x"])-16,float(baseline["y"])-12))
    matches = [r for r in candidates if r["id"]=="0" and r["x"] and
               np.hypot(float(r["x"])-16,float(r["y"])-12) <= 1e-12]
    return {"a01":decisions,"frontends":frontends,"a01_prequalification":proposals,
            "matched_center_frontends": [r["arm"] for r in matches],
            "primary_a01_bin":bin_index,"primary_a01_bin_probability":bin_prob,"center_range_m":center_ranges,
            "independent_target_hits":[int(array.sum()) for array in truth],
            "primary_error_px":error,"independent_correctness":[error is not None and error<=1.,
                                                                 negative["status"]=="abstain"],
            "common_ray_binding":error is not None and error<=1e-12 and len(matches)==2,
            "scorer_read_denied":True,"codes_sha256":digest(source/"codes.npy"),
            "masks_sha256":digest(source/"masks.npy"),"truth_sha256":digest(out/"truth.npy"),
            "baseline_sha256":digest(out/"primary-a01.csv"),
            "deployment_sha256":digest(M10/"experiment/evidence/deployment.json")}, codes[0]


def context(out,issue,current_result,codes):
    paths, inputs = {}, []
    for modality,channels in (("RGB",slice(0,3)),("LWIR",slice(3,None))):
        transform = {"sensor":modality,"world_frame":"receiver",
                     "rotation":[[0,0,1],[1,0,0],[0,1,0]],"origin_m":[0,0,0]}
        write(out/f"{modality}-transform.json",transform)
        paths[modality] = {"id":f"{modality}-target-10m","modality":modality,
                           "world_frame":"receiver","origin_m":[0,0,0],"end_m":[10,0,0],
                           "transform_sha256":sha(canonical(transform))}
        payload = out/f"{modality}-issue.npy"
        np.save(payload,np.array(issue["codes"],dtype=np.uint16)[channels],allow_pickle=False)
        observation = {"id":f"issue-{modality}","realization_id":issue["id"],"clock_id":CLOCK,
                       "modality":modality,"frame_id":f"{modality}.optical",
                       "start_ns":991000000 if modality=="RGB" else 995000000,
                       "end_ns":issue["end_ns"],"available_ns":issue["available_ns"],
                       "payload_sha256":digest(payload)}
        binding = {"path":paths[modality],"observation":observation,"pixel":[16,12]}
        write(out/f"{modality}-issue-binding.json",binding)
        inputs.append({"observation":observation,"path_sha256":sha(canonical(paths[modality])),
                       "bound_ns":issue["available_ns"],"association_sha256":sha(canonical(binding))})
    target = out/"target-RGB.npy"
    np.save(target,codes[...,:3],allow_pickle=False)
    observation = {"id":"target-RGB","realization_id":issue["id"],"clock_id":CLOCK,
                   "modality":"RGB","frame_id":"RGB.optical","start_ns":2996000000,
                   "end_ns":3000000000,"available_ns":3003000000,"payload_sha256":digest(target)}
    candidate = current_result["a01"][0]
    path = paths["RGB"] if current_result["common_ray_binding"] else None
    association = None
    if path is not None:
        association = {"candidate_id":candidate["id"],"observation_sha256":sha(canonical(observation)),
                       "path_sha256":sha(canonical(path)),"registered_ns":970000000,
                       "bound_ns":3005000000,"evidence_sha256":current_result["baseline_sha256"]}
    policy = {"schema":"m11-sil-t08.v1","clock_id":CLOCK,"world_frame":"receiver",
              "sensor_frames":{m:f"{m}.optical" for m in MODES},
              "path_digests":{m:sha(canonical(paths[m])) for m in MODES},
              "model_sha256":digest(ROOT/"m08/PACKAGE_SHA256SUMS.txt"),
              "config_sha256":digest(ROOT/"m08/config.json"),
              "max_issue_age_ns":2100000000,"max_observation_age_ns":20000000,
              "max_issue_input_age_ns":20000000}
    receipt = {"schema":"m11-sil-t08.v1","clock_id":CLOCK,"decision_ns":3005000000,
               "candidate_id":candidate["id"],"observation":observation,"path":path,
               "association":association,"issue":{"id":"t91-issue","time_ns":issue["cutoff_ns"],
                                                    "inputs":inputs},"arrival":None}
    write(out/"policy.json",policy)
    write(out/"decision.json",receipt)
    result = json.loads(cli(T08,out/"policy.json",out/"decision.json"))
    assert result["status"] == "UNAVAILABLE"
    assert result["reason"] == ("missing_forecast" if path else "missing_candidate_path")
    return {"policy":policy,"decision":receipt,"admission":result}


def fallback(out):
    controls = {}
    fixture = T54/"fixtures"
    # Invalid path is an independent nominal-policy control, not the T91 forecast.
    invalid = read(fixture/"forecast.json")
    invalid["path_sha256"] = "0"*64
    write(out/"invalid-forecast.json",invalid)
    decision = read(fixture/"receipt.json")
    decision["arrival"]["forecast_sha256"] = digest(out/"invalid-forecast.json")
    write(out/"invalid-receipt.json",decision)
    verdict = json.loads(cli(T08,fixture/"policy.json",out/"invalid-receipt.json",
                             out/"invalid-forecast.json",code=2))
    assert verdict["reason"]=="forecast_path"
    for name,baseline,flags,reason in (
        ("disabled",out/"primary-a01.csv",[],"disabled"),
        ("missing",out/"primary-a01.csv",["--enable-test-gate"],"missing_forecast"),
        ("invalid",fixture/"101.csv",["--enable-test-gate","--binding",fixture/"binding.json",
         "--policy",fixture/"policy.json","--receipt",out/"invalid-receipt.json",
         "--forecast",out/"invalid-forecast.json"],"forecast_path")):
        decision_path,audit_path = out/f"{name}.csv",out/f"{name}.json"
        cli(T54/"consume.py",baseline,decision_path,audit_path,*flags)
        audit = read(audit_path)
        assert decision_path.read_bytes()==baseline.read_bytes() and audit["reason"]==reason
        controls[name] = {"audit":audit,"baseline_byte_parity":True}
    return controls | {"invalid_control_t08":verdict}


def main(out,domain):
    if domain != DOMAIN:
        raise ValueError("explicit T87 PF1 software domain required")
    out.mkdir()
    events = {"started":time.monotonic_ns()}
    issue,posterior = forecast(out)
    events["posterior_available"] = time.monotonic_ns()
    checkpoint = m09(out,issue)
    events["before_candidate_generation"] = time.monotonic_ns()
    perception,codes = current(out,domain)
    events["current_decision_available"] = time.monotonic_ns()
    t08 = context(out,issue,perception,codes)
    controls = fallback(out)
    (out/"receipt.json").write_text(json.dumps({
        "schema":"ore-ms.t91.receipt.v1","baseline":"7c075e64fe300edc89c3578124123d31e169d431",
        "protocol_sha256":digest(HERE/"PROTOCOL.md"),"issue":issue,"conditioned_forecast":posterior,
        "checkpoint":checkpoint,"pf1_software_domain":domain,"current_perception":perception,
        "t08":t08,"t54":controls,"disposition":"C"},indent=2,allow_nan=False)+"\n")
    write(out/"software-events.json",events)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain",required=True,choices=[DOMAIN])
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    main(args.output,args.domain)
