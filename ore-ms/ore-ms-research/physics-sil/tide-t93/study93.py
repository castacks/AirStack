"""T93 T90-specific admission and gated paired synthetic evaluation."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
sys.path[:0] = [str(HERE.parent/"tide-t92"),str(HERE.parent/"tide-t90")]
from study import stage, execute_a01
from run import ROOT, T08, T54, canonical, cli, context, digest, read, sha, table, write
from conditioning import CONFIG, bank, condition
from likelihood import t87
from evaluation import STRATA, dynamic, optical_preflight, render, summarize

T90 = HERE.parent/"tide-t90"
T92 = HERE.parent/"tide-t92"
TEMPLATE = read(T90/"issue.json")
NOMINAL = read(T92/"admission.json")["t08"]["policy"]
DEPLOYMENT = T92/"deployment.json"
PRODUCER_PATHS = [
    "m08/PACKAGE_SHA256SUMS.txt","m08/config.json","physics-sil/tide-t90/conditioning.py",
    "physics-sil/tide-t90/likelihood.py","physics-sil/tide-t87/observation.py",
    "physics-sil/tide-t87/parameters.json","physics-sil/tide-t87/water.csv",
    "physics-sil/tide-t88/adapter.py","physics-sil/tide-t89/qualify.py",
    "physics-sil/tide-t93/study93.py",
]


def authorization():
    ext=t87.cross_sections([.55,11.],t87.FOG["median_radius_um"][1],
                            t87.FIX["gauss_order_log_radius"])[0]
    ratios=(ext/ext[0]).tolist()
    t90_check=read(T90/"receipt.json")["t87_scenario_direct_transmission_p05_p50_p95"]
    original=read(T90/"posterior.json")["burden_samples"]
    np.testing.assert_allclose(np.quantile(np.exp(-.24*np.array(original)[...,None]*ratios),
                                          [.05,.5,.95],axis=1),t90_check,rtol=0,atol=1e-14)
    producer={path:digest(ROOT/path) for path in PRODUCER_PATHS}
    config={"domain":TEMPLATE["domain"],"support":TEMPLATE["support"],"horizon_ns":2_000_000_000,
            "concentration_multiplier":1,"extinction_per_unit_burden_550_m_inv":.024,
            "spectral_bands_nm":[550,11000],"spectral_extinction_ratios":ratios,
            "quantity":"direct_transmission","unit":"1",
            "representation":"empirical_equal_weight","scope":"conditional_state_process_fixed_parameters",
            "samples":128,"minimum_ess":24,"method":"joint","default_enabled":False}
    policy=NOMINAL | {"model_sha256":sha(canonical(producer)),"config_sha256":sha(canonical(config))}
    return {"producer_manifest":producer,"mapping_and_support":config,"policy":policy}


def issue_bindings(out, issue):
    template=read(T92/"admission.json")["t08"]["decision"]["issue"]
    bound=deepcopy(template)
    for entry,ch in zip(bound["inputs"],(slice(0,3),slice(3,None)),strict=True):
        obs=entry["observation"]
        obs["realization_id"]=issue["id"]
        file=out/f"{obs['modality']}-issue.npy"
        np.save(file,np.array(issue["codes"],dtype=np.uint16)[ch],allow_pickle=False)
        obs["payload_sha256"]=digest(file)
        mode=obs["modality"]
        path={"id":f"{mode}-target-10m","modality":mode,"world_frame":"receiver",
              "origin_m":[0,0,0],"end_m":[10,0,0],"transform_sha256":sha(canonical(
                  {"sensor":mode,"world_frame":"receiver",
                   "rotation":[[0,0,1],[1,0,0],[0,1,0]],"origin_m":[0,0,0]}))}
        binding={"path":path,"observation":obs,"pixel":[16,12]}
        write(out/f"{mode}-preissue-binding.json",binding)
        entry["association_sha256"]=sha(canonical(binding))
    return bound


def envelope(auth,issue,bound,posterior,emitted):
    config=auth["mapping_and_support"]
    assert (issue["domain"],issue["support"])==(config["domain"],config["support"])
    assert posterior["status"]=="conditioned" and posterior["reason"]==""
    assert len(posterior["burden_samples"][1])==128
    samples=[math.exp(-.24*b) for b in posterior["burden_samples"][1]]
    # Check the monochromatic spectral conversion against frozen T87 transport.
    band=t87.Band(np.array([.55]),np.array([1.]),np.array([1.]),np.array([0.]))
    ref=t87.attenuation(band,10.,np.array(posterior["burden_samples"][1]),.024)[0].ravel()
    np.testing.assert_allclose(samples,ref,rtol=0,atol=2e-15)
    policy=auth["policy"]
    return {"schema":policy["schema"],"clock_id":policy["clock_id"],"realization_id":issue["id"],
            "modality":"RGB","path_sha256":policy["path_digests"]["RGB"],"issue_id":bound["id"],
            "issue_ns":issue["cutoff_ns"],"emitted_ns":emitted,"horizon_ns":2_000_000_000,
            "target_ns":3_000_000_000,"model_sha256":policy["model_sha256"],
            "config_sha256":policy["config_sha256"],
            "input_sha256":[sha(canonical(x)) for x in bound["inputs"]],"method":"joint",
            "source_row_sha256":sha(canonical(posterior)),"source_flags":[],
            "status":"conditioned","ess":posterior["conditioning_ess"],
            "distribution":{k:config[k] for k in ("quantity","unit","scope","representation")} |
            {"band_nm":550,"samples":samples}}


def admission(out,policy,receipt,forecast=None,*,code=0):
    write(out/"t08-policy.json",policy)
    write(out/"t08-decision.json",receipt)
    return json.loads(cli(T08,out/"t08-policy.json",out/"t08-decision.json",
                          *([forecast] if forecast else []),code=code))


def t54(out,baseline,policy,decision,payload,*,enabled=True):
    # T54 independently revalidates T08 before it can change a decision.
    binding={"schema":"m11-sil-t54.binding.v1","baseline_sha256":digest(baseline),
             "policy_sha256":digest(out/"t08-policy.json"),
             "candidate_identity_sha256":sha(canonical(
                 {k:decision[k] for k in ("candidate_id","clock_id","decision_ns","observation","path","association")}))}
    write(out/"binding.json",binding)
    cli(T54/"consume.py",baseline,out/"p1.csv",out/"t54.json",
        *(["--enable-test-gate"] if enabled else []),"--binding",out/"binding.json",
        "--policy",out/"t08-policy.json","--receipt",out/"t08-decision.json",
        "--forecast",payload)
    return read(out/"t54.json") | {"byte_parity":baseline.read_bytes()==(out/"p1.csv").read_bytes()}


def observed_trial(out,auth,issue,label,seed):
    out.mkdir()
    bound=issue_bindings(out,issue)
    write(out/"issue.json",issue)
    epoch=time.monotonic_ns()
    payload=out/"forecast.json"
    witness=subprocess.Popen([sys.executable,"-B",str(HERE/"witness.py"),
                              str(payload),str(out/"witness.json"),str(epoch)])
    try:
        posterior=condition(issue)
        write(out/"conditioned.json",posterior)
        # Measure the handoff on the same clock used by the independent receiver.
        emitted=time.monotonic_ns()
        forecast=envelope(auth,issue,bound,posterior,1_000_000_000+emitted-epoch)
        pending=out/"publication.pending"
        write(pending,forecast)
        pending.replace(payload)
        if witness.wait(timeout=3)!=0:
            raise RuntimeError("forecast delivery not witnessed in time")
    finally:
        if witness.poll() is None:
            witness.terminate()
            witness.wait()
    received=read(out/"witness.json")
    exposure_epoch=epoch+2_000_000_000
    time.sleep(max(0,(exposure_epoch-time.monotonic_ns())/1e9))
    acquired=time.monotonic_ns()
    work=out/"current"
    _,front,proposals,codes=stage(work,"holdout",[(label,seed)])
    row,=execute_a01(work,DEPLOYMENT,"a01.csv")
    table(out/"p0.csv",[row])
    center=row["status"]=="issue" and row["x"]=="16.0" and row["y"]=="12.0"
    center_frontends=[p for p in front if p["arm"] in ("B01","B02") and
                     p["x"]=="16.0" and p["y"]=="12.0"]
    ret=context(out,issue,{"a01":[row],"common_ray_binding":center and len(center_frontends)==2,
                           "baseline_sha256":digest(out/"p0.csv")},codes[0])
    decision=ret["decision"]
    assert decision["issue"]==bound
    decision["arrival"]={k:received[k] for k in ("received_ns","forecast_sha256")}
    record=admission(out,auth["policy"],decision,payload,code=0 if center else 2)
    audit=t54(out,out/"p0.csv",auth["policy"],decision,payload)
    # Verify actual software ordering separately from simulator observation times.
    times={"issue_monotonic_ns":epoch,"producer_monotonic_ns":emitted,
           "receiver_monotonic_ns":received["software_received_ns"],
           "observation_generated_after_monotonic_ns":acquired}
    assert epoch<=emitted<=times["receiver_monotonic_ns"]<exposure_epoch<=acquired
    write(out/"software-events.json",times)
    return {"decision":decision,"forecast":forecast,"p0_row":row,"proposal":proposals[0],
            "admission":record,"t54":audit,"software_times":times}


def controls(out,auth,primary):
    decision=primary["decision"]
    payload=out/"primary/forecast.json"
    result={}
    for label,mutated,policy,reason in (
        ("nominal",{},NOMINAL,"forecast_producer"),
        ("wrong_producer",{"model_sha256":"0"*64},auth["policy"],"forecast_producer"),
        ("wrong_mapping",{"config_sha256":"0"*64},auth["policy"],"forecast_producer"),
        ("wrong_path",{"path_sha256":"0"*64},auth["policy"],"forecast_path")):
        case=out/label
        case.mkdir()
        proposed=primary["forecast"] | mutated
        data=case/"forecast.json"
        write(data,proposed)
        amended=deepcopy(decision)
        amended["arrival"]["forecast_sha256"]=digest(data)
        verdict=admission(case,policy,amended,data,code=2)
        audit=t54(case,out/"primary/p0.csv",policy,amended,data)
        assert verdict["reason"]==reason and audit["byte_parity"] and audit["reason"]==reason
        result[label]={"admission":verdict,"t54":audit}
    for label,arrival,expected in (("missing",None,"missing_forecast"),
         ("late",{**decision["arrival"],"received_ns":decision["observation"]["start_ns"]},
          "arrival_not_before_target_exposure"),
         ("disabled",decision["arrival"],"disabled")):
        case=out/label
        case.mkdir()
        record=decision | {"arrival":arrival}
        verdict=admission(case,auth["policy"],record,payload if arrival is not None else None)
        if label=="missing":
            cli(T54/"consume.py",out/"primary/p0.csv",case/"p1.csv",case/"t54.json","--enable-test-gate")
            audit=read(case/"t54.json") | {"byte_parity":(case/"p1.csv").read_bytes()==(out/"primary/p0.csv").read_bytes()}
        else:
            audit=t54(case,out/"primary/p0.csv",auth["policy"],record,payload,enabled=label!="disabled")
        assert audit["reason"]==expected and audit["byte_parity"]
        result[label]={"admission":verdict,"t54":audit}
    return result


def evaluate(out,auth,preflight):
    reports={}
    all_dynamic, all_anchors = [],[]
    for index,(name,multiplier,hidden) in enumerate(STRATA):
        check=preflight[name]
        records,anchors=[],[]
        if check["supported"]:
            records=[dynamic(index,i,TEMPLATE) for i in range(12)]
        if check["supported"] and multiplier==1:
            for i in range(8):
                current_seed=97_000_00+100*index+i
                issue_seed=96_000_00+100*index+i
                issue_codes,_=render(.5,.024,False,issue_seed)
                issue=TEMPLATE | {"id":f"t93-anchor-{index}-{i}","codes":issue_codes[12,16].tolist()}
                trial=observed_trial(out/f"anchor-{index}-{i}",auth,issue,
                                     "hidden" if hidden else "present",current_seed)
                p0=trial["p0_row"]
                error=math.hypot(float(p0["x"])-16,float(p0["y"])-12) if p0["status"]=="issue" else None
                anchors.append({"issue_seed":issue_seed,"current_seed":current_seed,"visible_target":not hidden,
                    "domain_qualified":True,"forecast_status":"conditioned","ess":trial["forecast"]["ess"],
                    "admitted":trial["admission"]["status"]=="ADMITTED",
                    "admission_reason":trial["admission"]["reason"],"t54_action":trial["t54"]["action"],
                    "p0":error,"p1":None if trial["t54"]["action"]=="withheld" else error})
        reports[name]={"planned_histories":12,"optical_preflight":check,"histories":records,
                       "independent_history_results":summarize(records),"fixed_electronic_controls":anchors,
                       "electronic_control_results":summarize(anchors)}
        all_dynamic+=records
        all_anchors+=anchors
    return {"strata":reports,"overall_histories":summarize(all_dynamic),
            "overall_electronic_controls":summarize(all_anchors),"p2":"ineligible_not_joint_conditioned_T08_method",
            "disposition":"C","observed_paired_benefit":False,
            "observation_domain":"T92 mapping retained only on its fixed scene templates"}


def main(out):
    out.mkdir()
    auth=authorization()
    bank(CONFIG["tau_s"],CONFIG["sigma"])
    preflight={name:optical_preflight(multiplier,hidden) for name,multiplier,hidden in STRATA}
    write(out/"authorization.json",auth)
    write(out/"optical-preflight.json",preflight)
    primary=observed_trial(out/"primary",auth,TEMPLATE | {"id":"t93-primary"},"present",9101)
    summary={"primary":primary,"protocol_sha256":digest(HERE/"PROTOCOL.md")}
    if primary["admission"]["status"]=="ADMITTED":
        summary["controls"]=controls(out,auth,primary)
        evaluation=evaluate(out,auth,preflight)
    else:
        evaluation={"disposition":"D","reason":"primary_admission_failed","strata":preflight}
    (out/"admission.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    (out/"evaluation.json").write_text(json.dumps(evaluation,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enable-t90-t08",action="store_true",required=True)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
