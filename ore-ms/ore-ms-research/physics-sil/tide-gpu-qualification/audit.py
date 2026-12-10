"""Independently recheck GPU provenance, numeric receipts, and checkpoint continuation."""
import argparse
import csv
import dataclasses
from hashlib import file_digest
from importlib.metadata import version
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree
from zipfile import ZipFile

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
LOCK = json.loads((HERE/"verification.json").read_text())


def require(condition, label):
    if not condition:
        raise ValueError(label)


def read(path):
    return json.loads(path.read_text())


def sha(path):
    with path.open("rb") as f:
        return file_digest(f,"sha256").hexdigest()


def check_fixture_replay(source, checkpoint, frame, stop):
    sys.path.insert(0,str(source))
    from physics_ext.config_ext import load_ext_config
    from physics_ext.scalar import ScalarTransport
    from solver.grids import SpectralGrid
    from solver.operators import pressure_hat
    from solver.solver import PseudoSpectralSolver

    cfg,_,scalar,_ = load_ext_config(source/"experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml")
    n=cfg.solver.N
    with torch.cuda.device(0):
        g=SpectralGrid(n,"cuda","fp64")
        velocity=PseudoSpectralSolver(dataclasses.replace(cfg.solver,forcing=dataclasses.replace(
            cfg.solver.forcing,ou_seed=checkpoint["ancestry"]["ou_seed"])),checkpoint["u_hat"])
        tracer=ScalarTransport(g,scalar,checkpoint["theta_hat"])
        velocity.forcing.b_hat.copy_(checkpoint["ou_hat"])
        velocity.forcing._gen.set_state(checkpoint["ou_rng"])
        torch.set_rng_state(checkpoint["cpu_rng"])
        torch.cuda.set_rng_state(checkpoint["cuda_rng"])
        velocity.t,velocity.n_steps=checkpoint["t"],checkpoint["step"]
        velocity.last_umax,velocity.last_eps_inj=checkpoint["last_umax"],checkpoint["last_eps_inj"]
        # Do not import the qualification driver. Reuse publisher routines with fresh FFT output.
        while velocity.n_steps < stop:
            h=velocity.suggest_dt()
            tracer.step(velocity.velocity_physical(),h*.5)
            velocity.step(h)
            tracer.step(velocity.velocity_physical(),h*.5)
        u=velocity.velocity_physical().float().cpu()
        theta=torch.fft.irfftn(tracer.theta_hat[0],s=(n,)*3,dim=(-3,-2,-1)).float().cpu()
        p=torch.fft.irfftn(pressure_hat(velocity.u_hat,velocity.grid),
                           s=(n,)*3,dim=(-3,-2,-1)).float().cpu()
        return all(torch.equal(out,frame[key]) for key,out in (("u",u),("theta",theta),("p",p))) and (
            velocity.t==frame["t"] and velocity.n_steps==frame["step"])


def main(root,t67,archive):
    for line in (HERE/"sources.sha256").read_text().splitlines():
        h,rel=line.split()
        require(sha(HERE.parents[1]/rel)==h,"frozen input mismatch "+rel)
    require(torch.cuda.is_available() and torch.version.cuda=="12.8"
            and str(torch.__version__)==LOCK["torch"] and torch.cuda.get_device_capability()==(12,0),
            "independent CUDA audit runtime")
    pins = set((HERE/"requirements-cuda.txt").read_text().splitlines())
    installed = read(root/"install.json")["install"]
    receipts = set()
    for candidate in installed:
        name, num = (candidate["metadata"][k] for k in ("name","version"))
        wheel = candidate["download_info"]["archive_info"]["hashes"]["sha256"]
        receipts.add(f"{name}=={num} --hash=sha256:{wheel}")
        require(version(name)==num, "dependency version mismatch "+name)
    require(pins==receipts,"runtime wheel identity manifest")
    torch.set_num_threads(4)
    torch.cuda.set_per_process_memory_fraction(LOCK["allocator_cap_fraction"])
    require(sha(archive)=="68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80",
            "publisher ZIP mismatch")
    source=t67/"publisher"
    with ZipFile(archive) as z:
        for obj in z.infolist():
            if not obj.is_dir():
                require((source/obj.filename).read_bytes()==z.read(obj),"publisher source changed "+obj.filename)
    tests=list(ElementTree.parse(root/"publisher.xml").iter("testcase"))
    require(len(tests)==23 and not any(len(t) for t in tests),"publisher JUnit results")
    cmp=read(root/"comparison.json")
    trial=root/"native-retry"
    report=read(trial/"native.json")
    timer = (HERE/"qualify.py").read_text().split("    def one(",1)[1].split("    def frame(",1)[0]
    sequence = [timer.index(name) for name in ("sync()", "a.record()", "step(s,q,dt,work)",
                                              "b.record()", "b.synchronize()", "diagnostics(s,q)")]
    require(sequence==sorted(sequence),"CUDA event and host synchronization scope")
    require(cmp["runtime"]["fft_device"]=="cuda:0" and report["runtime"]["fft_device"]=="cuda:0"
            and report["runtime"]["capability"]==[12,0]
            and max(cmp["relative_u_theta_errors"])<=LOCK["matched_comparison"]["max_relative_field_error"]
            and max(cmp["runtime"]["fft_abs_error"],report["runtime"]["fft_abs_error"])<=LOCK["fft_precision_max"],
            "CUDA FFT or matched CPU/GPU tolerances")
    length=LOCK["native_steps"]
    steps=report["uninterrupted"]
    repeated=report["restarted"]
    require(report["native_N"]==256 and len(steps)==length and report["science_histories"]==0,
            "native execution scope")
    require([r["step"] for r in steps]==list(range(1,length+1)),"native step roster")
    elapsed=0.
    for r in steps:
        elapsed+=r["dt"]
        e=(256//3)*(.0022**3/r["eps"])**.25
        require(0 < r["dt"] <= .005 and abs(elapsed-r["t"]) < 1e-14
                and r["divergence"] <= 2e-12 and abs(e-r["kmax_eta"]) < 1e-12
                and abs(e-r["kmax_eta_b"]) < 1e-12, "native CFL/divergence/resolution")
        require(0<r["cuda_s"]<=r["host_s"]+.003 and min(r["K"],r["scalar_variance"],r["scalar_dissipation"])>0,
                "positive finite time and diagnostics")
    keys=set(steps[0])-{"cuda_s","host_s"}
    require(len(repeated)==length-LOCK["checkpoint_step"] and all(
        all(a[k]==b[k] for k in keys) for a,b in zip(steps[LOCK["checkpoint_step"]:],repeated,strict=True)),
        "uninterrupted/restarted diagnostics differ")
    require(len(report["scheduled_output"])==6 and report["scheduled_output"][-2:]==report["resumed_output"]
            and report["end_cursor"]["seen"]==6 and report["end_cursor"]["next_step"]==28
            and report["end_cursor"]["accepted"]+report["end_cursor"]["rejected"]==6,
            "scheduled output continuation")
    simulated_cpu=read(t67/"timing.json")
    cpu,gpu=simulated_cpu["energy_diagnostics"],steps[2]
    t=LOCK["native_matched_seed_step3"]
    rel={k:abs(gpu[k]-cpu[k])/abs(cpu[k]) for k in ("K","eps","t")}
    inj=abs(gpu["eps_inj"]-cpu["eps_inj"])
    require(max(rel["K"],rel["eps"])<=t["relative_tolerance_K_eps"]
            and rel["t"]<=t["relative_tolerance_time"] and inj<=t["absolute_injection_difference"],
            "full-resolution native independent-randomness comparison")
    durations=[r["cuda_s"] for r in steps[LOCK["initialization_steps"]:]]
    p10,p50,p90,p95,p100=map(float,np.quantile(durations,[.1,.5,.9,.95,1]))
    require(abs(p50-report["steady_cuda_median_s"])<1e-12 and
            0<report["peak_allocated_bytes"]<=report["peak_reserved_bytes"]<=
            LOCK["allocator_cap_fraction"]*report["runtime"]["visible_total_bytes"],"timing or allocator summary")
    samples=list(csv.DictReader((trial/"samples.csv").open()))
    busy=[int(next(v for k,v in row.items() if k.strip().startswith("utilization.gpu")).split()[0])
          for row in samples]
    require(len(busy)>5 and max(busy)<=100,"shared GPU telemetry")
    device = (trial/"device-start.csv").read_text()
    require("RTX PRO 5000 Blackwell" in device and "580.126.20" in device and
            "isaac-sim" in (trial/"apps-start.csv").read_text() and
            (trial/"apps-start.csv").read_bytes()==(trial/"apps-end.csv").read_bytes(),
            "local device and continuing shared process evidence")
    for name,r in zip(("state-step16.pt","continuous-frame.pt","restarted-frame.pt"),
                       [report["checkpoint"],*report["terminal_frames"]],strict=True):
        require(sha(trial/name)==r["sha256"] and (trial/name).stat().st_size==r["bytes"],"persistence hash "+name)
    ckpt=torch.load(trial/"state-step16.pt",map_location="cpu",weights_only=True)
    a=torch.load(trial/"continuous-frame.pt",map_location="cpu",weights_only=True)
    b=torch.load(trial/"restarted-frame.pt",map_location="cpu",weights_only=True)
    require(report["restart_parent_sha256"]==report["checkpoint"]["sha256"] and all(report["restart_agreement"].values())
            and ckpt["cursor"]["next_step"]==20 and ckpt["step"]==16
            and ckpt["ancestry"]["parent"] is None and ckpt["ancestry"]["production"] is False
            and ckpt["ancestry"]["ou_seed"]==ckpt["ancestry"]["velocity_seed"]+1234
            and ckpt["ancestry"]["configuration_sha256"]==sha(source/"experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml")
            and ckpt["u_hat"].shape==(3,256,256,129) and ckpt["theta_hat"].shape==(1,256,256,129)
            and ckpt["ou_hat"].shape==ckpt["u_hat"].shape
            and all(ckpt[k].numel()>0 for k in ("ou_rng","cuda_rng","cpu_rng")),"complete checkpoint lineage")
    for k,shape in [("u",(3,256,256,256)),("p",(256,256,256)),("theta",(256,256,256))]:
        require(a[k].shape==shape and a[k].dtype==torch.float32 and torch.isfinite(a[k]).all().item()
                and torch.equal(a[k],b[k]),"lossless output and restart "+k)
    require(a["step"]==b["step"]==24 and a["t"]==b["t"]==elapsed and a["engineering_fixture"],
            "output event identity")
    scalar_ms=float(a["theta"].double().square().mean())
    require(abs(scalar_ms-steps[-1]["scalar_variance"])<2e-9,"independent output scalar moment")
    require(check_fixture_replay(source,ckpt,a,length),"independent full-grid restart replay")
    return {"result":"PASS","publisher_cuda_passed":23,"verified_gpu_steps":length,
            "independent_restart_replay_exact":True,"native_cpu_gpu_relative_K_eps_t":rel,
            "native_cpu_gpu_absolute_injection_difference":inj,
            "cuda_s_p10_p50_p90_p95_max": [p10,p50,p90,p95,p100],
            "sampled_device_utilization_percent_min_median_max":[min(busy),float(np.median(busy)),max(busy)],
            "device_utilization_samples":len(busy),"scalar_output_mean_square":scalar_ms,
            "verified_runtime_wheel_hashes":len(receipts),
            "science_histories":0,"disposition":"GPU PARTIALLY QUALIFIED"}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("artifacts",type=Path)
    p.add_argument("t67",type=Path)
    p.add_argument("publisher_zip",type=Path)
    a=p.parse_args()
    print(json.dumps(main(a.artifacts,a.t67,a.publisher_zip),indent=2))
