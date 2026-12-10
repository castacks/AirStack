"""Bounded T68 CUDA verification with unchanged publisher solver kernels."""
import argparse
import dataclasses
from hashlib import file_digest, sha256
import json
import math
from pathlib import Path
import statistics
import sys
import time

import torch

HERE = Path(__file__).resolve().parent
P = json.loads((HERE / "verification.json").read_text())
DIMS = (-3, -2, -1)


def sha(path):
    with path.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def ensure(expression, message):
    if not expression:
        raise ValueError(message)


def sync():
    torch.cuda.synchronize()


def digest(tensor):
    return sha256(tensor.detach().contiguous().cpu().numpy().tobytes()).hexdigest()


def persist(path, record):
    start = time.perf_counter()
    with path.open("xb") as file:
        torch.save(record, file)
        file.flush()
        import os
        os.fsync(file.fileno())
    return {"bytes":path.stat().st_size,"write_fsync_s":time.perf_counter()-start,"sha256":sha(path)}


def write(path, data):
    with path.open("x") as f:
        json.dump(data, f, indent=2, allow_nan=False)
        f.write("\n")


def init_runtime():
    torch.set_num_threads(4)
    torch.set_num_interop_threads(1)
    ensure(torch.__version__ == P["torch"] and torch.version.cuda == P["cuda"]
           and torch.cuda.is_available(), "qualified CUDA runtime not present")
    free, total = torch.cuda.mem_get_info()
    ensure(free >= P["minimum_free_gib"] * 2**30, "insufficient shared GPU free memory")
    torch.cuda.set_per_process_memory_fraction(P["allocator_cap_fraction"])
    torch.use_deterministic_algorithms(True, warn_only=True)
    props = torch.cuda.get_device_properties(0)
    ensure((props.major, props.minor) == (12,0) and "sm_120" in torch.cuda.get_arch_list(),
           "CUDA binary does not target measured Blackwell architecture")
    x = torch.arange(4096, dtype=torch.float64, device="cuda").reshape(16,16,16)
    x = torch.sin(x/111)
    spectrum = torch.fft.rfftn(x)
    delta = float((x - torch.fft.irfftn(spectrum, s=x.shape, dim=DIMS)).abs().max())
    ensure(spectrum.dtype == torch.complex128 and delta <= P["fft_precision_max"], "FP64 CUDA FFT")
    return {"torch":str(torch.__version__),"cuda":torch.version.cuda,"arch":torch.cuda.get_arch_list(),
            "device":props.name,"capability":[props.major,props.minor],"initial_free_bytes":free,
            "visible_total_bytes":total,"fft_abs_error":delta,"fft_device":str(spectrum.device)}


def run(source, out, mode):
    runtime = init_runtime()
    sys.path.insert(0,str(source))
    from physics_ext.config_ext import load_ext_config
    from physics_ext.diagnostics_ext import scalar_variance, scalar_dissipation
    from physics_ext.scalar import ScalarTransport
    from solver.diagnostics import k_max_eta
    from solver.grids import SpectralGrid
    from solver.initial_conditions import random_solenoidal
    from solver.operators import pressure_hat
    from solver.solver import PseudoSpectralSolver

    src_cfg = source/"experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml"
    cfg, _, sc, _ = load_ext_config(src_cfg)
    cfg.seed = P["sandbox_seed"]
    cfg.solver.forcing.ou_seed += cfg.seed

    def setup(device, n, fixed=None):
        spec = dataclasses.replace(cfg.solver, device=device, N=n)
        g = SpectralGrid(n, device, spec.dtype)
        if fixed is None:
            u = random_solenoidal(g, seed=cfg.seed, k_p=cfg.k_p, u_rms=cfg.u_rms,
                                  spectrum_power=cfg.ic_spectrum_power)
            torch.manual_seed(sc.seed)
            theta = torch.fft.rfftn(torch.randn((n,)*3, dtype=g.rdtype, device=device),
                                   dim=DIMS).unsqueeze(0)*sc.b_rms
        else:
            u, theta = fixed
            spec = dataclasses.replace(spec, forcing=dataclasses.replace(spec.forcing,type="none"))
        del g
        s = PseudoSpectralSolver(spec, u)
        return s, ScalarTransport(s.grid, sc, theta)

    def step(s, tracer, dt, work):
        n = s.grid.N
        torch.fft.irfftn(s.u_hat,s=(n,)*3,dim=DIMS,out=work)
        tracer.step(work,dt/2)
        s.step(dt)
        torch.fft.irfftn(s.u_hat,s=(n,)*3,dim=DIMS,out=work)
        tracer.step(work,dt/2)

    def diagnostics(s,q):
        r = s.scalars()
        g = s.grid
        a,b,c = s.u_hat
        div = g.kx*a + g.ky*b + g.kz*c
        r.update(divergence=float(torch.linalg.vector_norm(div)/torch.linalg.vector_norm(s.u_hat)),
                 scalar_variance=scalar_variance(q.theta_hat,g),
                 scalar_dissipation=scalar_dissipation(q.theta_hat,g,sc.kappa),
                 kmax_eta=k_max_eta(g.k_max_resolved,r["eps"],cfg.solver.nu))
        r["kmax_eta_b"] = r["kmax_eta"] # Sc=1 for unchanged publisher case.
        ensure(all(math.isfinite(v) for v in r.values()) and r["divergence"] <= P["divergence_max"],
               "nonfinite or non-solenoidal native step")
        return r

    if mode=="compare":
        recipe = P["matched_comparison"]
        n = recipe["N"]
        cpu = SpectralGrid(n,"cpu","fp64")
        g = torch.Generator().manual_seed(sc.seed)
        u = random_solenoidal(cpu,seed=cfg.seed,k_p=cfg.k_p,u_rms=cfg.u_rms,
                              spectrum_power=cfg.ic_spectrum_power)
        theta = torch.fft.rfftn(torch.randn((n,)*3,dtype=cpu.rdtype,generator=g),
                               dim=DIMS).unsqueeze(0)*sc.b_rms
        output = {}
        for device in ("cpu","cuda"):
            s,q = setup(device,n,(u,theta))
            work = torch.empty((3,n,n,n),dtype=cpu.rdtype,device=device)
            for _ in range(recipe["steps"]):
                step(s,q,recipe["dt"],work)
            output[device] = diagnostics(s,q)
            output[device+"_fields"] = (s.u_hat.cpu(),q.theta_hat.cpu())
        def rel(a,b):
            return float(torch.linalg.vector_norm(a-b)/torch.linalg.vector_norm(a))
        errors = [rel(a,b) for a,b in zip(output.pop("cpu_fields"),output.pop("cuda_fields"),strict=True)]
        ensure(max(errors) <= recipe["max_relative_field_error"], "matched cross-device numerical comparison")
        write(out/"comparison.json",{"runtime":runtime,"recipe":recipe,"OU":"disabled in both fixture arms",
                                     "relative_u_theta_errors":errors,"diagnostics":output})
        return

    n = P["native_N"]
    ensure(cfg.solver.device == "cuda" and cfg.solver.N == n and cfg.solver.dtype=="fp64",
           "not publisher full-grid CUDA FP64")
    torch.cuda.reset_peak_memory_stats()
    start = time.perf_counter()
    s,q = setup("cuda",n)
    sync()
    init_seconds = time.perf_counter()-start
    ancestry = {
        "history":"T68-engineering-fixture-919001", "production":False, "parent":None,
        "velocity_seed":cfg.seed,"ou_seed":cfg.solver.forcing.ou_seed,"scalar_seed":sc.seed,
        "configuration_sha256":sha(src_cfg),
        "initial_velocity_sha256":digest(s.u_hat),"initial_scalar_sha256":digest(q.theta_hat),
        "runtime":runtime
    }
    work = torch.empty((3,n,n,n),dtype=s.grid.rdtype,device="cuda")
    stride = P["frame_stride_steps"]
    cursor = {"next_step":stride,"seen":0,"accepted":0,"rejected":0}
    rows, events = [], []
    split = P["checkpoint_step"]
    stop = P["native_steps"]
    checkpoint = out/"state-step16.pt"

    def capture(s,q,cursor):
        return {"ancestry":ancestry,"cursor":dict(cursor),"u_hat":s.u_hat.cpu(),
                "theta_hat":q.theta_hat.cpu(),"ou_hat":s.forcing.b_hat.cpu(),
                "ou_rng":s.forcing._gen.get_state(),"cpu_rng":torch.get_rng_state(),
                "cuda_rng":torch.cuda.get_rng_state(),"t":s.t,"step":s.n_steps,
                "last_umax":s.last_umax,"last_eps_inj":s.last_eps_inj,
                "integrator":"rk3 integrating factor, Strang tracer coupling"}

    def restore(payload):
        ensure(payload["ancestry"] == ancestry and payload["step"] == split,"wrong restart ancestry")
        p,t = setup("cuda",n)
        p.u_hat.copy_(payload["u_hat"])
        t.theta_hat.copy_(payload["theta_hat"])
        p.forcing.b_hat.copy_(payload["ou_hat"])
        p.forcing._gen.set_state(payload["ou_rng"])
        torch.set_rng_state(payload["cpu_rng"])
        torch.cuda.set_rng_state(payload["cuda_rng"])
        p.t,p.n_steps,p.last_umax,p.last_eps_inj = (payload[k] for k in
                                                  ("t","step","last_umax","last_eps_inj"))
        return p,t,dict(payload["cursor"])

    def schedule(s,cursor,report,events):
        if s.n_steps != cursor["next_step"]:
            return
        accepted = report["kmax_eta"] >= 1.5 and report["kmax_eta_b"] >= 1.5
        events.append({"step":s.n_steps,"t":s.t,"accepted":accepted,"kmax_eta":report["kmax_eta"]})
        cursor["next_step"] += stride
        cursor["seen"] += 1
        cursor["accepted" if accepted else "rejected"] += 1

    def one(s,q,cursor,steps,events):
        dt = s.suggest_dt()
        sync()
        host_start = time.perf_counter()
        a,b = torch.cuda.Event(enable_timing=True),torch.cuda.Event(enable_timing=True)
        a.record()
        step(s,q,dt,work)
        b.record()
        b.synchronize()
        host_seconds = time.perf_counter()-host_start
        r = diagnostics(s,q)
        r.update(step=s.n_steps,dt=dt,cuda_s=a.elapsed_time(b)/1000,host_s=host_seconds)
        ensure(0 < dt <= cfg.solver.dt_max and r["cuda_s"]>0 and r["host_s"]>0,"invalid timing or CFL")
        steps.append(r)
        schedule(s,cursor,r,events)

    def frame(s,q,path):
        start = time.perf_counter()
        p = torch.fft.irfftn(pressure_hat(s.u_hat,s.grid),s=(n,)*3,dim=DIMS)
        th = torch.fft.irfftn(q.theta_hat[0],s=(n,)*3,dim=DIMS)
        fields = {"u":s.velocity_physical().float().cpu(),"p":p.float().cpu(),
                  "theta":th.float().cpu(),"t":s.t,"step":s.n_steps,"engineering_fixture":True}
        encode = time.perf_counter()-start
        receipt = persist(path,fields)
        receipt["materialize_s"] = encode
        receipt["tensor_hashes"] = {k:digest(fields[k]) for k in ("u","p","theta")}
        return receipt

    for _ in range(stop):
        one(s,q,cursor,rows,events)
        if s.n_steps == split:
            checkpoint_receipt = persist(checkpoint,capture(s,q,cursor))
            prefix = list(events)
    complete = capture(s,q,cursor)
    frame_a = frame(s,q,out/"continuous-frame.pt") if events[-1]["accepted"] else None
    del s,q
    torch.cuda.empty_cache()
    load_start = time.perf_counter()
    loaded = torch.load(checkpoint,map_location="cpu",weights_only=True)
    restarted,restarted_q,restored_cursor = restore(loaded)
    sync()
    restore_seconds = time.perf_counter()-load_start
    del loaded
    resumed, resumed_events = [], []
    for _ in range(stop-split):
        one(restarted,restarted_q,restored_cursor,resumed,resumed_events)
    final = capture(restarted,restarted_q,restored_cursor)
    differences = {k:torch.equal(v,final[k]) if torch.is_tensor(v) else v==final[k]
                   for k,v in complete.items()}
    ensure(all(differences.values()) and events==prefix+resumed_events,"same-device restart mismatch")
    frame_b = frame(restarted,restarted_q,out/"restarted-frame.pt") if resumed_events[-1]["accepted"] else None
    ensure(frame_a is not None and frame_b is not None and
           frame_a["tensor_hashes"]==frame_b["tensor_hashes"],"output payload parity missing")
    timed = [r["cuda_s"] for r in rows[P["initialization_steps"]:]]
    write(out/"native.json",{"runtime":runtime,"native_N":n,"ancestry":ancestry,
          "initialization_s":init_seconds,"uninterrupted":rows,"restarted":resumed,
          "scheduled_output":events,"resumed_output":resumed_events,"end_cursor":restored_cursor,
          "restart_agreement":differences,"restart_parent_sha256":checkpoint_receipt["sha256"],
          "checkpoint":checkpoint_receipt,"restore_s":restore_seconds,"terminal_frames":[frame_a,frame_b],
          "peak_allocated_bytes":torch.cuda.max_memory_allocated(),
          "peak_reserved_bytes":torch.cuda.max_memory_reserved(),"steady_cuda_median_s":statistics.median(timed),
          "science_histories":0})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("publisher",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("mode",choices=("compare","native"))
    args = parser.parse_args()
    run(args.publisher,args.output,args.mode)
