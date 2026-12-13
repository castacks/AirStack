"""Independently validate the terminal state and optionally replay a fixture."""

import hashlib
import json
from pathlib import Path
import random
import sys

import numpy as np
import torch

out = Path(sys.argv[1])
state = torch.load(out/"terminal.pt", map_location="cpu", weights_only=True)
manifest = json.loads((out/"manifest.json").read_text())
assert state["schema"] == "T71-full-state-v1"
assert state["manifest"] == manifest
assert state["manifest_sha256"] == hashlib.sha256((out/"manifest.json").read_bytes()).hexdigest()
assert state["t"] == manifest["sampling_end"]
assert state["last_diagnostic_step"] == state["step"]
assert 0 < state["last_dt"] <= state["solver_config"]["dt_max"] + 1e-12
assert state["solver_config"]["nu"] == state["scalar_config"]["kappa"] == manifest["nu"]
assert state["solver_config"]["forcing"]["ou_seed"] == manifest["forcing_seed"]
assert state["scalar_config"]["seed"] == manifest["scalar_seed"]
assert state["solver_config"]["forcing"]["ou_tau"] == 2.
assert state["solver_config"]["forcing"]["ou_sigma2"] == .0725
assert state["last_umax"] > 0
assert state["cfl_controller"]["dt_max"] == state["solver_config"]["dt_max"]
assert state["schedule"]["start"] == manifest["spinup"]
assert state["schedule"]["end"] == manifest["sampling_end"]
assert state["schedule"]["cadence"] == .05 * state["T_L"]
assert state["schedule"]["next_target"] == state["next_target"]
assert state["accepted"] + state["rejected"] == state["seen"]
assert state["seen"] > 0 and state["T_L"] > 0
assert state["diagnostic_state"]["samples"]["t"][-1] == state["t"]
assert len(state["diagnostic_state"]["spectrum"]["times"]) == state["diagnostic_state"]["spectral_samples"]

def tensor_sha(tensor):
    return hashlib.sha256(memoryview(tensor.cpu().contiguous().numpy()).cast("B")).hexdigest()

for key, channels in (("u_hat",3),("theta_hat",1),("ou_hat",3)):
    value=state[key]
    assert value.shape == (channels,256,256,129) and value.dtype == torch.complex128
    assert torch.isfinite(value).all()
for key in ("cpu_rng", "cuda_rng", "ou_rng"):
    assert state[key].dtype == torch.uint8 and state[key].numel() > 0
for key, expected in state["tensor_sha256"].items():
    assert tensor_sha(state[key]) == expected
ledger = (out/"native.jsonl").read_bytes().splitlines(keepends=True)
assert hashlib.sha256(b"".join(ledger[:-1])).hexdigest() == state["native_ledger_prefix_sha256"]
with (out/"terminal.pt").open("rb") as stream:
    checkpoint_hash = hashlib.file_digest(stream,"sha256").hexdigest()
assert json.loads(ledger[-1])["sha256"] == checkpoint_hash
for line in ledger:
    cue=json.loads(line)
    if cue["kind"] == "opportunity":
        assert cue["rejection_reason"] == (None if cue["accepted"] else "k_eta_and_k_eta_b_below_1.5")

receipt = {"schema": state["schema"], "checkpoint_sha256": checkpoint_hash,
           "t":state["t"], "tensor_hashes":state["tensor_sha256"], "continuation":None}
if len(sys.argv) == 3:
    assert manifest["qualification_fixture"] is True and state["t"] < 1
    sys.path.insert(0, sys.argv[2])
    from physics_ext.config_ext import load_ext_config
    from physics_ext.scalar import ScalarTransport
    from solver.solver import PseudoSpectralSolver

    torch.cuda.set_per_process_memory_fraction(.55)
    cfg,_,scalar_cfg,_ = load_ext_config(out/"config_snapshot.yaml")
    solver = PseudoSpectralSolver(cfg.solver,state["u_hat"])
    scalar = ScalarTransport(solver.grid,scalar_cfg,state["theta_hat"])
    solver.u_hat.copy_(state["u_hat"])
    scalar.theta_hat.copy_(state["theta_hat"])
    solver.forcing.b_hat.copy_(state["ou_hat"])
    solver.forcing._gen.set_state(state["ou_rng"])
    solver.forcing._freeze = state["ou_freeze"]
    torch.set_rng_state(state["cpu_rng"])
    torch.cuda.set_rng_state(state["cuda_rng"])
    name, keys, pos, has_gauss, cached = state["numpy_rng"]
    np.random.set_state((name,np.asarray(keys,dtype=np.uint32),pos,has_gauss,cached))
    random.setstate(state["python_rng"])
    solver.last_umax, solver.last_eps_inj = state["last_umax"],state["last_eps_inj"]
    solver.t, solver.n_steps=state["t"],state["step"]
    dt=solver.suggest_dt()
    n=solver.grid.N
    work=torch.empty((3,n,n,n),device=solver.grid.device,dtype=torch.float64)
    torch.fft.irfftn(solver.u_hat,s=(n,)*3,dim=(-3,-2,-1),out=work)
    scalar.step(work,dt/2)
    solver.step(dt)
    torch.fft.irfftn(solver.u_hat,s=(n,)*3,dim=(-3,-2,-1),out=work)
    scalar.step(work,dt/2)
    actual={"dt":dt,"t":solver.t,"step":solver.n_steps,
            "u_hat":tensor_sha(solver.u_hat),"theta_hat":tensor_sha(scalar.theta_hat),
            "ou_hat":tensor_sha(solver.forcing.b_hat),"ou_rng":tensor_sha(solver.forcing._gen.get_state())}
    assert actual == json.loads((out/"restart-probe.json").read_text()), actual
    receipt["continuation"] = {"bounded_fixture_bitwise_match":True,**actual}
print(json.dumps(receipt,indent=2))
