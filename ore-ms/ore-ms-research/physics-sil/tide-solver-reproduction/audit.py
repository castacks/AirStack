"""Independent source, numerical, and output audit for the bounded T67 checks."""
import argparse
from hashlib import file_digest
import csv
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree
from zipfile import ZipFile

import numpy as np
import torch
import yaml

HERE = Path(__file__).resolve().parent
SPEC = json.loads((HERE / "verification.json").read_text())


def check(ok, name):
    if not ok:
        raise ValueError(name)


def sha(file, algorithm="sha256"):
    with file.open("rb") as r:
        return file_digest(r, algorithm).hexdigest()


def load(path):
    return json.loads(path.read_text())


def main(root, archive):
    for row in (HERE / "sources.sha256").read_text().splitlines():
        digest, rel = row.split()
        check(sha(HERE.parents[1] / rel) == digest, f"frozen mismatch {rel}")
    source = root / "publisher"
    check(sha(archive) == SPEC["archive_sha256"] and
          sha(archive, "md5") == "85dacfc0711723edf1f00544da5ad8ad", "archive hash mismatch")
    design = load(HERE / "campaign.json")
    dev = set(design["development_initial_velocity_seeds"])
    excluded = set(design["excluded_publisher_velocity_seeds"] + design["excluded_fixture_velocity_seeds"])
    reserved = set(range(design["holdout_velocity_seed_first"], 672000))
    check(len(dev) == 12 and all(670000 < s < 671000 for s in dev) and
          not ((dev | reserved) & excluded) and not (dev & reserved) and
          design["holdout_count"] is None and design["shared_scalar_init_seed"] == 7 and
          design["forcing_seed_base"] == 1234, "prospective history separation")
    check(design["native_axes"] == ["z","y","x"] and
          design["primary_shift"] == {"axis":"x","array_axis":2,"cells":32,"anchor_stride_cells":8}
          and design["partitions_cells"] == [64,64,128,32] and
          design["origins_zyx"] == [[0,0,0],[32,32,32],[0,0,0],[0,0,0]]
          and design["minimum_kmax_eta"] == design["minimum_kmax_eta_b"] == 1.5
          and all(design[f"objective_{letter}"]["state"] == "NOT_EXECUTED" for letter in "AB"),
          "prospective coordinate, resolution, or scoring contract")
    with ZipFile(archive) as packet:
        members = [r for r in packet.infolist() if not r.is_dir()]
        check(all((source / r.filename).read_bytes() == packet.read(r) for r in members),
              "publisher checkout differs from archive")
    for line in (HERE / "publisher.sha256").read_text().splitlines():
        digest, path = line.split()
        check(sha(source / path) == digest, path)
    original = yaml.safe_load((source/"experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml").read_text())
    solver, scalar = original["solver"], original["scalar"]
    check((solver["N"], solver["dtype"], solver["device"], solver["scheme"], solver["nu"],
           scalar["kappa"], scalar["mean_grad"], scalar["seed"], solver["cfl"], solver["dt_max"])
          == (256, "fp64", "cuda", "rk3", .0022, .0022, 1., 7, .4, .005), "original case")
    check((original["seed"],original["ic"],original["k_p"],original["u_rms"]) ==
          (0,"random_solenoidal",3.,.7) and solver["forcing"]["ou_seed"]==1234,
          "source IC or forcing seed")
    driver = (source/"experiments/phase_ext/run_scalar_hit.py").read_text()
    loop = (source/"experiments/phase_ext/_ext_runner.py").read_text()
    check("spatial axes (z, y, x)" in (source/"solver/grids.py").read_text()
          and '"theta": th.to(torch.float32).cpu()' in driver and "keta_now < 1.5" in loop
          and "int(cfg.solver.forcing.ou_seed) + int(cfg.seed)" in driver
          and 'hasattr(solver, "theta_hat")' in loop and "s.u_hat.copy_(ck[" in driver,
          "axes, resolution, or checkpoint source contract")
    tests = list(ElementTree.parse(root/"pytest-fixed.xml").iter("testcase"))
    skips = [t.find("skipped").get("message") for t in tests if t.find("skipped") is not None]
    check(len(tests)==20 and len(skips)==4 and all("CUDA" in s for s in skips)
          and not any(t.find("failure") is not None or t.find("error") is not None for t in tests),
          "publisher test receipts")
    a,b = (load(root/p) for p in ("manufactured.json","recheck/manufactured.json"))
    check(a==b and all(a["checks"].values()) and max(a["errors"].values()) <=
          SPEC["manufactured"]["error_budget"], "manufactured repeat and restart")
    state = torch.load(root/"verification-state.pt", weights_only=True)
    n = SPEC["manufactured"]["N"]
    check(set(state)=={"u","theta","forcing","rng","t","step","umax","inj"} and state["step"]==3
          and abs(state["t"]-.015)<1e-14 and state["theta"].shape==(1,n,n,n//2+1)
          and state["u"].shape==(3,n,n,n//2+1) and state["forcing"].abs().max()>0, "fixture checkpoint content")
    # Derive divergence and the OU forcing support directly from the checkpoint.
    k = np.fft.fftfreq(n, 1/n)
    kz,ky,kx = np.meshgrid(k,k,np.fft.rfftfreq(n,1/n),indexing="ij")
    u = state["u"].numpy()
    relative = float(np.linalg.norm(kx*u[0]+ky*u[1]+kz*u[2])/np.linalg.norm(u))
    force = state["forcing"].numpy()
    check(relative < 2e-12 and not np.any(force[:,(kx*kx+ky*ky+kz*kz)>=4]), "Fourier checkpoint invariants")

    # Independent manufactured source using NumPy's axis, FFT and solution.
    sys.path.insert(0,str(source))
    from solver.grids import SpectralGrid
    from physics_ext.scalar import ScalarTransport
    from physics_ext.config_ext import ScalarConfig
    z,y,x = np.indices((n,n,n))*math.tau/n
    u = np.stack([0*y,0*z,.2*np.cos(x)])
    q = ScalarTransport(SpectralGrid(n,"cpu","fp64"),ScalarConfig(enabled=True,kappa=.0022,mean_grad=1.),
                        torch.from_numpy(np.fft.rfftn(0*x,axes=(0,1,2)))[None])
    for _ in range(20):
        q.step(torch.from_numpy(u),.001)
    solved = np.fft.irfftn(q.theta_hat[0].numpy(),s=(n,n,n),axes=(0,1,2))
    known = .2*np.cos(x)*math.expm1(-.0022*.02)/.0022
    err = float(abs(solved-known).max())
    check(err <= 2e-12, "independent scalar-source calculation")

    cli = root/"cli"
    r = load(cli/"metrics.json")
    check(r["seed"]==919001 and r["N"]==32 and r["n_steps"]==10
          and r["frames_seen"]==r["frames_skipped_underresolved"]==6 and not r["frames_exported"]
          and not list((cli/"frames").iterdir()), "reduced-grid CLI gate")
    check(yaml.safe_load((cli/"config_snapshot.yaml").read_text())["solver"]["forcing"]["ou_seed"]==
          920235, "per-history forcing seed")
    with (cli/"timeseries.csv").open() as f:
        t = list(csv.DictReader(f))
    check(len(t)==10 and abs(float(t[-1]["t"])-.05)<1e-12 and
          all(0<float(row["dt"])<=.00500000001 for row in t),"CLI time support")
    ckpts = [torch.load(p,weights_only=True) for p in sorted(cli.glob("ckpt_*.pt"))]
    check(len(ckpts)==2 and all(set(x)=={"u_hat","t","n_steps"} and
          x["u_hat"].shape==(3,32,32,17) for x in ckpts),"publisher checkpoint is velocity-only")
    snapshot = torch.load(next(cli.glob("snapshot_*.pt")),weights_only=True)
    check(tuple(snapshot["u"].shape)==(3,32,32,32) and tuple(snapshot["p"].shape)==(32,32,32),
          "snapshot integrity")
    c = load(root/"convergence.json")
    order = [math.log2(x/y) for x,y in zip(c["errors"],c["errors"][1:])]
    check(order==c["orders"] and min(order)>1.7, "CPU Strang convergence")
    full = load(root/"timing.json")
    check(full["N"]==256 and full["steps"]==3 and not full["scientific_frames"] and
          full["relative_divergence"]<2e-12 and abs(sum(full["dt"])-full["t"])<1e-14,
          "full-grid bounded timing")
    eta = (256//3)*(original["solver"]["nu"]**3/full["energy_diagnostics"]["eps"])**.25
    check(abs(eta-full["kmax_eta_at_stop"])<1e-12, "resolution diagnostic arithmetic")
    return {"audit":"PASS","source_archive_files":len(members),"publisher_passed":len(tests)-len(skips),
            "publisher_cuda_skipped":len(skips),"independent_vertical_source_error":err,
            "independent_checkpoint_relative_divergence":relative,"manufactured_repeat_identical":True,
            "cli_resolution_rejections":6,"built_in_checkpoint_fields":sorted(ckpts[0]),
            "full_grid_steps":3,"confirmatory_histories":0,
            "prospective_protocol_sha256":sha(HERE/"REPLICATION_PROTOCOL.md"),
            "campaign_lock_sha256":sha(HERE/"campaign.json"),
            "disposition":"DNS REPRODUCTION PARTIALLY VERIFIED"}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("artifacts",type=Path)
    p.add_argument("publisher_zip",type=Path)
    a=p.parse_args()
    print(json.dumps(main(a.artifacts,a.publisher_zip),indent=2))
