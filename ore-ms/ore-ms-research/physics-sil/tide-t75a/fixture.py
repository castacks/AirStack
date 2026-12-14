"""Run a bounded CPU engineering fixture on the pinned publisher sources."""
import argparse
import dataclasses
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys

import numpy as np
import torch

import live_export as export

ROOT = Path(__file__).resolve().parent
DESIGN = ROOT.parent / "tide-t75/solver-design.yaml"
SOURCE_SHA = "68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80"


class Fixture:
    def __init__(self, source, root, size):
        sys.path.insert(0, str(source))
        from physics_ext.config_ext import load_ext_config
        from physics_ext.diagnostics_ext import buoyancy_flux, scalar_dissipation, scalar_variance
        from physics_ext.scalar import ScalarTransport
        from solver.grids import SpectralGrid
        from solver.initial_conditions import random_solenoidal
        from solver.operators import pressure_hat
        from solver.solver import PseudoSpectralSolver

        self.grid_shape = (size,) * 3
        self.pressure_hat = pressure_hat
        self.scalar_diagnostics = scalar_variance, buoyancy_flux, scalar_dissipation
        self.root = root
        cfg, _, tracer, _ = load_ext_config(DESIGN)
        cfg.solver.device, cfg.solver.N, cfg.seed, tracer.seed = "cpu", size, 919004, 919005
        cfg.solver.forcing.ou_seed = 919006
        self.config = {"velocity": dataclasses.asdict(cfg.solver), "scalar": dataclasses.asdict(tracer)}
        self.tracer_cfg = tracer
        grid = SpectralGrid(size, "cpu", cfg.solver.dtype)
        random.seed(919007)
        np.random.seed(919008)
        torch.manual_seed(tracer.seed)
        vel = random_solenoidal(grid, seed=cfg.seed, k_p=cfg.k_p, u_rms=cfg.u_rms,
                                spectrum_power=cfg.ic_spectrum_power)
        noise = torch.randn(self.grid_shape, dtype=torch.float64) * tracer.b_rms
        scalar = torch.fft.rfftn(noise).unsqueeze(0)
        self.s, self.q = PseudoSpectralSolver(cfg.solver, vel), ScalarTransport(grid, tracer, scalar)
        dt = self.s.suggest_dt()
        self.schedule = {"start": .5*dt, "cadence": 2*dt}
        self.cursor = {"seen": 0, "accepted": 0, "rejected": 0}
        self.last_dt = 0.0

    def run(self, end, legacy=False, crash=False):
        s, q = self.s, self.q
        scalar_variance, buoyancy_flux, scalar_dissipation = self.scalar_diagnostics
        while s.n_steps < end:
            previous = s.t
            dt = s.suggest_dt()
            q.step(s.velocity_physical(), dt/2)
            s.step(dt)
            q.step(s.velocity_physical(), dt/2)
            self.last_dt = dt
            grid = s.grid
            u, v, w = s.u_hat
            relative = torch.linalg.vector_norm(grid.kx*u + grid.ky*v + grid.kz*w) / torch.linalg.vector_norm(s.u_hat)
            shell, energy = grid.shell_spectrum(s.u_hat)
            _, scalar_energy = grid.shell_spectrum(q.theta_hat)
            diag = {**s.scalars(), "t": s.t, "previous_t": previous, "step": s.n_steps, "dt": dt,
                    "divergence": float(relative), "scalar_variance": scalar_variance(q.theta_hat, grid),
                    "scalar_production": -self.tracer_cfg.mean_grad*buoyancy_flux(s.u_hat, q.theta_hat, grid),
                    "scalar_diffusion": .5*scalar_dissipation(q.theta_hat, grid, self.tracer_cfg.kappa),
                    "shell": shell.tolist(), "energy": energy.tolist(), "scalar_energy": scalar_energy.tolist()}
            eps = diag["eps"]
            diag["k_max_eta"] = (grid.N//3)*(s.cfg.nu**3/eps)**.25
            diag["k_max_eta_B"] = diag["k_max_eta"]  # This fixture uses Sc=1.
            frame = event = None
            n = self.cursor["seen"]
            if export.crossing(s.t, **self.schedule, index=n):
                target = self.schedule["start"] + n*self.schedule["cadence"]
                assert previous < target <= s.t + 1e-9
                assert not export.crossing(s.t, **self.schedule, index=n+1)
                event = {"target_index": n, "target": target, "accepted": True}
                index = self.cursor["accepted"]
                frame = export.scalar_frame(q.theta_hat, self.grid_shape, s.t, index)
                self.cursor["seen"] += 1
                self.cursor["accepted"] += 1
                if legacy:
                    # Original publisher export expression and value metadata.
                    theta = torch.fft.irfftn(q.theta_hat[0], s=self.grid_shape, dim=(-3, -2, -1))
                    p = torch.fft.irfftn(self.pressure_hat(s.u_hat, grid), s=self.grid_shape, dim=(-3, -2, -1))
                    old = {"u": s.velocity_physical().to(torch.float32).cpu(), "p": p.to(torch.float32).cpu(),
                           "theta": theta.to(torch.float32).cpu(), "t": s.t, "frame": index}
                    assert frame["theta"].shape == self.grid_shape and frame["theta"].is_contiguous()
                    assert torch.equal(frame["theta"].view(torch.int32), old["theta"].view(torch.int32))
                    assert (old["t"], old["frame"]) == (frame["t"], frame["frame"])
                    assert torch.isfinite(old["p"]).all()
            if crash and frame is not None:
                def interrupt():
                    for name in (f"step{s.n_steps:04d}.json.partial", f"checkpoint{s.n_steps:04d}.pt.partial",
                                 f"frame{self.cursor['accepted']:04d}.pt.partial"):
                        with (self.root / name).open("wb") as stream:
                            stream.write(b"fault-injected prefix")
                            stream.flush()
                            os.fsync(stream.fileno())
                    os._exit(86)
                export.commit_step(self.root, diag, self.cursor, frame, event, interrupt)
            export.commit_step(self.root, diag, self.cursor, frame, event)

    def state(self):
        s = self.s
        rng = np.random.get_state()
        return {"u_hat": s.u_hat, "theta_hat": self.q.theta_hat, "ou_hat": s.forcing.b_hat,
                "ou_rng": s.forcing._gen.get_state(), "torch_rng": torch.get_rng_state(),
                "numpy_rng": (rng[0], rng[1].tolist(), *rng[2:]), "python_rng": random.getstate(),
                "ou_freeze": s.forcing._freeze, "t": s.t, "step": s.n_steps, "dt": self.last_dt,
                "last_umax": s.last_umax, "last_eps_inj": s.last_eps_inj,
                "config": self.config, "controller": vars(s.cfl), "schedule": self.schedule.copy(),
                "cursor": self.cursor.copy(), "diagnostic_sha256": export.ledger_digest(self.root, s.n_steps)}

    def restore(self, path):
        x = export.restore_checkpoint(path)
        s = self.s
        assert x["config"] == self.config and x["controller"] == vars(s.cfl)
        for key, tensor in (("u_hat", s.u_hat), ("theta_hat", self.q.theta_hat), ("ou_hat", s.forcing.b_hat)):
            tensor.copy_(x[key])
        s.forcing._gen.set_state(x["ou_rng"])
        s.forcing._freeze = x["ou_freeze"]
        torch.set_rng_state(x["torch_rng"])
        kind, keys, *args = x["numpy_rng"]
        np.random.set_state((kind, np.array(keys, dtype=np.uint32), *args))
        random.setstate(x["python_rng"])
        s.t, s.n_steps = x["t"], x["step"]
        s.last_umax, s.last_eps_inj = x["last_umax"], x["last_eps_inj"]
        self.last_dt = x["dt"]
        self.schedule, self.cursor = x["schedule"], x["cursor"]


def footprint(root):
    return sum(p.stat().st_blocks * 512 for p in root.rglob("*") if p.is_file())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("work", type=Path)
    p.add_argument("receipt", type=Path)
    p.add_argument("--size", type=int, choices=(32, 256), default=32)
    p.add_argument("--fault-worker", action="store_true")
    a = p.parse_args()
    assert export.sha(a.source / "source.zip") == SOURCE_SHA
    torch.set_num_threads(4)
    torch.set_num_interop_threads(1)
    torch.use_deterministic_algorithms(True)
    if a.fault_worker:
        trial = Fixture(a.source, a.work, a.size)
        trial.restore(a.work / "checkpoint0002.pt")
        trial.run(7, crash=True)
        raise RuntimeError("Expected an interrupted frame commit")
    a.work.mkdir(mode=0o700)
    main_root, restart = a.work / "reference", a.work / "restart"
    main_root.mkdir()
    restart.mkdir()
    peak = 0
    staged = 0
    rename = os.replace

    def measure(src, dst):
        nonlocal peak, staged
        peak = max(peak, footprint(a.work))
        staged = max(staged, Path(src).stat().st_blocks*512)
        rename(src, dst)

    os.replace = measure
    first = Fixture(a.source, main_root, a.size)
    first.run(2, legacy=True)
    checkpoint = export.checkpoint(main_root, first.state())
    for file in main_root.iterdir():
        shutil.copyfile(file, restart / file.name)
    first.run(5, legacy=True)
    expected = export.checkpoint(main_root, first.state())
    del first
    cmd = [sys.executable, __file__, str(a.source), str(restart), str(a.receipt),
           "--size", str(a.size), "--fault-worker"]
    assert subprocess.run(cmd, timeout=180).returncode == 86
    orphans = {p.name for p in restart.glob("*.pt")} - {checkpoint.name, "frame0000.pt"}
    assert orphans == {"frame0001.pt"}
    partials = sorted(p.name for p in restart.glob("*.partial"))
    assert len(partials) == 3 and not (restart / "step0003.json").exists()
    resumed = Fixture(a.source, restart, a.size)
    resumed.restore(restart / checkpoint.name)
    resumed.run(5)
    actual = export.checkpoint(restart, resumed.state())
    assert export.sha(expected) == export.sha(actual), "Final full-state checkpoint differs"
    for file in main_root.iterdir():
        assert export.sha(file) == export.sha(restart / file.name), file.name
    # An existing durable artifact with different bytes must never be overwritten.
    try:
        export.publish(restart / "frame0001.pt", lambda stream: stream.write(b"bad replay"))
    except ValueError:
        pass
    else:
        raise AssertionError("A conflicting frame was overwritten")
    assert export.sha(restart / "frame0001.pt") == export.sha(main_root / "frame0001.pt")
    rows = [json.loads(p.read_text()) for p in sorted(main_root.glob("step*.json"))]
    receipt = dict(source_sha256=SOURCE_SHA, grid=a.size, steps=5, trajectory="CPU fixture only",
                   frame_bytes={f.name: f.stat().st_size for f in main_root.glob("frame*.pt")},
                   frame_hashes={f.name:export.sha(f) for f in main_root.glob("frame*.pt")},
                   steps_detail=rows, peak_scratch_allocated_bytes=peak,
                   largest_observed_staged_payload_allocated_bytes=staged,
                   checkpoint_bytes=expected.stat().st_size, final_checkpoint_sha256=export.sha(expected),
                   exact_resume=True, legacy_theta_parity=True, conflicting_replay_rejected=True,
                   fault_injected_partial_paths=partials, orphan_reconciled=sorted(orphans))
    a.receipt.write_bytes(export.json_bytes(receipt))


if __name__ == "__main__":
    main()
