"""T76 native diagnostics and publisher integrator adapter, without a CLI."""
import dataclasses
import random
import sys

import numpy as np

from guards import GIB, SEEDS, Step, require, verify_source_files, verify_sources


class Native:
    def __init__(self, root, source, seed_indexes, guard, *, engineering_state=None):
        self.pins = (verify_sources(root, source, seed_indexes) if engineering_state is None
                     else verify_source_files(root, source))
        # Require a fresh process so cached imports cannot shadow pinned modules.
        require(not any(name.split(".")[0] in {"physics_ext", "solver"} for name in sys.modules),
                "publisher modules were already loaded")
        sys.path.insert(0, str(source.resolve()))
        import torch
        from physics_ext.config_ext import load_ext_config
        from physics_ext.diagnostics_ext import buoyancy_flux, scalar_dissipation, scalar_variance
        from physics_ext.scalar import ScalarTransport
        from solver.diagnostics import spectral_summary
        from solver.grids import SpectralGrid
        from solver.solver import PseudoSpectralSolver, build_solver

        cfg, _, scalar, _ = load_ext_config(root/"tide-t75"/"solver-design.yaml")
        require((cfg.seed, cfg.solver.forcing.ou_seed, scalar.seed) == SEEDS, "frozen seeds")
        require(cfg.solver.N == 256 and cfg.solver.dtype == "fp64" and cfg.solver.device == "cuda"
                and scalar.enabled and cfg.solver.nu == scalar.kappa == .0024, "frozen solver")
        require(torch.__version__ == "2.7.1+cu128" and torch.cuda.device_count() == 1
                and torch.cuda.mem_get_info()[0] >= 18*GIB, "pinned CUDA preflight")
        torch.cuda.set_per_process_memory_fraction(.55)
        torch.use_deterministic_algorithms(True, warn_only=True)
        self.shape = (256,)*3
        if engineering_state is None:
            self.solver = build_solver(cfg)
            self.grid = grid = self.solver.grid
            torch.manual_seed(scalar.seed)
            init = torch.fft.rfftn(torch.randn(self.shape, dtype=grid.rdtype, device=grid.device),
                                   dim=(-3,-2,-1)).unsqueeze(0)
            init *= scalar.b_rms
        else:
            cfg.solver.forcing.ou_seed, scalar.seed = 919006, 919005
            self.grid = grid = SpectralGrid(256, "cuda", "fp64")
            self.solver = PseudoSpectralSolver(cfg.solver, engineering_state["u_hat"].to(grid.device))
            init = engineering_state["theta_hat"].to(grid.device)
        self.config = {"velocity": dataclasses.asdict(cfg.solver), "scalar": dataclasses.asdict(scalar)}
        self.scalar = ScalarTransport(grid, scalar, init)
        self.work = torch.empty((3,*self.shape), dtype=grid.rdtype, device=grid.device)
        self.scalar_cfg = scalar
        self.torch = torch
        self.guard = guard
        self.variance, self.diffusion, self.flux = scalar_variance, scalar_dissipation, buoyancy_flux
        self.spectral_summary = spectral_summary
        self.spectrum_stride = cfg.spectrum_every_steps
        self.spectrum = np.zeros(128)
        self.spectrum_count = 0
        if engineering_state is not None:
            self.restore_state(engineering_state)

    def restore_state(self, state):
        require(state["config"] == self.config and state["controller"] == vars(self.solver.cfl),
                "checkpoint configuration or controller mismatch")
        s, torch = self.solver, self.torch
        for target, name in ((s.u_hat, "u_hat"), (self.scalar.theta_hat, "theta_hat"),
                             (s.forcing.b_hat, "ou_hat")):
            require(target.shape == state[name].shape and target.dtype == state[name].dtype,
                    "checkpoint spectral layout")
            target.copy_(state[name])
        s.forcing._gen.set_state(state["ou_rng"])
        s.forcing._freeze = state["ou_freeze"]
        torch.set_rng_state(state["torch_rng"])
        torch.cuda.set_rng_state(state["cuda_rng"])
        algorithm, keys, *tail = state["numpy_rng"]
        np.random.set_state((algorithm, np.asarray(keys, dtype=np.uint32), *tail))
        random.setstate(state["python_rng"])
        s.t, s.n_steps = state["t"], state["step"]
        s.last_umax, s.last_eps_inj = state["last_umax"], state["last_eps_inj"]
        self.spectrum = np.asarray(state.get("sampling_spectrum_sum", [0.]*128), dtype=float)
        self.spectrum_count = state.get("sampling_spectrum_count", 0)

    def step(self):
        torch, s, scalar = self.torch, self.solver, self.scalar
        prior = s.t
        dt = s.suggest_dt()
        for i in range(2):
            torch.fft.irfftn(s.u_hat, s=self.shape, dim=(-3,-2,-1), out=self.work)
            scalar.step(self.work, dt*.5)
            if i == 0:
                s.step(dt)
        q, grid = scalar.theta_hat, self.grid
        require(all(bool(torch.isfinite(x).all()) for x in (s.u_hat, q, s.forcing.b_hat)),
                "nonfinite coupled state")
        sc = s.scalars()
        require(sc["eps"] > 0, "nonpositive dissipation")
        eta = (s.cfg.nu**3/sc["eps"])**.25
        keta = grid.k_max_resolved*eta
        u,v,w = s.u_hat
        divergence = float(torch.linalg.vector_norm(grid.kx*u+grid.ky*v+grid.kz*w) /
                           torch.linalg.vector_norm(s.u_hat))
        axial = (q[0, :, :, :16].abs().square().sum(dim=(0,1)) / 256**6)
        row = Step(s.n_steps, s.t, dt, sc["K"], .5*self.variance(q, grid),
                   sc["eps_inj"], sc["eps"], -self.scalar_cfg.mean_grad*self.flux(s.u_hat,q,grid),
                   .5*self.diffusion(q,grid,self.scalar_cfg.kappa), divergence, keta, keta,
                   float(axial[0]+2*axial[1:3].sum()), float(2*axial[3:].sum()))
        reference = None
        crossing = prior < 60 <= s.t
        collect = s.t >= 60 and s.n_steps % self.spectrum_stride == 0
        if crossing or collect:
            k, spectrum = (x.numpy() for x in grid.shell_spectrum(s.u_hat))
            if crossing:
                summary = self.spectral_summary(k,spectrum,s.cfg.nu)
                reference = summary["L"], summary["u_rms"], spectrum
            if collect:
                self.spectrum += spectrum
                self.spectrum_count += 1
        return row, reference

    def scalar_at_step(self, step):
        require(step == self.solver.n_steps, "scalar does not match step")
        return self.scalar.theta_hat

    def state_at_step(self, step):
        s, torch = self.solver, self.torch
        q = self.scalar_at_step(step)
        rng = np.random.get_state()
        return dict(u_hat=s.u_hat, theta_hat=q, ou_hat=s.forcing.b_hat,
                    ou_rng=s.forcing._gen.get_state(), ou_freeze=s.forcing._freeze,
                    torch_rng=torch.get_rng_state(), cuda_rng=torch.cuda.get_rng_state(),
                    numpy_rng=(rng[0],rng[1].tolist(),*rng[2:]), python_rng=random.getstate(),
                    config=self.config, controller=vars(s.cfl), last_umax=s.last_umax,
                    last_eps_inj=s.last_eps_inj, schedule=self.guard.reference,
                    sampling_spectrum_sum=self.spectrum.tolist(),
                    sampling_spectrum_count=self.spectrum_count)

    def terminal_spectrum(self):
        require(self.spectrum_count > 0, "missing production sampling spectrum")
        mean = self.spectrum/self.spectrum_count
        summary = self.spectral_summary(np.arange(1,129),mean,self.solver.cfg.nu)
        return mean, summary["eta"]
