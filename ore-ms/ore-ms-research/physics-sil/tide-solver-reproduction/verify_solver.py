"""Bounded checks of unchanged publisher code. No scientific frames are emitted."""
import argparse
import dataclasses
from hashlib import sha256
import json
import math
from pathlib import Path
import resource
import sys
import time

import torch

HERE = Path(__file__).resolve().parent
SPEC = json.loads((HERE / "verification.json").read_text())


def run(source, out, task):
    sys.path.insert(0, str(source))
    from physics_ext.config_ext import load_ext_config
    from physics_ext.scalar import ScalarTransport
    from solver.diagnostics import k_max_eta
    from solver.grids import SpectralGrid
    from solver.initial_conditions import random_solenoidal
    from solver.solver import PseudoSpectralSolver
    from solver.timestepping import CFLController

    torch.set_num_threads(SPEC["threads"])
    torch.set_num_interop_threads(1)
    torch.use_deterministic_algorithms(True)
    case = source / "experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml"
    cfg, _, scalar, _ = load_ext_config(case)
    cfg.solver.device = "cpu"
    cfg.solver.N = SPEC[task]["N"]
    cfg.seed = SPEC["manufactured"]["test_seed"]
    cfg.solver.forcing.ou_seed += cfg.seed
    n = cfg.solver.N
    dims = (-3, -2, -1)
    shape = (n,) * 3

    def fft(x):
        return torch.fft.rfftn(x, dim=dims)

    def physical(x):
        return torch.fft.irfftn(x, s=shape, dim=dims)

    def pair(seed=cfg.seed):
        g = SpectralGrid(n, "cpu", cfg.solver.dtype)
        u = random_solenoidal(g, seed=seed, k_p=cfg.k_p, u_rms=cfg.u_rms,
                              spectrum_power=cfg.ic_spectrum_power)
        f = dataclasses.replace(cfg.solver.forcing, ou_seed=1234 + seed)
        solver = PseudoSpectralSolver(dataclasses.replace(cfg.solver, forcing=f), u)
        torch.manual_seed(scalar.seed)
        theta = fft(torch.randn(shape, dtype=g.rdtype)).unsqueeze(0) * scalar.b_rms
        return solver, ScalarTransport(g, scalar, theta)

    def advance(p, dt):
        solver, tracer = p
        tracer.step(solver.velocity_physical(), dt / 2)
        solver.step(dt)
        tracer.step(solver.velocity_physical(), dt / 2)

    def divergence(s):
        ux, uy, uz = s.u_hat
        div = s.grid.kx * ux + s.grid.ky * uy + s.grid.kz * uz
        return float(torch.linalg.vector_norm(div) / torch.linalg.vector_norm(s.u_hat))

    def tensor_hash(t):
        return sha256(t.numpy().tobytes()).hexdigest()

    def state(p):
        s, q = p
        return {"u":s.u_hat, "theta":q.theta_hat, "forcing":s.forcing.b_hat,
                "rng":s.forcing._gen.get_state(), "t":s.t, "step":s.n_steps,
                "umax":s.last_umax, "inj":s.last_eps_inj}

    def restore(p, value):
        s, q = p
        for tensor, field in ((s.u_hat,"u"),(q.theta_hat,"theta"),(s.forcing.b_hat,"forcing")):
            tensor.copy_(value[field])
        s.forcing._gen.set_state(value["rng"])
        s.t, s.n_steps, s.last_umax, s.last_eps_inj = (value[k] for k in ("t","step","umax","inj"))

    if task == "timing":
        p = pair()
        durations, dt = [], []
        for _ in range(SPEC[task]["steps"]):
            start = time.perf_counter()
            dt.append(p[0].suggest_dt())
            advance(p, dt[-1])
            durations.append(time.perf_counter() - start)
        final = p[0].scalars()
        report = {"N":n, "t":p[0].t, "steps":p[0].n_steps, "dt":dt,
                  "seconds_per_step":durations, "peak_rss_KiB":resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  "relative_divergence":divergence(p[0]), "energy_diagnostics":final,
                  "kmax_eta_at_stop":k_max_eta(p[0].grid.k_max_resolved, final["eps"], cfg.solver.nu),
                  "scientific_frames":0}
        assert all(math.isfinite(v) for v in final.values())
    elif task == "convergence":
        # The publisher's scalar Strang test is CUDA-only. Recreate its
        # step-halving comparison on CPU with the same check and fixture settings.
        n = 24
        shape = (n,) * 3
        g = SpectralGrid(n, "cpu", "fp64")
        c = dataclasses.replace(cfg.solver, N=n, nu=.01, cfl=1.,
                                forcing=dataclasses.replace(cfg.solver.forcing, type="none"))
        ic = random_solenoidal(g, seed=0, k_p=3, u_rms=.7)
        torch.manual_seed(1)
        initial = fft(torch.randn(shape, dtype=torch.float64)).unsqueeze(0)
        def evolve(step):
            p = (PseudoSpectralSolver(dataclasses.replace(c, dt_max=step), ic),
                 ScalarTransport(g, dataclasses.replace(scalar, kappa=0., mean_grad=0.), initial))
            for _ in range(round(.4 / step)):
                advance(p, step)
            return p[1].theta_hat.clone()

        ref = evolve(.00125)
        dt = [.02, .01, .005]
        error = [float(torch.linalg.vector_norm(evolve(v) - ref)) for v in dt]
        order = [math.log2(a / b) for a, b in zip(error, error[1:])]
        report = {"N":n, "dt":dt, "reference_dt":.00125, "end_time":.4, "errors":error,
                  "orders":order, "publisher_min_order":1.7, "device":"cpu"}
        assert min(order) > 1.7, report
    else:
        grid = SpectralGrid(n, "cpu", cfg.solver.dtype)
        axis = torch.arange(n, dtype=torch.float64) * (2 * math.pi / n)
        z, y, x = torch.meshgrid(axis, axis, axis, indexing="ij")
        field = torch.cos(2*x) + 0.2*torch.sin(3*z)
        errors = {"fft_periodic":float((physical(fft(field))-field).abs().max())}
        from physics_ext.operators_ext import scalar_gradient_phys
        gradient = scalar_gradient_phys(fft(field), grid)
        exact = torch.stack([-2*torch.sin(2*x), torch.zeros_like(y), 0.6*torch.cos(3*z)])
        errors["spectral_axes"] = float((gradient-exact).abs().max())
        dt, total = .001, .02
        for mode in ("advection_diffusion", "vertical_source"):
            u = torch.zeros((3,*shape), dtype=torch.float64)
            active = dataclasses.replace(scalar, mean_grad=0)
            if mode == "vertical_source":
                u[2] = .2*torch.cos(x)
                active = scalar
                initial = torch.zeros_like(x)
                truth = .2*torch.cos(x) * math.expm1(-active.kappa*total)/active.kappa
            else:
                u[0] = .3
                initial = torch.cos(2*x)
                truth = math.exp(-4*active.kappa*total)*torch.cos(2*(x-.3*total))
            tr = ScalarTransport(grid, active, fft(initial).unsqueeze(0))
            for _ in range(20):
                tr.step(u, dt)
            errors[mode] = float((physical(tr.theta_hat[0])-truth).abs().max())
        cfl = CFLController(cfg.solver.cfl, grid.dx, cfg.solver.dt_max)
        cfl_dt = cfl(100.,0.)
        assert 0 < cfl_dt <= cfg.solver.cfl*grid.dx/100.
        assert cfl(0.,0.004,0.006) == .002

        # Manufactured restart fixture. The publisher CLI checkpoint is not this state.
        first, second, third = pair(), pair(), pair(cfg.seed+1)
        equal_initial = tensor_hash(first[0].u_hat) == tensor_hash(second[0].u_hat)
        different_initial = tensor_hash(first[0].u_hat) != tensor_hash(third[0].u_hat)
        common_scalar = tensor_hash(first[1].theta_hat) == tensor_hash(third[1].theta_hat)
        trial_dt = SPEC["manufactured"]["forced_dt"]
        for _ in range(3):
            for p in (first,second,third):
                advance(p, trial_dt)
        different_forcing = tensor_hash(first[0].forcing.b_hat) != tensor_hash(third[0].forcing.b_hat)
        checkpoint = out.with_name("verification-state.pt")
        torch.save(state(second), checkpoint)
        reloaded = pair()
        restore(reloaded, torch.load(checkpoint, weights_only=True))
        saved_equal = all(torch.equal(state(second)[key], state(reloaded)[key])
                          for key in ("u","theta","forcing","rng"))
        for _ in range(3):
            advance(first, trial_dt)
            advance(reloaded, trial_dt)
        base, continued = state(first), state(reloaded)
        restart_equal = all(torch.equal(base[k], continued[k]) if torch.is_tensor(base[k])
                            else base[k] == continued[k] for k in base)
        errors["relative_divergence"] = divergence(first[0])
        tests = {"same_seed_IC":equal_initial, "different_velocity_IC":different_initial,
                 "shared_scalar_IC":common_scalar, "different_OU_state":different_forcing,
                 "saved_state_fields_equal":saved_equal, "resume_bitwise_equal":restart_equal,
                 "CFL_bound_and_target_landing":True}
        report = {"errors":errors, "checks":tests, "N":n, "state_step":base["step"],
                  "u_sha256":tensor_hash(base["u"]), "theta_sha256":tensor_hash(base["theta"])}
        assert max(errors.values()) <= SPEC["manufactured"]["error_budget"] and all(tests.values()), report
    report["torch"] = torch.__version__
    out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("task", choices=("manufactured", "timing", "convergence"))
    a = p.parse_args()
    run(a.source, a.output, a.task)
