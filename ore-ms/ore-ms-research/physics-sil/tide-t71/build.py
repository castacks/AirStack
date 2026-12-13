"""Build the T71 run-local overlay on top of the qualified T69 exporter."""

import subprocess
import sys
from pathlib import Path

source, target = map(Path, sys.argv[1:])
t69 = Path(__file__).resolve().parent.parent / "tide-gpu-qualification" / "t69-production"
subprocess.run([sys.executable, str(t69/"build_export.py"), str(source), str(target)], check=True)


def patch(path, changes):
    path = target / path
    code = path.read_text()
    for old, new in changes:
        if code.count(old) != 1:
            raise ValueError(f"unexpected source for {old}")
        code = code.replace(old, new)
    path.write_text(code)


patch("experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml", [
    ("  nu: 0.0022", "  nu: 0.0024"),
    ("  kappa: 0.0022", "  kappa: 0.0024"),
    ("kappa = nu = 0.0022", "kappa = nu = 0.0024"),
])
patch("experiments/phase_ext/_ext_runner.py", [
    ("import hashlib", "import dataclasses\nimport hashlib\nimport random\nimport shutil\nimport subprocess"),
    ('    spec = SpectrumLogger', '''    def tensor_sha(tensor):
        return hashlib.sha256(memoryview(tensor.contiguous().numpy()).cast("B")).hexdigest()
    manifest = json.loads((out_dir / "manifest.json").read_text())
    initial = {"u_hat": tensor_sha(solver.u_hat.cpu()),
               "theta_hat": tensor_sha(scalar.theta_hat.cpu()),
               "ou_hat": tensor_sha(solver.forcing.b_hat.cpu()),
               "ou_rng": tensor_sha(solver.forcing._gen.get_state().cpu())}
    emit({"kind": "initial", "tensor_sha256": initial,
          "manifest_sha256": sha(out_dir / "manifest.json")})
    spec = SpectrumLogger'''),
    ('    while solver.t < t_end - 1e-12:', '''    dt = 0.0
    while solver.t < t_end - 1e-12:'''),
    ('''            max_frames = math.floor(t_sample / frame_dt + 1e-9) + 1
            per_frame_bytes = 5 * grid.N ** 3 * 4
            # Full five-channel frame budget plus checkpoints and working headroom.
            check_disk(frame_dir, need_gb=(max_frames * per_frame_bytes + 4e9) / 1e9,
                       where="reference-specific export capacity")''',
     '''            max_frames = math.floor((t_sample + 1e-9) / frame_dt) + 1
            budget_bytes = (max_frames * manifest["serialized_frame_bound_bytes"] +
                            manifest["fixed_output_headroom_bytes"])
            local_free = shutil.disk_usage(out_dir).free
            box = manifest.get("box_remote")
            box_free = None
            if box:
                details = subprocess.check_output(["rclone", "about", box, "--json"],
                                                  text=True, timeout=45)
                box_free = int(json.loads(details)["free"])
            elapsed = time.perf_counter() - t0
            projected_seconds = 1.5 * elapsed * t_sample / solver.t + 3 * max_frames + 300
            emit({"kind": "export_admission", "t": solver.t, "reference": reference,
                  "projected_opportunities": max_frames, "budget_bytes": budget_bytes,
                  "local_free_bytes": local_free, "box_free_bytes": box_free,
                  "projected_remaining_seconds": projected_seconds})
            if (budget_bytes > min(local_free, manifest["reserved_scratch_bytes"]) or
                    (box_free is not None and budget_bytes > box_free)):
                raise RuntimeError("measured cadence exceeds storage budget")
            if box and time.time() + projected_seconds >= float(os.environ["T71_COMPUTE_DEADLINE"]):
                raise RuntimeError("measured continuation estimate exceeds compute deadline")'''),
    ('"next_target": frame_next})', '''"rejection_reason": None if keta_now >= 1.5 else "k_eta_and_k_eta_b_below_1.5",
                  "next_target": frame_next})'''),
    ('''    persist(out_dir / "terminal.pt", {
        "u_hat": solver.u_hat.cpu(), "theta_hat": scalar.theta_hat.cpu(),
        "ou_hat": solver.forcing.b_hat.cpu(), "ou_rng": solver.forcing._gen.get_state(),
        "cpu_rng": torch.get_rng_state(), "cuda_rng": torch.cuda.get_rng_state(),
        "step": solver.n_steps, "t": solver.t, "last_umax": solver.last_umax,
        "last_eps_inj": solver.last_eps_inj, "T_L": reference,
        "next_target": frame_next, "seen": frame_seen, "accepted": frame_idx,
        "rejected": frame_skipped, "last_diagnostic_step": solver.n_steps})''', '''    tensors = {"u_hat": solver.u_hat.cpu(), "theta_hat": scalar.theta_hat.cpu(),
               "ou_hat": solver.forcing.b_hat.cpu(), "ou_rng": solver.forcing._gen.get_state(),
               "cpu_rng": torch.get_rng_state(), "cuda_rng": torch.cuda.get_rng_state()}
    np_state = np.random.get_state()
    spectrum = {"times": spec.times, "shells": spec.k.tolist() if spec.k is not None else [],
                "energy": [row.tolist() for row in spec.spectra]}
    terminal = {
        **tensors, "schema": "T71-full-state-v1", "manifest": manifest,
        "manifest_sha256": sha(out_dir / "manifest.json"),
        "tensor_sha256": {k: tensor_sha(v) for k, v in tensors.items()},
        "native_ledger_prefix_sha256": sha(out_dir / "native.jsonl"),
        "solver_config": dataclasses.asdict(solver.cfg), "scalar_config": dataclasses.asdict(scalar_cfg),
        "stepper": "Williamson RK3 integrating factor; Strang scalar half steps",
        "cfl_controller": vars(solver.cfl), "last_dt": dt,
        "numpy_rng": (np_state[0], np_state[1].tolist(), *np_state[2:]),
        "python_rng": random.getstate(), "ou_freeze": getattr(solver.forcing, "_freeze", False),
        "step": solver.n_steps, "t": solver.t, "last_umax": solver.last_umax,
        "last_eps_inj": solver.last_eps_inj, "T_L": reference,
        "schedule": {"start": t_spin_end, "end": t_end, "cadence": frame_dt,
                     "next_target": frame_next, "first_crossing_tolerance": 1e-9},
        "next_target": frame_next, "seen": frame_seen, "accepted": frame_idx,
        "rejected": frame_skipped, "last_diagnostic_step": solver.n_steps,
        "diagnostic_state": {"samples": samp, "spectrum": spectrum,
                             "component_moments": comp_sums, "skew_values": skew_vals,
                             "next_skew": skew_next, "next_checkpoint": ckpt_next,
                             "sentinel_low_since": sentinel_low_since,
                             "a14_aborted": a14_aborted, "spectral_samples": n_spec},
    }
    persist(out_dir / "terminal.pt", terminal)
    if manifest.get("qualification_fixture") is True:
        if t_end >= 1 or cfg.seed != 919001:
            raise RuntimeError("restart probe is restricted to the bounded fixture")
        probe_dt = solver.suggest_dt()
        step_fn(probe_dt)
        probe = {"dt": probe_dt, "t": solver.t, "step": solver.n_steps,
                 "u_hat": tensor_sha(solver.u_hat.cpu()),
                 "theta_hat": tensor_sha(scalar.theta_hat.cpu()),
                 "ou_hat": tensor_sha(solver.forcing.b_hat.cpu()),
                 "ou_rng": tensor_sha(solver.forcing._gen.get_state().cpu())}
        (out_dir / "restart-probe.json").write_text(json.dumps(probe, indent=2))
        solver.t, solver.n_steps = terminal["t"], terminal["step"]
        solver.u_hat.copy_(terminal["u_hat"])
        scalar.theta_hat.copy_(terminal["theta_hat"])
        solver.forcing.b_hat.copy_(terminal["ou_hat"])
        solver.forcing._gen.set_state(terminal["ou_rng"])
        torch.set_rng_state(terminal["cpu_rng"])
        torch.cuda.set_rng_state(terminal["cuda_rng"])'''),
])
