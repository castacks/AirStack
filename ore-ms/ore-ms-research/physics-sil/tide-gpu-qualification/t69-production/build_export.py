"""Build a run-local publisher overlay, leaving the verified tree intact."""
import shutil
import sys
from pathlib import Path

source, target = map(Path, sys.argv[1:])
shutil.copytree(source, target)

def patch(path, changes):
    p = target / path
    s = p.read_text()
    for old, new in changes:
        assert s.count(old) == 1, old
        s = s.replace(old, new)
    p.write_text(s)

patch("experiments/phase_ext/_ext_runner.py", [
    ("import sys", "import sys\nimport hashlib\nimport json\nimport math\nimport os"),
    ("frame_fn=None) -> dict:", "frame_fn=None, scalar_state=None) -> dict:"),
    ('    spec = SpectrumLogger', '''    from physics_ext.diagnostics_ext import buoyancy_flux, scalar_variance, scalar_dissipation
    scalar, scalar_cfg = scalar_state
    evidence = (out_dir / "native.jsonl").open("x", buffering=1)
    def emit(row):
        evidence.write(json.dumps(row, allow_nan=False) + "\\n")
    def sha(path):
        with path.open("rb") as stream:
            return hashlib.file_digest(stream, "sha256").hexdigest()
    def persist(path, record):
        temp = path.with_suffix(".partial")
        with temp.open("xb") as stream:
            torch.save(record, stream)
            stream.flush()
            os.fsync(stream.fileno())
        temp.rename(path)
        emit({"kind": "payload", "file": str(path.relative_to(out_dir)),
              "bytes": path.stat().st_size, "sha256": sha(path)})
    spec = SpectrumLogger'''),
    ("    frame_next = t_spin_end if frame_dt != float(\"inf\") else float(\"inf\")",
     """    frame_next = float("inf")
    reference = None"""),
    ('    if frame_dt != float("inf"):', '    if frame_every_tl > 0:'),
    ("        n_frame_est = int(t_sample / frame_dt) + 2\n        check_disk(frame_dir, need_gb=estimate_run_bytes(cfg.solver.N, 0, cfg.solver.dtype,\n                   n_frame_est) / 1e9, where=f\"{cfg.name} frames\")",
     '        check_disk(frame_dir, need_gb=2.0, where="export initialization")'),
    ("        dt = solver.suggest_dt", "        previous_t = solver.t\n        dt = solver.suggest_dt"),
    ("        if in_sampling:\n            samp", """        if in_sampling and reference is None:
            k_ref, e_ref = grid.shell_spectrum(solver.u_hat)
            summary = spectral_summary(k_ref.numpy(), e_ref.numpy(), cfg.solver.nu)
            reference = summary["L"] / summary["u_rms"]
            frame_dt = frame_every_tl * reference
            if not math.isfinite(frame_dt) or frame_dt <= cfg.solver.dt_max:
                raise RuntimeError("invalid turnover reference or cadence smaller than timestep cap")
            frame_next = t_spin_end
            max_frames = math.floor(t_sample / frame_dt + 1e-9) + 1
            per_frame_bytes = 5 * grid.N ** 3 * 4
            # Full five-channel frame budget plus checkpoints and working headroom.
            check_disk(frame_dir, need_gb=(max_frames * per_frame_bytes + 4e9) / 1e9,
                       where="reference-specific export capacity")
            emit({"kind": "reference", "step": solver.n_steps, "t": solver.t,
                  "L_int": summary["L"], "u_rms": summary["u_rms"], "T_L": reference,
                  "cadence": frame_dt, "max_frames": max_frames,
                  "k": k_ref.tolist(), "E": e_ref.tolist()})
        theta = scalar.theta_hat
        u = solver.u_hat
        div = torch.linalg.vector_norm(grid.kx*u[0] + grid.ky*u[1] + grid.kz*u[2])
        relative_div = float(div / torch.linalg.vector_norm(u))
        if not math.isfinite(relative_div) or relative_div > 2e-12:
            raise RuntimeError("non-solenoidal or nonfinite velocity")
        emit({"kind": "step", "step": solver.n_steps, "previous_t": previous_t, "dt": dt,
              **sc, "divergence": relative_div,
              "scalar_variance": scalar_variance(theta, grid),
              "scalar_production": -scalar_cfg.mean_grad * buoyancy_flux(u, theta, grid),
              "scalar_diffusion": .5 * scalar_dissipation(theta, grid, scalar_cfg.kappa)})
        if in_sampling:
            samp"""),
    ("            frame_next += frame_dt", """            target = frame_next
            frame_next = t_spin_end + (frame_seen + 1) * frame_dt"""),
    ("            if keta_now < 1.5:", """            if not math.isfinite(keta_now):
                raise RuntimeError("nonfinite frame resolution")
            emit({"kind": "opportunity", "opportunity": frame_seen - 1, "target": target,
                  "step": solver.n_steps, "previous_t": previous_t, "t": solver.t,
                  "k_eta": keta_now, "k_eta_b": keta_now,
                  "accepted": keta_now >= 1.5, "frame": frame_idx if keta_now >= 1.5 else None,
                  "next_target": frame_next})
            if keta_now < 1.5:"""),
    ('                torch.save(rec_f, frame_dir / f"frame{frame_idx:03d}.pt")',
     '''                check_disk(frame_dir, need_gb=2.0, where="frame write")
                persist(frame_dir / f"frame{frame_idx:03d}.pt", rec_f)'''),
    ("    csv.close(); spec.save()", """    persist(out_dir / "terminal.pt", {
        "u_hat": solver.u_hat.cpu(), "theta_hat": scalar.theta_hat.cpu(),
        "ou_hat": solver.forcing.b_hat.cpu(), "ou_rng": solver.forcing._gen.get_state(),
        "cpu_rng": torch.get_rng_state(), "cuda_rng": torch.cuda.get_rng_state(),
        "step": solver.n_steps, "t": solver.t, "last_umax": solver.last_umax,
        "last_eps_inj": solver.last_eps_inj, "T_L": reference,
        "next_target": frame_next, "seen": frame_seen, "accepted": frame_idx,
        "rejected": frame_skipped, "last_diagnostic_step": solver.n_steps})
    evidence.flush()
    os.fsync(evidence.fileno())
    evidence.close()
    csv.close(); spec.save()"""),
])
patch("experiments/phase_ext/run_scalar_hit.py", [
    ("    a = ap.parse_args()", """    a = ap.parse_args()
    if torch.cuda.mem_get_info()[0] < 18 * 2**30:
        raise RuntimeError("minimum free VRAM gate")
    torch.cuda.set_per_process_memory_fraction(.55)
    torch.use_deterministic_algorithms(True, warn_only=True)"""),
    ("frame_T_L=a.T_L, frame_fn=frame_fn)", "frame_T_L=a.T_L, frame_fn=frame_fn, scalar_state=(scal, scal_cfg))"),
])
