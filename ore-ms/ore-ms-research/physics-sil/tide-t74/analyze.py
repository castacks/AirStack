"""Reproduce the preregistered T74 CPU-only analysis from verified T71 bytes."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.special import ndtr
import torch

HERE = Path(__file__).resolve().parent
N = 256
MODES = np.arange(N // 2 + 1)
PARSEVAL = np.ones(len(MODES))
PARSEVAL[1:-1] = 2
BANDS = [slice(0, 3), slice(3, 16)]
LAGS = [1, 5, 10, 20, 40]
SHIFTS = [8, 16, 32, 64]
INDEX_HASH = "d2bfd03b29dc4d917a9f73604778021275529bc194e6a80b6c85d336431f981e"
LEDGER_HASH = "b639a4b6981c9f0ab6e8c0ac95559ced64d48bb3c1dbb19f76b77cacc8e5c106"
BOX = np.exp(2j * np.pi * np.arange(16)[:, None] * MODES / N).mean(axis=0)
LOW = np.array(json.loads((HERE.parents[1] / "m08/config.json").read_text())["weights"])


def digest(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def load(run):
    if digest(run / "artifacts.sha256") != INDEX_HASH:
        raise ValueError("T71 archive index hash mismatch")
    manifest = dict((name.removeprefix("./"), checksum) for checksum, name in
                    (line.split(maxsplit=1) for line in (run / "artifacts.sha256").read_text().splitlines()))
    if digest(run / "native.jsonl") != LEDGER_HASH or manifest["native.jsonl"] != LEDGER_HASH:
        raise ValueError("T71 ledger hash mismatch")
    rows = [json.loads(line) for line in (run / "native.jsonl").read_text().splitlines()]
    frames = [row for row in rows if row["kind"] == "opportunity"]
    times = np.array([row["t"] for row in frames])
    if len(times) != 182 or not all(row["accepted"] for row in frames) or not np.all(np.diff(times) > 0):
        raise ValueError("T71 opportunity roster mismatch")
    rng = np.random.default_rng(7202)
    rng.integers(256, size=(3, 2048))
    z, y, x = rng.integers(256, size=(256, 3)).T
    signal = []
    for i, row in enumerate(frames):
        name = f"frames/frame{i:03d}.pt"
        if digest(run / name) != manifest[name]:
            raise ValueError(f"T71 archived member mismatch: {name}")
        frame = torch.load(run / name, map_location="cpu", weights_only=True, mmap=True)
        if frame["t"] != row["t"] or frame["frame"] != i:
            raise ValueError(f"T71 frame identity mismatch: {name}")
        signal.append(frame["theta"][z, y, :].numpy().astype(np.float64))
    return times, np.stack(signal), z, x


def pearson(x, y):
    x, y = x.ravel(), y.ravel()
    return float(np.corrcoef(x, y)[0, 1])


def crps(y, mean, sd):
    z = (y - mean) / sd
    return (sd * (z * (2 * ndtr(z) - 1) + np.sqrt(2 / np.pi) * np.exp(-z*z/2)
                  - 1 / np.sqrt(np.pi))).mean().item()


def moments(coeff, issue, target):
    a, b = coeff[issue], coeff[target]
    cross = (a.conj() * b).mean(axis=1) * PARSEVAL
    return cross, (abs(a)**2).mean(axis=1) * PARSEVAL, (abs(b)**2).mean(axis=1) * PARSEVAL


def covariance(stats, dt, speed):
    cross, issue, target = stats
    phase = np.exp(2j*np.pi*dt[:, None]*speed*MODES)
    return np.array([(cross*phase)[:, band].sum() /
                     np.sqrt(issue[:, band].sum()*target[:, band].sum()) for band in BANDS])


def kernel(power, shift):
    return np.cos(2 * np.pi * np.asarray(shift)[..., None] * MODES / N) @ power / power.sum()


def fits(times, coeff, cal):
    calibration = []
    for offset in LAGS[:2]:
        issue = np.flatnonzero(cal[:-offset] & cal[offset:])
        calibration.append((times[issue + offset] - times[issue], moments(coeff, issue, issue + offset)))
    speeds = np.linspace(-.5, .5, 2001)
    loss = np.zeros(len(speeds))
    for dt, (cross, a, b) in calibration:
        norm = np.sqrt(a[:, 1:3].sum(axis=0)*b[:, 1:3].sum(axis=0))
        phase = 2*np.pi*dt[:, None]*MODES[1:3]
        loss -= ((np.exp(1j*speeds[:, None, None]*phase)*cross[:, 1:3]).sum(axis=1).real/norm).sum(axis=1)
    speed_index = int(loss.argmin())
    speed = speeds[speed_index]
    grid = np.geomspace(.1, 30, 500)
    costs = np.zeros((len(grid), 2))
    for dt, stats in calibration:
        obs = covariance(stats, dt, speed).real
        costs += (np.exp(-dt/grid[:, None]).mean(axis=1)[:, None]-obs)**2
    one = costs.sum(axis=1).argmin()
    two = costs.argmin(axis=0)
    boundary = speed_index in (0, len(speeds)-1) or any(i in (0, len(grid)-1) for i in [one, *two])
    return speed, {"S": grid[[one, one]], "ST": grid[two]}, bool(boundary)


def analyze(times, lines, z, x):
    cal = (times >= 40) & (times < 45)
    low_slab = z < 64
    held_slab = (z >= 128) & (z < 192)
    point = lines[:, np.arange(len(z)), x]
    segment = lines[:, np.arange(len(z))[:, None], (x[:, None]+np.arange(16)) % N].mean(axis=-1)
    coeff = np.fft.rfft(lines, axis=-1)/N
    offset = coeff[cal][:, low_slab, 0].real.mean()
    coeff[:, :, 0] -= offset
    power = abs(coeff)**2 * PARSEVAL
    np.testing.assert_allclose(power.sum(axis=-1), ((lines-offset)**2).mean(axis=-1), rtol=1e-12)
    np.testing.assert_allclose(np.fft.irfft(coeff*BOX*N, n=N, axis=-1)[:, np.arange(len(z)), x]+offset,
                               segment, rtol=1e-7, atol=1e-12)
    obs = np.stack([point, segment])
    means = obs[:, cal][:, :, low_slab].mean(axis=(1, 2))
    sd = point[cal][:, low_slab].std()
    spectrum = power[cal][:, low_slab].mean(axis=(0, 1))
    model_power = spectrum.copy()
    model_power[:3] = spectrum[:3].sum()*LOW
    model_power[16:] = 0
    speed, taus, boundary = fits(times, coeff[:, low_slab], cal)
    weights = [model_power, model_power*abs(BOX)**2]
    phase_at_start = np.exp(2j*np.pi*x[:, None]*MODES/N)

    def assess(mask, selected):
        spatial_power = power[mask][:, selected].mean(axis=(0, 1))
        centered = spatial_power.copy()
        centered[0] -= coeff[mask][:, selected, 0].real.mean()**2
        spatial_dns = kernel(centered, SHIFTS)
        temporal = []
        for lag in LAGS:
            issue = np.flatnonzero(mask[:-lag] & mask[lag:])
            if len(issue) < 8:
                temporal.append({"lag": lag, "pairs": len(issue)})
                continue
            end = issue+lag
            dt = times[end]-times[issue]
            stats = moments(coeff[:, selected], issue, end)
            aligned = covariance(stats, dt, speed)
            y0, y1 = obs[:, issue][:, :, selected], obs[:, end][:, :, selected]
            rho = [pearson(a, b) for a, b in zip(y0, y1)]
            row = dict(lag=lag, pairs=len(issue), delta_t=[dt.min(), dt.mean(), dt.max()],
                       band=aligned.real.tolist(), quadrature=aligned.imag.tolist(), rho=rho,
                       aggregation=rho[1]-rho[0])
            phase = 2*np.pi*dt[:, None]*speed*MODES
            advance = np.exp(-1j*phase)
            for name, tau in taus.items():
                decay = np.exp(-dt[:, None]/tau)
                factors = np.zeros_like(advance.real)
                for i, band in enumerate(BANDS):
                    factors[:, band] = decay[:, i, None]
                innovation = (coeff[end][:, selected] -
                              (factors*advance)[:, None, :]*coeff[issue][:, selected])
                band_residual = (innovation*phase_at_start[selected]*PARSEVAL).real
                dep = pearson(*(band_residual[:, :, band].sum(axis=-1) for band in BANDS))
                correlations = np.array([(factors*advance.real)@w/w.sum() for w in weights])
                score = [crps(y1[i], means[i]+r[:, None]*(y0[i]-means[i]),
                              np.sqrt(w.sum()*(1-r*r))[:, None])/sd
                         for i, (r, w) in enumerate(zip(correlations, weights))]
                pred = correlations.mean(axis=1)
                row[name] = dict(band=decay.mean(axis=0).tolist(), rho=pred.tolist(),
                                 aggregation=float(pred[1]-pred[0]), crps=score, innovation_corr=dep)
            temporal.append(row)
        energy = power[mask][:, selected].mean(axis=1)
        band_energy = [energy[:, band].sum(axis=1) for band in BANDS]
        return dict(spatial_dns=spatial_dns.tolist(), spatial_model=kernel(model_power, SHIFTS).tolist(),
                    total_energy=float(energy.sum(axis=1).mean()),
                    band_energy=[float(v.mean()) for v in band_energy],
                    omitted_fraction=float(energy[:, 16:].sum()/energy.sum()),
                    energy_correlation=pearson(*band_energy), temporal=temporal)

    def metrics(cohort):
        chosen = cohort["temporal"][:3]
        if any("S" not in row for row in chosen):
            return None
        out = {}
        for name in taus:
            out[name] = [
                np.mean([np.mean(np.abs(np.array(row[name]["band"])-row["band"])) for row in chosen]).item(),
                np.mean([abs(row[name]["aggregation"]-row["aggregation"]) for row in chosen]).item(),
                np.mean([np.mean(row[name]["crps"]) for row in chosen]).item(),
            ]
        out["S_minus_ST"] = (np.array(out["S"])-out["ST"]).tolist()
        out["spatial_max"] = max(abs(a-b) for a, b in zip(cohort["spatial_dns"], cohort["spatial_model"]))
        return out

    all_lines = np.ones(len(z), dtype=bool)
    holdout = times >= 45
    cohorts = {
        "calibration": assess(cal, low_slab),
        "holdout": assess(holdout, all_lines),
        "low_slab": assess(holdout, low_slab),
        "held_slab": assess(holdout, held_slab),
        "45–50": assess(holdout & (times < 50), all_lines),
        "50–55": assess((times >= 50) & (times < 55), all_lines),
        "55–60": assess(times >= 55, all_lines),
        "45–55": assess(holdout & (times < 55), all_lines),
    }
    deletions = [assess(holdout & ~((times >= start) & (times < start+2.2)), all_lines)
                 for start in np.arange(45, 60, 2.2)]
    summaries = {k: metrics(v) for k, v in cohorts.items()}
    blocks = [m for cohort in deletions if (m := metrics(cohort)) is not None]
    primary = summaries["holdout"]
    sensitivity = [summaries[k] for k in ("45–55", "55–60", "low_slab", "held_slab")] + blocks
    enough = len(blocks) >= 3 and all(m is not None for m in sensitivity)
    temporal = (enough and not boundary and np.all(np.array(primary["S_minus_ST"]) >= [.02, .01, .002])
                and all(min(m["S_minus_ST"]) > 0 for m in sensitivity))
    spatial = enough and all(m["S"][0] <= .05 and m["S"][1] <= .02 and m["spatial_max"] <= .10
                             for m in [primary, summaries["45–55"], summaries["low_slab"],
                                       summaries["held_slab"], *blocks])
    decision = ("BAND-DEPENDENT RELAXATION SUPPORTED" if temporal else
                "SPATIAL ENRICHMENT SUFFICIENT WITHIN EXPLORATORY LIMITS" if spatial else
                "SPECTRAL RELAXATION NOT IDENTIFIABLE")
    frame_energy = power.mean(axis=1)
    return dict(disposition=decision, archive_index_sha256=INDEX_HASH, input_ledger_sha256=LEDGER_HASH,
                protocol_sha256=digest(HERE / "PROTOCOL.md"), frames=len(times), calibration_line_count=int(low_slab.sum()),
                held_line_count=int(held_slab.sum()), speed=speed, tau={k: v.tolist() for k, v in taus.items()},
                boundary=boundary, shifts=SHIFTS, model_power=model_power[:16].tolist(),
                cohorts=cohorts, summaries=summaries, deletions=deletions, block_metrics=blocks,
                frame_energy=dict(t=times.tolist(), low=frame_energy[:, :3].sum(axis=1).tolist(),
                                  added=frame_energy[:, 3:16].sum(axis=1).tolist(),
                                  omitted=frame_energy[:, 16:].sum(axis=1).tolist()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(2)
    result = analyze(*load(args.run))
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
