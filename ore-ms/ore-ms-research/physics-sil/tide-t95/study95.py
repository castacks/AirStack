"""Run the fixed independent T95 roster using the frozen T94 components."""
import argparse
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys

import numpy as np
from scipy.special import expit

HERE = Path(__file__).resolve().parent
T94 = HERE.parent / "tide-t94"
sys.path.insert(0, str(T94))
import optics
from reliability import MODES, features
from study94 import TEMPLATE

HORIZON = 2.
SIZE = 192
GEOMETRIES = ("full", "partial")
BANDS = ("red", "green", "blue", "lwir")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def verify_freeze():
    for folder, manifest in ((HERE, "PROTOCOL.sha256"), (HERE, "FROZEN_SHA256SUMS.txt"),
                             (T94, "SOURCE_SHA256SUMS.txt")):
        subprocess.run(["sha256sum", "--quiet", "-c", manifest], cwd=folder, check=True)
    frozen = read(T94 / "results.json")
    if not all(frozen["qualified_modalities"].values()):
        raise ValueError("Unqualified T94 calibration")
    coefficients = np.array([frozen["model"][mode]["coefficients"] for mode in MODES])
    rows = [r for r in read(T94 / "development-records.json") if r["geometry"] in GEOMETRIES]
    checks = {}
    penalty = np.diag([0, 1, 1, 1, 1])
    for i, mode in enumerate(MODES):
        x = np.array([r["model_features"][i] for r in rows])
        y = np.array([r["future"][i]["correct"] for r in rows])
        beta = coefficients[i]
        p = expit(x @ beta)
        residual = float(np.max(np.abs(x.T @ (p-y) + penalty @ beta)))
        eigenvalue = float(np.linalg.eigvalsh((x.T * (p*(1-p))) @ x + penalty)[0])
        if residual > 1e-6 or eigenvalue <= 0:
            raise ValueError(f"T94 ridge stationarity failed for {mode}")
        checks[mode] = {"gradient_inf": residual, "hessian_min_eigenvalue": eigenvalue}
    return coefficients, checks


def roster():
    return [(10000000+i, GEOMETRIES[i // (SIZE//2)]) for i in range(SIZE)]


def verify_roster():
    offsets = (0, 100000, 200000, 300000)
    seeds = {seed+offset for seed, _ in roster() for offset in offsets}
    previous = {row["id"]+offset for split in ("development", "calibration", "holdout")
                for row in read(T94 / f"{split}-records.json") for offset in offsets}
    low, high = read(HERE / "rejected-attempt.json")["original_slot_range"]
    previous.update(seed+offset for seed in range(low, high+1) for offset in offsets)
    if len(seeds) != SIZE*len(offsets) or seeds & previous:
        raise ValueError("Evaluation RNG seed overlap")


def crps(samples, truth):
    """Equal-mass ensemble CRPS including the diagonal in the pair term."""
    n = samples.shape[-1]
    weights = (2*np.arange(n) + 1 - n) / n**2
    return np.abs(samples-truth).mean(axis=-1) - np.sort(samples, axis=-1) @ weights


@lru_cache(maxsize=2)
def roi_paths(kind, surface):
    _, first, paths = optics.scene(kind)
    path, counts = np.unique(paths[first == surface], return_counts=True)
    return path, counts / counts.sum()


def roi_signal(kind, scene, values):
    planes = []
    lo, hi = optics.thermal_window()
    for surface in ("target", "background"):
        path, weights = roi_paths(kind, surface)
        electrons, thermal = optics.signal(scene[surface], path, values[..., None])
        rgb = electrons.mean(axis=-1) @ weights / optics.t87.P["rgb"]["saturation_e"]
        lwir = ((thermal-lo) @ weights) / (hi-lo)
        planes.append(np.stack((rgb, lwir), axis=-1))
    return planes[0]-planes[1]


def project(kind, scene, values):
    fields = {"burden": values}
    for name, band in zip(BANDS, optics.t87.bands(), strict=True):
        transmission, _ = optics.t87.attenuation(band, 10., values, .024)
        fields[f"tau_{name}"] = -np.log(transmission @ band.weight / band.weight.sum())
    contrast, cnr = optics.contrast(scene, values)
    roi = roi_signal(kind, scene, values)
    for i, mode in enumerate(MODES):
        fields[f"contrast_{mode}"] = contrast[..., i]
        fields[f"cnr_{mode}"] = cnr[..., i]
        fields[f"roi_{mode}"] = roi[..., i]
    return fields


def realize(seed, kind, beta):
    material_rng = np.random.default_rng(seed+100000)
    rho = float(material_rng.uniform(*optics.RGB[1]))
    dt = float(material_rng.uniform(*optics.DT[1]))
    scene = optics.materials(rho, dt)
    atmosphere = random.Random(seed)
    x = optics.stationary(atmosphere, optics.CONFIG["sigma"], optics.MODEL.size)
    issue = optics.burden(x, 0.)
    codes, _ = optics.render("full", scene, issue, seed+200000)
    current = optics.observed_contrast(codes, "full")
    issued = TEMPLATE | {"id": f"t95-{seed}", "codes": codes[12,16].tolist()}
    post = optics.condition(issued)
    samples = np.array([post["prior_burden_samples"][1], post["burden_samples"][0],
                        post["burden_samples"][1]])
    if samples.shape != (3,128):
        raise ValueError("Unexpected frozen M08 forecast support")
    predictions = project(kind, scene, samples)
    probabilities = np.stack([
        expit(features(predictions[f"contrast_{mode}"]/optics.LIMITS[i]-1,
                       current[i]/optics.LIMITS[i]-1, kind=="partial") @ beta[i]).mean(axis=-1)
        for i, mode in enumerate(MODES)])

    step = optics.transition(HORIZON, optics.CONFIG["tau_s"], optics.CONFIG["sigma"])
    future = optics.burden(optics.advance(x, optics.ZERO, step, atmosphere), HORIZON)
    target, masks = optics.render(kind, scene, future, seed+300000)
    observed = optics.observed_contrast(target, kind)
    truth = project(kind, scene, np.asarray(future))
    transfer = {}
    for name, draws in predictions.items():
        value = float(truth[name])
        measured = float(observed[MODES.index(name[4:])]) if name.startswith("roi_") else value
        transfer[name] = {"latent": value, "observed": measured,
                          "mean": draws.mean(axis=-1).tolist(),
                          "sd": draws.std(axis=-1).tolist(),
                          "crps": crps(draws, measured).tolist()}
    return {"id": seed, "geometry": kind, "horizon_s": HORIZON, "rho": rho, "delta_K": dt,
            "issue_burden": issue, "issue_codes": issued["codes"], "issue_roi": current.tolist(),
            "forecaster_status": post["status"], "fallback_reason": post["reason"],
            "ess": post["conditioning_ess"], "burden_samples": samples.tolist(),
            "intrinsic_contrast": optics.contrast(scene, 0.)[0].tolist(),
            "predictions": probabilities.tolist(), "future": optics.proposals(target, masks, kind),
            "transfer": transfer}


def main(output):
    from summarize import summarize

    if output.exists():
        raise FileExistsError(output)
    coefficients, checks = verify_freeze()
    verify_roster()
    validity = optics.preflight()
    rows = [realize(seed, kind, coefficients) for seed, kind in roster()]
    report = summarize(rows) | {"protocol_sha256": digest(HERE / "PROTOCOL.md"),
                               "freeze_sha256": digest(HERE / "FROZEN_SHA256SUMS.txt"),
                               "solver_sha256": digest(T94 / "reliability.py"),
                               "solver_stationarity": checks, "beta": coefficients.tolist(),
                               "preflight_max_tau": validity}
    output.mkdir()
    with (output / "paired-results.jsonl").open("w") as stream:
        for row in rows:
            stream.write(json.dumps(row, allow_nan=False) + "\n")
    (output / "results.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
