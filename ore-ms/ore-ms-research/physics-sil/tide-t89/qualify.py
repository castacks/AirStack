"""T89 fixed-ray likelihood comparison and analytically declared PF1 sampling."""
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.special import ndtr
from scipy.stats import poisson

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t88"))
from adapter import PF, ROOT, camera_and_hits, format_codes, t87

sys.path.insert(0, str(ROOT / "m07"))
from estimate import estimate, model
from forward import CONFIG

BURDENS = (0., .5, 1.)
SEED = 8701
RANGE = 10.
HALF = .60


def geometry():
    camera, _, old_hits, _, _ = camera_and_hits(False)
    _, scene = t87.geometry()
    background, = [entry for entry in scene if entry[0].id == "background"]
    target = t87.Rectangle("target", (0, 0, RANGE), (HALF, HALF), "target", True)
    common = old_hits != "absent"
    seen = np.zeros_like(common)
    paths = np.zeros(common.shape)
    for r, c in zip(*np.nonzero(common), strict=True):
        _, first, distance = t87.hits(camera, camera.ray(c, r),
                                     ((target, target.center), background))
        seen[r, c] = first.target
        paths[r, c] = distance
    r, c = np.indices(common.shape)
    reference = (abs(r-12)*.5 <= HALF) & (abs(c-16)*.5 <= HALF)
    slant = RANGE*np.sqrt(1+((r-12)/20)**2+((c-16)/20)**2)
    error = float(np.max(abs(paths[seen]-slant[reference])))
    assert np.array_equal(seen, reference) and error <= 1e-12
    assert (common.sum(), seen.sum(), paths[12, 16]) == (35, 9, 10)
    return {"raster_rays": 825, "common_rays": 35, "target_hits": 9, "background_hits": 26,
            "target_row_col": np.argwhere(seen).tolist(), "max_target_slant_error_m": error,
            "center_first_hit": "target", "path_m": 10, "half_extent_m": HALF,
            "minimum_component": PF["frontends"]["minimum_component"]}


def reference_signal(burden, bands):
    surface = t87.FIX["surfaces"]["target"]
    ambient = t87.LWIR["ambient_K"]
    black = lambda w, temp: 1.1910429723971884e8/(w**5*math.expm1(14387.768775039337/(w*temp)))
    # Electron scale in e-/(spectral moment), evaluated with exact SI constants.
    etendue = (3.45e-6)**2 * math.pi/(4*2.8**2)
    signal = []
    for channel, band in enumerate(bands):
        terms = []
        for w, weight, ratio, albedo in zip(band.wavelength, band.weight,
                                             band.extinction_ratio, band.albedo, strict=True):
            trans = math.exp(-RANGE*.024*burden*ratio)
            if channel < 3:
                boundary = .64*18/math.pi
                source = 1.5*albedo
                factor = w*1e-6*etendue*.004*.8*[.4494,.565,.4657][channel]/(6.62607015e-34*299792458)
            else:
                e = surface["emissivity"]
                boundary = e*black(w, surface["temperature_K"])+(1-e)*black(w, ambient)
                source = (1-albedo)*black(w, 298.15)+albedo*black(w, ambient)
                factor = 1.
            terms.append(weight*factor*(boundary*trans+source*(1-trans)))
        signal.append(math.fsum(terms))
    band = bands[3]
    delta = .002
    slope = math.fsum(a*(black(w,303.15+delta)-black(w,303.15-delta))/(2*delta)
                      for w,a in zip(band.wavelength,band.weight,strict=True))
    return np.array(signal), np.sqrt([*(np.array(signal[:3])+2.45**2), slope**2*(.020/.89)**2])


def code_pmf(mean, read_sigma, lower, upper, top, shot):
    edges = np.r_[-np.inf, lower+(np.arange(top)+.5)*(upper-lower)/top, np.inf]
    if shot and mean > 0:
        n = np.arange(int(poisson.ppf(1e-15, mean)), int(poisson.isf(1e-15, mean))+1)
        cdf = ndtr((edges[:, None]-n)/read_sigma) @ poisson.pmf(n, mean)
    else:
        cdf = ndtr((edges-mean)/read_sigma)
    return np.diff(cdf)


def run_issue():
    bands = t87.bands()
    surface = t87.FIX["surfaces"]["target"]
    window = [float(bands[3].weight @ t87.planck(bands[3].wavelength, t))
              for t in t87.LWIR["radiance_window_K"]]
    results = []
    for burden in BURDENS:
        values = [t87.surface_observation(b, i, surface, RANGE, burden, .024)
                  for i,b in enumerate(bands)]
        electrons = t87.rgb_electrons(np.array(values)[:3,3])
        means = np.r_[electrons, sum(values[3][1:3])]
        sigmas = np.r_[np.sqrt(electrons+2.45**2), t87.lwir_sigma(bands[3])]
        ref_mean, ref_sigma = reference_signal(burden, bands)
        mean_error = float(np.max(abs(means/ref_mean-1)))
        sigma_error = float(np.max(abs(sigmas/ref_sigma-1)))
        assert mean_error <= 1e-9 and sigma_error <= 1e-7
        if burden == 0:
            assert all(abs(v[0]-1) <= 1e-15 and v[2] == 0 for v in values)
        results.append({"burden": burden, "mean": means.tolist(), "sigma": sigmas.tolist(),
                        "mean_reference_relative_error": mean_error,
                        "sigma_reference_relative_error": sigma_error})
    means = np.array(results[1]["mean"])
    sigmas = results[1]["sigma"]
    native = np.zeros((16384,4), dtype=np.uint16)
    native[:,3] = np.arange(16384)
    mapping, _ = format_codes(native, np.ones(len(native), dtype=bool))
    lw_pmf = code_pmf(means[3], sigmas[3], *window, 16383, False)
    pmfs = [code_pmf(mu, 2.45, 0, 11071, 4095, True) for mu in means[:3]]
    pmfs.append(np.bincount(mapping[:,3], weights=lw_pmf, minlength=4096))
    mass_errors = [abs(float(p.sum())-1) for p in pmfs]
    assert max(mass_errors) <= 1e-12 and all(np.all(p >= -1e-15) for p in pmfs)
    zero = code_pmf(0, 2.45, 0, 11071, 4095, True)
    assert np.max(abs(zero-code_pmf(0,2.45,0,11071,4095,False))) <= 1e-12
    axis = np.arange(4096)
    code_means = np.array([axis @ p for p in pmfs])
    code_sigma = [math.sqrt(float(((axis-mu)**2) @ p)) for p,mu in zip(pmfs,code_means,strict=True)]
    rng = np.random.default_rng(SEED)
    native_issue = np.r_[t87.quantize(t87.noisy_rgb(means[:3],rng),0,11071,12),
                         t87.quantize(means[3]+rng.normal(0,sigmas[3]),*window,14)]
    code, mask = format_codes(native_issue, np.array(True))
    assert np.all(mask == 1)
    return results, {"window_W_m2_sr": window, "code_mean": code_means.tolist(),
                     "code_sigma": code_sigma, "pmf_mass_error": mass_errors,
                     "native_codes": native_issue.tolist(), "adapted_codes": code.tolist(),
                     "mask": mask.tolist()}


def frozen_diagnostic(issue):
    keys = ("R_code","G_code","B_code","lwir_code")
    row = {"case": "matched", **dict(zip(keys, map(str, issue["adapted_codes"]),strict=True))}
    frozen = estimate(row, "joint")
    scale = np.array([CONFIG["rgb_well"]/CONFIG["rgb_gain"]]*3+[CONFIG["lwir_high"]])
    sd = np.hypot(np.array([CONFIG["rgb_read_noise_e"]/CONFIG["rgb_gain"]]*3+
                          [CONFIG["lwir_noise"]]), scale/4095/math.sqrt(12))
    code_sigma = sd / scale * 4095
    curves = np.asarray(model("matched"))
    decoded = np.array(issue["adapted_codes"])*scale/4095
    residual = float(np.min(np.max(abs((decoded-curves)/sd), axis=1)))
    assert abs(residual-frozen[-1]) < 1e-12 and frozen[0] == "mismatch"
    assert residual > CONFIG["mismatch_z"]
    return {"case_for_diagnostic_only": "matched", "status": frozen[0],
            "used_channels": frozen[1], "decoded_statistic": decoded.tolist(),
            "matched_condition_mean_range": [curves.min(axis=0).tolist(), curves.max(axis=0).tolist()],
            "constant_code_sigma": code_sigma.tolist(), "min_max_residual_sigma": residual,
            "mismatch_threshold_sigma": CONFIG["mismatch_z"]}


def main(path):
    sampling = geometry()
    signals, issue = run_issue()
    diagnostic = frozen_diagnostic(issue)
    receipt = {"schema": "ore-ms.t89.receipt.v1", "baseline": "a2383880c32d65f705f999746cbb88fe6a6a2602",
               "protocol_sha256": hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest(),
               "sampling": sampling, "signals": signals, "issue": issue, "m07_diagnostic": diagnostic,
               "causality": {"seed": SEED, "issue_only": True, "future_observation_generated": False},
               "candidate": None, "forecast": None, "t08_admission": "not_executed_stopped_at_m07",
               "m09_m08_m10_t54": "not_executed_stopped_at_m07", "disposition": "C"}
    path.write_text(json.dumps(receipt,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
