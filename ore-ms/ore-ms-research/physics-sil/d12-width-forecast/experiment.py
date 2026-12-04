"""Fit the frozen D12 comparators, seal issue forecasts, and score held-out labels."""
import csv
import json
import math
import sys
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from fetch import HERE, digest, write

sys.path.insert(0, str(HERE.parent / "les-stochastic-discrepancy"))
from analyze import correlations, statistic, time_pairs

TARGET_S = 0.050
N_DRAWS = 2000
SEED = 260033
ARMS = ("common_width", "width_conditioned")
STATIONS = ("near", "far")
PROBES = [253, 255, 257]


def load(path):
    return json.loads(path.read_text())


def check_seal(root, name):
    pins = load(root / name)
    if not pins or any(digest(root / file) != expected for file, expected in pins.items()):
        raise ValueError(f"evidence has changed since {name}")


def window_data(root, window):
    receipt = load(root / f"{window}-receipts.json")
    path = root / f"{window}.npz"
    if (receipt["preflight_sha256"] != digest(root / "preflight.json")
            or receipt["payload_file_sha256"] != digest(path)):
        raise ValueError(f"unsealed payload for {window}")
    return np.load(path, allow_pickle=False)


def width_statistics(values, y):
    average = values.reshape(-1, len(y), 2).mean(axis=0)
    edges = np.concatenate([average[:16], average[-16:]])
    floor = edges.mean(axis=0)
    peak = average.max(axis=0)
    if np.any(peak <= 0):
        raise ValueError("unresolved plume peak")
    tail_ratio = edges.max(axis=0) / peak
    weights = np.maximum(average - floor, 0)
    total = weights.sum(axis=0)
    if np.any(total <= 0):
        raise ValueError("nonpositive integrated plume support")
    center = y @ weights / total
    variance = ((y[:, None] - center)**2 * weights).sum(axis=0) / total
    if np.any(variance <= 0) or not np.isfinite(variance).all():
        raise ValueError("unresolved plume variance")
    return np.sqrt(variance), center, floor, tail_ratio, peak


def temporal_correlation(times, centers, target):
    pairs = []
    for t, member in zip(times, centers, strict=True):
        i, j = time_pairs(t, target)
        pairs.append(np.stack([member[i], member[j]], axis=1))
    return correlations(np.concatenate(pairs)), [len(p) for p in pairs]


def estimate_time_scale(times, centers):
    values, counts = temporal_correlation(times, centers, TARGET_S)
    pooled = float(values.mean())
    if not 0 < pooled < 1:
        return None, values, counts
    return -TARGET_S / math.log(pooled), values, counts


def develop(root):
    plan = load(root / "preflight.json")
    z, y, x = map(np.asarray, plan["fields"]["s_yz"]["coords"])
    if not np.allclose(np.diff(y), 0.0015625, rtol=0, atol=1e-14):
        raise ValueError("crosswind grid differs from the locked separation")
    with window_data(root, "development") as data:
        dev = data["scalar"].astype("float64")
        times = data["time_s"]
        velocities = {name: data[f"{name}_yz"].astype("float64") for name in ("u", "v", "w")}
    if dev.shape != (8, 32, 512, 2):
        raise ValueError("wrong development roster")
    widths, center, floor, tails, peaks = width_statistics(dev, y)
    if np.any(tails > 0.01):
        raise ValueError(f"crosswind tails exceed the prospective profile support check: {tails}")
    probes = dev[:, :, PROBES, :]
    mean = probes.mean(axis=(0, 1))
    std = probes.std(axis=(0, 1))
    if np.any(std <= 0):
        raise ValueError("unresolved modulation at a prospective probe")
    tau, r, counts = estimate_time_scale(times, dev[:, :, 255, :])
    delete = []
    for index in range(8):
        keep = np.arange(8) != index
        w = width_statistics(dev[keep], y)[0]
        t = estimate_time_scale(times[keep], dev[keep, :, 255, :])[0]
        delete.append({"omitted_member": index, "width_near_far_m": w.tolist(), "tau_eulerian_s": t})
    u = velocities["u"].mean(axis=(0, 1))
    velocity = {"u_mean_m_s": u.tolist()}
    for name in ("v", "w"):
        velocity[f"{name}_fluctuation_sd_over_u"] = (velocities[name].std(axis=(0, 1)) / u).tolist()
    profiles = []
    for lag in (0.025, 0.050, 0.100, 0.150):
        coefs, support = temporal_correlation(times, dev[:, :, 255, :], lag)
        profiles.append({"target_s": lag, "pearson_near_far": coefs.tolist(), "pairs_per_station": sum(support)})
    common = float(np.sqrt(np.prod(widths)))
    config = {
        "widths_m": [np.full(2, common).tolist(), widths.tolist()],
        "arms": list(ARMS), "tau_eulerian_s": tau, "station_x_m": x[[2, 37]].tolist(), "z_m": float(z[98]),
        "probe_y_m": y[PROBES].tolist(), "development_per_probe_mean": mean.tolist(),
        "development_per_probe_sd": std.tolist(), "width_profile_centroid_m": center.tolist(),
        "width_profile_background": floor.tolist(), "width_profile_peak": peaks.tolist(),
        "max_edge_over_peak": tails.tolist(), "delete_one_development": delete,
        "development_50ms_autocorrelation_near_far": r.tolist(), "development_pairs_per_member": counts,
        "development_velocity_context_native_stagger": velocity, "development_center_autocorrelation": profiles,
        "development_holdout_gap_s": plan["development_holdout_gap_s"],
        "modeled_gap_correlation": math.exp(-plan["development_holdout_gap_s"]/tau) if tau else None,
    }
    write(root / "model.json", config)
    write(root / "model-seal.json", {name: digest(root/name) for name in
                                    ("model.json", "preflight.json", "development-receipts.json", "development.npz")})


def stage_issues(root):
    check_seal(root, "model-seal.json")
    with window_data(root, "holdout") as data:
        values = data["scalar"]
        t = data["time_s"]
    if values.shape != (16, 32, 5, 2):
        raise ValueError("wrong holdout roster")
    np.savez(root / "issues.npz", flank=values[:, :, [0, 4]], time_s=t)
    np.savez(root / "labels.npz", center=values[:, :, 2], time_s=t)
    write(root / "heldout-seal.json", {name: digest(root/name) for name in
                                      ("issues.npz", "labels.npz", "holdout-receipts.json", "model-seal.json")})


def conditions(width, distance, lag, tau):
    flank_correlation = np.exp(-0.5 * (distance / width)**2)
    cross = np.exp(-lag[:, None] / tau) * np.exp(-0.5 * (distance / (2 * width))**2)
    weights = cross / (1 + flank_correlation)
    variance = 1 - 2 * cross * weights
    if np.any(variance <= 0) or not np.isfinite(variance).all():
        raise ValueError("degenerate conditional law")
    return weights, np.sqrt(variance)


def issue(root):
    # This stage reads issue data, the public time schedule and the sealed model.
    seal = load(root / "heldout-seal.json")
    if digest(root / "issues.npz") != seal["issues.npz"] or digest(root / "model-seal.json") != seal["model-seal.json"]:
        raise ValueError("unsealed issue packet")
    # Read the model pin only. No label or holdout-scalar archive read is made.
    if digest(root / "model.json") != load(root / "model-seal.json")["model.json"]:
        raise ValueError("unsealed model")
    model = load(root / "model.json")
    with np.load(root / "issues.npz", allow_pickle=False) as packet:
        timestamps = packet["time_s"]
        flank = packet["flank"].astype("float64")
    rows = []
    for member, times in enumerate(timestamps):
        issue_indices, future_indices = time_pairs(times, TARGET_S)
        rows.extend((member, i, j, times[j] - times[i])
                    for i, j in zip(issue_indices, future_indices, strict=True))
    if not rows:
        raise ValueError("no eligible within-member timestamp pairs")
    schedule = np.asarray(rows)
    member, initial, final = schedule[:, :3].astype(int).T
    lag = schedule[:, 3]
    common = np.asarray(model["development_per_probe_mean"])[[0, 2]]
    scales = np.asarray(model["development_per_probe_sd"])[[0, 2]]
    measured = (flank[member, initial] - common) / scales
    distance = model["probe_y_m"][2] - model["probe_y_m"][0]
    tau = model["tau_eulerian_s"]
    output = {}
    if tau is not None:
        for name, widths in zip(ARMS, np.asarray(model["widths_m"]), strict=True):
            weight, spread = conditions(widths, distance, lag, tau)
            output[f"{name}_mean"] = weight * measured.sum(axis=1)
            output[f"{name}_sd"] = spread
    np.savez(root / "forecasts.npz", member=member, initial=initial, final=final, lag=lag,
             observed_flanks=measured, **output)
    write(root / "forecast-seal.json", {name: digest(root/name) for name in
                                       ("forecasts.npz", "issues.npz", "heldout-seal.json", "model.json")})


def gaussian_crps(mean, sd, observed):
    z = (observed - mean) / sd
    erf = np.fromiter((math.erf(x / math.sqrt(2)) for x in z.flat), dtype=float, count=z.size).reshape(z.shape)
    return sd * (z * erf + math.sqrt(2 / math.pi) * np.exp(-0.5 * z**2) - 1 / math.sqrt(math.pi))


def percentile(values, coverage):
    tail = (100 - coverage) / 2
    return np.percentile(values, [tail, 100 - tail]).tolist()


def summaries(mean, sd, truth, issue_proxy):
    error = mean - truth
    score = gaussian_crps(mean, sd, truth)
    width = 2 * 1.959963984540054 * sd
    covered = abs(error) <= width / 2
    all_results = []
    for mask in (np.ones(mean.shape, dtype=bool), *_station_masks(len(mean))):
        conditional = {}
        strata = (issue_proxy < -1, abs(issue_proxy) <= 1, issue_proxy > 1)
        for name, select in zip(("low", "middle", "high"), strata, strict=True):
            cell = select & mask
            conditional[name] = {"n": int(cell.sum()), "bias": float(error[cell].mean()) if cell.any() else None}
        all_results.append({
            "n": int(mask.sum()), "coverage95": float(covered[mask].mean()),
            "interval_width": float(width[mask].mean()), "bias": float(error[mask].mean()),
            "crps": float(score[mask].mean()), "conditional_issue_bias": conditional,
        })
    return score, dict(zip(("pooled", *STATIONS), all_results, strict=True))


def _station_masks(count):
    return [np.broadcast_to(np.eye(2, dtype=bool)[station], (count, 2)) for station in (0, 1)]


def block_diagnostics(full, leave, halves):
    influence = np.array(full - np.asarray(leave))
    return {
        "first_last_half": halves, "leave_one_member_effect": influence.tolist(),
        "effect_acf_lag_1_to_4_members": [
            float(np.corrcoef(influence[:-k], influence[k:])[0, 1])
            if influence[:-k].std() > 0 and influence[k:].std() > 0 else None for k in range(1, 5)
        ],
    }


def bounded_rule(observed, target, intervals, crps):
    ci = [v["spatial_error_difference_97_5"] for v in intervals.values()]
    direction = [v["observed_contrast_95"] for v in intervals.values()]
    if crps is not None:
        ci_crps = [v["crps_difference_97_5"] for v in intervals.values()]
    else:
        ci_crps = []
    if (target != 0 and all(max(np.sign(target) * np.asarray(v)) < 0 for v in direction)
            or all(v[0] > 0 for v in ci) or (ci_crps and all(v[0] > 0 for v in ci_crps))):
        return "CONTRADICTED"
    if ci_crps and target * observed > 0 and all(v[1] < 0 for v in [*ci, *ci_crps]):
        return "SUPPORTED_IF_DEPENDENCE_QUALIFIED"
    return "INCONCLUSIVE"


def score(root):
    check_seal(root, "forecast-seal.json")
    check_seal(root, "heldout-seal.json")
    model = load(root / "model.json")
    with (np.load(root / "issues.npz", allow_pickle=False) as issues,
          np.load(root / "labels.npz", allow_pickle=False) as labels,
          np.load(root / "forecasts.npz", allow_pickle=False) as forecast):
        by_member = list(issues["flank"].astype("float64"))
        t = issues["time_s"]
        if not np.array_equal(t, labels["time_s"]):
            raise ValueError("labels and forecast issue timestamps differ")
        member, initial, final, lag = (forecast[key] for key in ("member", "initial", "final", "lag"))
        if not np.array_equal(t[member, final] - t[member, initial], lag):
            raise ValueError("future label time differs from sealed forecast")
        centers = labels["center"][member, final].astype("float64")
        truth = (centers - np.array(model["development_per_probe_mean"])[1]) / np.array(model["development_per_probe_sd"])[1]
        heldout_summary = {}
        per_model = {}
        if model["tau_eulerian_s"] is not None:
            proxy = forecast["observed_flanks"].mean(axis=1)
            for arm in ARMS:
                mean, sd = forecast[f"{arm}_mean"], forecast[f"{arm}_sd"]
                per_model[arm], heldout_summary[arm] = summaries(mean, sd, truth, proxy)
            with (root / "scored-predictions.csv").open("x", newline="") as stream:
                writer = csv.writer(stream, lineterminator="\n")
                writer.writerow(("member_zero_based", "issue_frame_in_sample", "truth_frame_in_sample", "lag_s",
                                 "station", "arm", "truth_anomaly", "mean", "sd", "crps"))
                for k in range(len(lag)):
                    for station, label in enumerate(STATIONS):
                        for arm in ARMS:
                            writer.writerow((member[k], initial[k], final[k], lag[k], label, arm, truth[k, station],
                                             forecast[f"{arm}_mean"][k, station], forecast[f"{arm}_sd"][k, station],
                                             per_model[arm][k, station]))
        fixed_r, _ = temporal_correlation(t, labels["center"], TARGET_S)
    observed = statistic(by_member)
    measured_corr = correlations(np.concatenate(by_member))
    width = np.asarray(model["widths_m"])
    distance = model["probe_y_m"][2] - model["probe_y_m"][0]
    predictions = np.exp(-0.5 * (distance / width)**2)
    deltas = predictions[:, 0] - predictions[:, 1]
    widths_vs_baseline = np.abs(deltas - observed)
    primary_spatial = float(widths_vs_baseline[1] - widths_vs_baseline[0])
    score_diff = per_model[ARMS[1]] - per_model[ARMS[0]] if per_model else None
    crps_members = [score_diff[member == i].ravel() for i in range(16)] if per_model else None
    rng = np.random.Generator(np.random.PCG64(SEED))
    singles = rng.integers(0, 16, size=(N_DRAWS, 16))
    starts = 2 * rng.integers(0, 8, size=(N_DRAWS, 8))
    doubles = np.stack([starts, starts + 1], axis=-1).reshape(N_DRAWS, 16)
    intervals = {}
    diagnostics = {}
    for name, indices in (("single_member", singles), ("two_member", doubles)):
        contrast = np.array([statistic([by_member[i] for i in draw]) for draw in indices])
        error = abs(deltas[1] - contrast) - abs(deltas[0] - contrast)
        intervals[name] = {"observed_contrast_95": percentile(contrast, 95),
                           "spatial_error_difference_97_5": percentile(error, 97.5)}
        if crps_members:
            scores = [np.concatenate([crps_members[i] for i in draw]).mean() for draw in indices]
            intervals[name]["crps_difference_97_5"] = percentile(scores, 97.5)
    evals = [statistic(by_member[:i] + by_member[i+1:]) for i in range(16)]
    diagnostics["spatial"] = block_diagnostics(observed, evals,
                                                [statistic(by_member[:8]), statistic(by_member[8:])])
    primary_crps = float(score_diff.mean()) if per_model else None
    if crps_members:
        evals = [float(np.concatenate(crps_members[:i] + crps_members[i+1:]).mean()) for i in range(16)]
        halves = [float(np.concatenate(half).mean()) for half in (crps_members[:8], crps_members[8:])]
        diagnostics["crps"] = block_diagnostics(primary_crps, evals, halves)
    write(root / "results.json", {
        "count_spatial_pairs_each_station": sum(len(p) for p in by_member),
        "count_temporal_pairs_each_station": len(lag),
        "temporal_pairs_by_member": np.bincount(member, minlength=16).tolist(),
        "lag_s_min_p25_median_p75_max": np.percentile(lag, [0, 25, 50, 75, 100]).tolist(),
        "fixed_world_center_50ms_pearson_near_far": fixed_r.tolist(),
        "observed_spatial_pearson_near_far": measured_corr.tolist(),
        "observed_spatial_contrast": observed, "predicted_spatial_pearson_by_arm": predictions.tolist(),
        "predicted_spatial_contrast_by_arm": deltas.tolist(),
        "absolute_contrast_error_by_arm": widths_vs_baseline.tolist(),
        "spatial_error_difference": primary_spatial, "crps_difference": primary_crps,
        "intervals": intervals, "summaries": heldout_summary, "dependence_diagnostics": diagnostics,
        "conditional_on_dependence_review": bounded_rule(observed, deltas[1], intervals, primary_crps),
    })


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("develop", "stage_issues", "issue", "score"))
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    {"develop": develop, "stage_issues": stage_issues, "issue": issue, "score": score}[args.stage](args.folder)
