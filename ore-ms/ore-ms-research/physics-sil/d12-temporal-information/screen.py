"""Apply the locked T35 lag screen to the sealed T34 development packet only."""
import json
import sys
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
T34 = HERE.parent / "d12-width-forecast"
sys.path.insert(0, str(T34))
from experiment import conditions, gaussian_crps

LAGS_MS = (6.25, 12.5, 25, 37.5, 50, 75, 100, 150)
HALF_WINDOW_S = 0.003
DRAWS = 10000
SEED = 260035
FAMILY = len(LAGS_MS) * 2 * 3


def hash_bytes(path):
    return sha256(path.read_bytes()).hexdigest()


def timestamp_pairs(times, target_s):
    pairs = []
    for issue, value in enumerate(times):
        residual = abs(times[issue + 1:] - value - target_s)
        if residual.size:
            closest = int(np.argmin(residual))
            if residual[closest] <= HALF_WINDOW_S:
                pairs.append((issue, issue + 1 + closest))
    return np.array(pairs, dtype=int).reshape(-1, 2)


def disjoint_indices(pairs):
    used = set()
    rows = []
    for issue, label in pairs:
        if issue not in used and label not in used:
            used.update((issue, label))
            rows.append((issue, label))
    return np.array(rows, dtype=int).reshape(-1, 2)


def raw_moments(issue, label):
    return np.stack((issue.sum(axis=0), label.sum(axis=0), (issue**2).sum(axis=0),
                     (label**2).sum(axis=0), (issue * label).sum(axis=0)), axis=0)


def pearson(sums, count):
    x, y, xx, yy, xy = np.moveaxis(sums, -2, 0)
    ssx, ssy = count * xx - x**2, count * yy - y**2
    denom = np.sqrt(np.maximum(ssx * ssy, 0))
    return np.divide(count * xy - x * y, denom,
                     out=np.full_like(denom, np.nan), where=(denom > 0) & (count >= 2))


def bounds(values, alpha):
    return np.quantile(values, [alpha / 2, 1 - alpha / 2]).tolist() if np.isfinite(values).all() else None


def pair_check(centers, pairs):
    moments = np.stack([raw_moments(c[p[:, 0]], c[p[:, 1]])
                         for c, p in zip(centers, pairs, strict=True)])
    support = [len(p) for p in pairs]
    contrast = pearson(moments.sum(axis=0), sum(support))
    return {"pairs_per_member": support,
            "pearson_near_far": [float(v) if np.isfinite(v) else None for v in contrast]}


def records_for_lag(times, data, target, model):
    y = model["probe_y_m"]
    distance = y[2] - y[0]
    width = np.array(model["widths_m"])
    tau = model["tau_eulerian_s"]
    probes = data[:, :, [253, 255, 257]].astype("float64")
    state = ((probes - np.asarray(model["development_per_probe_mean"]))
             / np.asarray(model["development_per_probe_sd"]))
    centers = state[:, :, 1]
    analysis = []
    pairs = [timestamp_pairs(t, target) for t in times]
    for t, state_member, c, p in zip(times, state, centers, pairs, strict=True):
        issue, later = p.T
        lag = t[later] - t[issue]
        issue_sum = state_member[issue][:, [0, 2]].sum(axis=1)
        truth = c[later]
        means, spread = zip(*(conditions(w, distance, lag, tau) for w in width), strict=True)
        mean = np.array(means) * issue_sum[None, :, :]
        spreads = np.array(spread)
        crps = [gaussian_crps(m, s, truth) for m, s in zip(mean, spreads, strict=True)]
        analysis.append({
            "count": len(p), "lag": lag, "stride_steps": later - issue, "unique_labels": len(np.unique(later)),
            "moments": raw_moments(c[issue], truth),
            "multiplier_sum": np.exp(-lag / tau).sum(),
            "crps_sum_by_arm": np.sum(crps, axis=1),
            "paired_crps_sum": (crps[1] - crps[0]).sum(axis=0),
            "squared_mean_movement_sum": ((mean[1] - mean[0])**2).sum(axis=0),
            "squared_sd_movement_sum": ((spreads[1] - spreads[0])**2).sum(axis=0),
        })
    cadence = {"disjoint": pair_check(centers, [disjoint_indices(p) for p in pairs])}
    for parity in (0, 1):
        cadence[f"decimated_parity_{parity}"] = pair_check(centers[:, parity::2], [
            timestamp_pairs(t[parity::2], target) for t in times
        ])
    return analysis, cadence, distance


def summarize(lag_ms, analysis, cadence, distance, model, draws):
    arr = {k: np.array([row[k] for row in analysis]) for k in analysis[0]
           if k not in ("lag", "stride_steps")}
    count = arr["count"]
    total = count.sum()
    if not total:
        return {"lag_ms": lag_ms, "status": "no_pairs"}
    observed = pearson(arr["moments"].sum(axis=0), total)
    average_multiplier = arr["multiplier_sum"].sum() / total
    width = np.asarray(model["widths_m"])
    k = np.exp(-distance**2 / (8 * width**2)) / (1 + np.exp(-distance**2 / (2 * width**2)))
    attribution_scale = abs(average_multiplier * (k[1] / k[0] - 1))
    crps_change = arr["paired_crps_sum"].sum(axis=0) / total
    lag = np.concatenate([m["lag"] for m in analysis])
    strides = np.concatenate([m["stride_steps"] for m in analysis])
    bootstrap = {}
    for key, draw in draws.items():
        n = count[draw].sum(axis=1)[:, None]
        safe_n = np.where(n > 0, n, np.nan)
        rho = pearson(arr["moments"][draw].sum(axis=1), n)
        a = arr["multiplier_sum"][draw].sum(axis=1)[:, None] / safe_n
        difference = arr["paired_crps_sum"][draw].sum(axis=1) / safe_n
        bootstrap[key] = {"center_pearson": rho, "temporal_residual": rho - a, "crps_change": difference}
    stations = []
    for i, station in enumerate(("near", "far")):
        intervals = {
            block: {name: {"pointwise95": bounds(value[:, i], .05),
                           "simultaneous95": bounds(value[:, i], .05 / FAMILY)}
                    for name, value in measures.items()}
            for block, measures in bootstrap.items()
        }
        simultaneous = [dict((k, v["simultaneous95"]) for k, v in cell.items())
                        for cell in intervals.values()]
        cad_res = [case["pearson_near_far"][i] for case in cadence.values()]
        supported = (all(count > 0) and all(r is not None and r > 0 for r in cad_res)
                     and all(c["center_pearson"] and c["center_pearson"][0] > 0 for c in simultaneous))
        distinguishes_width = all(
            c["temporal_residual"] and max(map(abs, c["temporal_residual"])) < attribution_scale[i]
            for c in simultaneous
        )
        skills = all(c["crps_change"] and c["crps_change"][1] < 0 for c in simultaneous)
        stations.append({
            "station": station, "center_pearson": float(observed[i]),
            "temporal_residual": float(observed[i] - average_multiplier),
            "width_equivalent_temporal_shift_abs": float(attribution_scale[i]),
            "rms_mean_movement": float(np.sqrt(arr["squared_mean_movement_sum"][:, i].sum()/total)),
            "rms_sd_movement": float(np.sqrt(arr["squared_sd_movement_sum"][:, i].sum()/total)),
            "development_crps_common_varying": (arr["crps_sum_by_arm"][:, :, i].sum(axis=0)/total).tolist(),
            "development_crps_change": float(crps_change[i]), "intervals": intervals,
            "positive_temporal_support": bool(supported), "width_attribution_resolved": bool(distinguishes_width),
            "directional_development_crps_improvement": bool(skills),
            "qualifies_before_dependence_review": bool(supported and (distinguishes_width or skills)),
        })
    return {
        "lag_ms": lag_ms, "pairs_per_member": count.tolist(),
        "pairs_each_station": int(total), "unique_label_counts_by_member": arr["unique_labels"].tolist(),
        "realized_lag_ms_min_median_max": np.percentile(lag * 1000, [0, 50, 100]).tolist(),
        "retained_stride_min_max": [int(strides.min()), int(strides.max())],
        "frozen_average_temporal_multiplier": float(average_multiplier), "cadence_checks": cadence,
        "stations": stations,
    }


def run(input_dir, output):
    pins = json.loads((T34 / "model-seal.json").read_text())
    paths = {file: input_dir / file for file in ("development.npz", "model.json")}
    for name, path in paths.items():
        if hash_bytes(path) != pins[name]:
            raise ValueError(f"{name} differs from the frozen T34 development seal")
    model = json.loads(paths["model.json"].read_text())
    with np.load(paths["development.npz"], allow_pickle=False) as packet:
        raw, times = packet["scalar"], packet["time_s"]
    if raw.shape != (8, 32, 512, 2) or times.shape != (8, 32) or not np.isfinite(raw).all():
        raise ValueError("wrong T34 development dimensions")
    if not np.isfinite(times).all() or not (np.diff(times.ravel()) > 0).all():
        raise ValueError("invalid native timestamps")
    rng = np.random.Generator(np.random.PCG64(SEED))
    singleton = rng.integers(0, 8, size=(DRAWS, 8))
    starts = 2 * rng.integers(0, 4, size=(DRAWS, 4))
    adjacent = np.stack((starts, starts + 1), axis=-1).reshape(DRAWS, 8)
    draws = {"single_member": singleton, "two_member": adjacent}
    profiles = [summarize(lag, *records_for_lag(times, raw, lag / 1000, model), model, draws)
                for lag in LAGS_MS]
    candidates = [{"lag_ms": profile["lag_ms"], "station": row["station"]} for profile in profiles
                  for row in profile.get("stations", []) if row["qualifies_before_dependence_review"]]
    with output.open("x") as f:
        json.dump({"input_sha256": {k: pins[k] for k in paths}, "seed": SEED, "draws_per_scheme": DRAWS,
                   "selection_family_size": FAMILY, "retained_step_ms_min_median_max":
                   np.percentile(np.diff(times, axis=1) * 1000, [0, 50, 100]).tolist(),
                   "member_duration_ms": ((times[:, -1] - times[:, 0]) * 1000).tolist(),
                   "profiles": profiles, "pre_dependence_candidates": candidates}, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("development_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.development_dir, args.output)
