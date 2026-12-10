"""Bounded T63 experiment. Additional scalar forecasts use only pre-issue data."""
import argparse
from dataclasses import replace
from hashlib import sha256
from itertools import combinations
import json
import math
from pathlib import Path
import platform

import numpy as np

from temporal import (C, H, HERE, L, LAWS, P, PROPOSALS, ROOT, T61, T62, basis, check_packet,
                      code_log_mass, components, generator, log_density, logsum, parameters,
                      predict_particle, sample_truth, schedule, standard_population, validate_roster)
from study import quantile, scores  # frozen T62 quantile and empirical score kernels

PAIRS = tuple(combinations(range(len(LAWS)), 2))
NM = len(LAWS)
POP = np.repeat(np.arange(NM), P["evaluation_rows_per_law"])
WEIGHT = np.full(NM, 1 / NM)
K = P["critical"]


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def baseline(evidence):
    for line in (HERE / "sources.sha256").read_text().splitlines():
        sha, name = line.split()
        if digest(ROOT / name) != sha:
            raise ValueError(f"frozen source mismatch {name}")
    pins = {}
    for prior, base, names in (
            ("t61", T61, ("run1/arrays.npz", "run1/results.json")),
            ("t62", T62, ("run4/raw.npz", "run4/results.json"))):
        hashes = {name: sha for sha, name in (line.split() for line in
                  (base / "evidence.sha256").read_text().splitlines())}
        for name in names:
            key = f"{prior}/{name}"
            pins[key] = hashes[name]
            if digest(evidence / key) != pins[key]:
                raise ValueError(f"retained evidence mismatch {key}")
        key = f"t63/{prior}-audit.json"
        pins[key] = digest(base / "independent-audit.json")
        if digest(evidence / key) != pins[key]:
            raise ValueError("predecessor audit reproduction mismatch")
    with np.load(evidence / "t61/run1/arrays.npz", allow_pickle=False) as a:
        mass = {name: a[name] for name in ("logs", "grid")}
    t61 = json.loads((evidence / "t61/run1/results.json").read_text())
    t62 = json.loads((evidence / "t62/run4/results.json").read_text())
    if not t61["exact_issue_equivalence"] or t61["disposition_if_audit_passes"] != (
            "NO MATERIAL SENSITIVITY RESOLVED") or t62["selected"] != "B":
        raise ValueError("predecessor scope mismatch")
    return mass, pins, t62


def interval(mu, se):
    return np.array([mu, se, mu - K * se, mu + K * se])


def stats(rows, weights):
    avg = sum(w * r.mean(axis=0) for r, w in zip(rows, weights, strict=True))
    var = sum(w * w * r.var(axis=0, ddof=1) / len(r) for r, w in zip(rows, weights, strict=True))
    return interval(avg, np.sqrt(var))


def stratified(data):
    return stats(data.reshape(NM, -1, *data.shape[1:]), WEIGHT)


def observation_information(name, seed, count, overrides=None):
    plan = schedule(name)
    z = np.array([standard_population(name, law, seed, m, count, None if overrides is None else
                                     overrides[law]) for m, law in enumerate(LAWS)])
    flattened = z.reshape(-1, z.shape[-1])
    all_lp = np.array([logsum(log_density(plan, flattened, components(plan, law)))
                       for law in LAWS]).reshape(NM, NM, count).transpose(1, 2, 0)
    own = all_lp[np.arange(NM), :, np.arange(NM)]
    metrics = []
    for prior in P["priors"]:
        lp = logsum(all_lp + np.log(prior))
        metrics.append(stats((own - lp) / np.log(2), prior))
    if overrides is not None:
        prediction = np.argmax(all_lp, axis=-1)
        return {"nominal_log_gain_bits": metrics,
                "nominal_equal_prior_accuracy": stats(
                    (prediction == np.arange(NM)[:, None]).astype(float), WEIGHT)}, z, all_lp
    tv = []
    for a, b in PAIRS:
        ratio = all_lp[[a, b], :, a] - all_lp[[a, b], :, b]
        tv.append(stats(np.abs(np.tanh(ratio / 2)), [0.5, 0.5]))
    return {"information_bits": metrics, "pairwise_tv": tv}, z, all_lp


def expectation_features(y):
    a, b, c = y[:, :3].T
    return np.column_stack([a * b, a * c, a * a, b * b, c * c, (a * b) ** 2])


def moment_diagnostics(name, z):
    plan = schedule(name)
    t = plan.times[:3]
    x = plan.position[:3, 0] - plan.speeds[0] * t
    k1, k2 = basis(x[0]) @ basis(x[1]), basis(x[0]) @ basis(x[2])
    output = []
    for law, rows in zip(LAWS, z, strict=True):
        tau, w, rate = parameters(law)
        p = expectation_features(rows)
        a, b, v0, v1, v2, q = p.mean(axis=0)
        v = (v0 + v1 + v2) / 3 - plan.noise ** 2
        drho = -b / v ** 2 + 2 * a ** 2 / v ** 3
        derivative = np.array([[1 / v, 0, *([-a / (3 * v ** 2)] * 3), 0],
                               [0, 1 / v, *([-b / (3 * v ** 2)] * 3), 0],
                               [-2 * a / v ** 2, 1 / v, *([drho / 3] * 3), 0],
                               [-4 * a, 0, -v1, -v0, 0, 1]])
        estimates = [a / v, b / v, b / v - (a / v) ** 2, q - v0 * v1 - 2 * a ** 2]
        expected_rho = [k * sum(wi ** 2 * np.exp(-h / ti)
                                for ti, wi in zip(tau, w, strict=True)) * np.exp(-2 * rate * h)
                        for h, k in ((2, k1), (4, k2))]
        carry = k1 * np.exp(-2 / tau[0])
        fourth = 2 * (carry ** 2 - expected_rho[0] ** 2) if rate else 0
        analytic = [*expected_rho, expected_rho[1] - expected_rho[0] ** 2, fourth]
        output.append({"analytic": analytic, "estimate": interval(estimates,
                        (p @ derivative.T).std(axis=0, ddof=1) / np.sqrt(len(rows)))})
    return output


def planning(design_lp, confirm_lp):
    plan = []
    for a, b in PAIRS:
        s = np.tanh((design_lp[[a, b], :, a] - design_lp[[a, b], :, b]) / 2)
        t = np.tanh((confirm_lp[[a, b], :, a] - confirm_lp[[a, b], :, b]) / 2)
        threshold = s.mean(axis=1).mean()
        margin = np.array([t[0] - threshold, threshold - t[1]])
        bounds = [stats(row[None], [1]) for row in margin]
        lower = min(row[2] for row in bounds)
        count = math.ceil(2 * np.log(20) / lower ** 2) if lower > 0 else None
        plan.append({"threshold": threshold, "margin": bounds, "synthetic_histories": count})
    return plan


def partition_variance(paths, groups, particle, model):
    law_average = np.einsum("mbs,mbsh->mbh", particle, paths)
    law_variance = np.einsum("mbs,mbsh->mbh", particle, (paths - law_average[:, :, None, :]) ** 2)
    grand = np.einsum("mb,mbh->bh", model, law_average)
    between = np.einsum("mb,mbh->bh", model, (law_average - grand) ** 2)
    nuisance = np.zeros_like(between)
    for k in np.unique(groups):
        retained = np.where(groups == k, particle, 0)
        w = retained.sum(axis=2)
        totals = np.einsum("mbs,mbsh->mbh", retained, paths)
        means = np.divide(totals, w[:, :, None], out=np.zeros_like(totals), where=w[:, :, None] > 0)
        nuisance += np.einsum("mb,mb,mbh->bh", model, w, (means - law_average) ** 2)
    inner = np.einsum("mb,mbh->bh", model, law_variance) - nuisance
    return np.stack([inner, nuisance, between], axis=1)


def posterior(bank, baseline, label, count):
    full, density, group = bank
    path = full[:, :, :count, 1:]
    l = code_log_mass(full[:, :, :count, 0], baseline)
    denom = logsum(l)
    p = np.exp(l - denom[..., None])
    updated = density + denom - np.log(count)
    model = np.exp(updated - logsum(updated, axis=0))
    rows = np.arange(len(label))
    oracle = quantile(path[label, rows], p[label, rows])
    mixed = quantile(path.transpose(1, 0, 2, 3).reshape(len(rows), -1, len(H)),
                     (model[..., None] * p).transpose(1, 0, 2).reshape(len(rows), -1))
    ess = 1 / (p * p).sum(axis=-1)
    relevant = (model >= 0.01) | (label == np.arange(NM)[:, None])
    return (np.array([oracle, mixed]), model.T, partition_variance(path, group[:, :, :count], p, model),
            np.min(np.where(relevant, ess, np.inf), axis=0))


def evaluate_forecasts(name, baseline):
    idx = P["forecast_scenarios"].index(name)
    separate = [sample_truth(name, law, a, baseline) for a, law in enumerate(LAWS)]
    ids, z, y, speed = (np.concatenate(columns) for columns in
                        zip(*(row[:4] for row in separate), strict=True))
    for row in separate:
        validate_roster(row[0], row[-1])
    modes = [schedule(name, readings=False), schedule(name)]
    parts = [[components(params, law, anchored=True) for law in LAWS] for params in modes]
    plan = modes[-1]
    check_packet(name, plan.position, plan.times, P["frame"], P["clock"], z)
    g = generator(P["proposal_seed"], idx)
    saved, polled, partitioned, minimum_ess = [], [], [], []
    witnesses = []
    for i in range(0, len(z), P["forecast_batch"]):
        stop = min(i + P["forecast_batch"], len(z))
        label = POP[i:stop]
        m = PROPOSALS[-1]
        r = (g.standard_normal((len(H) + 1, len(label), m, 10)), g.random((len(label), m, len(H) + 1)))
        draw_block, post_block, var_block, ess_block, root_block = [], [], [], [], []
        for j, params in enumerate(modes):
            observation = z[i:stop] if j else z[i:stop, len(plan.times):]
            triplet = [predict_particle(params, law, c, observation, r) for law, c in
                       zip(LAWS, parts[j], strict=True)]
            bank = tuple(np.array(group) for group in zip(*triplet, strict=True))
            by_prefix = [posterior(bank, baseline, label, n) for n in PROPOSALS]
            draw_block.append([item[0] for item in by_prefix])
            post_block.append(by_prefix[-1][1])
            var_block.append(by_prefix[-1][2])
            ess_block.append(by_prefix[-1][3])
            if i == 0:
                root_block.append(bank[0][:, :2, :16])
        saved.append(draw_block)
        polled.append(post_block)
        partitioned.append(var_block)
        minimum_ess.append(ess_block)
        if i == 0:
            witnesses = np.array(root_block)
    draws = np.concatenate(saved, axis=3)
    odds = np.concatenate(polled, axis=1)
    variance = np.concatenate(partitioned, axis=1)
    ess = np.concatenate(minimum_ess, axis=1)
    actual = y[:, 1:]
    output = []
    for q in range(len(PROPOSALS)):
        issue, augmented = [[scores(distribution, actual) for distribution in draw[q]] for draw in draws]
        output.append({"issue": [stratified(row) for row in issue],
                       "temporal": [stratified(row) for row in augmented],
                       "gain": [stratified(a - b) for a, b in zip(issue, augmented, strict=True)]})
    summary = {"prefixes": output, "variance": variance.mean(axis=1),
               "mean_true_model_probability": odds[:, np.arange(len(z)), POP].mean(axis=1),
               "min_ess": ess.min(axis=1), "low_ess": (ess < P["thresholds"]["minimum_ess"]).sum(axis=1)}
    return summary, {"ids": ids, "z": z, "outcome": y, "speed": speed, "draws": draws,
                     "odds": odds, "variance": variance, "ess": ess, "witnesses": witnesses}


def observation_noise_inflation():
    result = {}
    for name in ("fixed_known", "track_known"):
        plan = schedule(name)
        values = []
        for law in LAWS:
            traces = []
            for noise in (0, plan.noise):
                c = components(replace(plan, noise=noise), law, anchored=True)
                av = np.sum(c.factor ** 2, axis=(1, 2)) / c.factor.shape[-1]
                traces.append(c.prior @ av)
            values.append(traces)
        result[name] = values
    return result


def run(evidence, destination):
    mass, pins, previous = baseline(evidence)
    destination.mkdir(parents=True, exist_ok=False)
    raw, design = {}, {}
    for name in P["scenarios"]:
        design[name], raw[f"design_{name}"], lp = observation_information(
            name, P["design_seed"], P["design_rows"])
        if name == P["primary"]:
            planned = lp
    robustness = {}
    for tag, override in P["misspecified_truth"].items():
        robustness[tag], raw[f"misspec_{tag}"], _ = observation_information(
            P["primary"], P["design_seed"], P["design_rows"], override)
    moments, confirmed = {}, {}
    for name in P["confirmation"]:
        confirmed[name], raw[f"confirm_{name}"], lp = observation_information(
            name, P["confirm_seed"], P["confirmation_rows"])
        if name.endswith("_known"):
            moments[name] = moment_diagnostics(name, raw[f"confirm_{name}"])
        if name == P["primary"]:
            count = planning(planned, lp)
    forecasts = {}
    for name in P["forecast_scenarios"]:
        forecasts[name], bundle = evaluate_forecasts(name, mass)
        raw.update({f"replay_{name}_{key}": value for key, value in bundle.items()})
    primary = confirmed[P["primary"]]
    bound = P["thresholds"]
    info = primary["information_bits"][0]
    tv = np.array(primary["pairwise_tv"])
    passes_pair = tv[:, 2] > bound["pair_tv"]
    identify = info[2] > bound["information_bits"] and passes_pair.any()
    paired = [prefix["gain"][1][:, H.index(P["primary_horizon_s"]), 0]
              for prefix in forecasts[P["primary"]]["prefixes"]]
    refine = abs(paired[-1][0] - paired[0][0])
    stable = (not np.any(forecasts[P["primary"]]["low_ess"]) and refine <= bound["forecast_refinement"])
    material = stable and paired[-1][2] > bound["forecast_crps_gain"]
    near_gate = (not stable or paired[-1][2] <= bound["forecast_crps_gain"] <= paired[-1][3]
                 or info[2] <= bound["information_bits"] <= info[3]
                 or any(low <= bound["pair_tv"] <= high for _, _, low, high in tv))
    disposition = ("FORECAST VALUE RESOLVED — SYNTHETIC ONLY" if material else
                   "TEMPORAL DISCRIMINATION RESOLVED" if identify else
                   "INCONCLUSIVE" if near_gate else "IDENTIFIABILITY LIMIT PERSISTS")
    result = {
        "previous": {"t61_six_second_disposition": "NO MATERIAL SENSITIVITY RESOLVED",
                     "retained_t62_spatial_reference": previous["independent_confirmation"]},
        "pins": pins,
        "protocol": digest(HERE / "protocol.json"),
        "runtime": {"python": platform.python_version(), "numpy": np.__version__},
        "design": design,
        "parameter_misspecification": robustness,
        "confirmation": confirmed,
        "known_flow_moments": moments,
        "planning": count,
        "conditional_issue_state_mean_variance_noiseless_and_nominal": observation_noise_inflation(),
        "forecasts": forecasts,
        "identity_pass": bool(identify),
        "resolved_pairs": [[LAWS[a], LAWS[b]] for yes, (a, b) in zip(passes_pair, PAIRS, strict=True)
                           if yes and identify],
        "forecast_stable": bool(stable),
        "forecast_refinement": refine,
        "material_forecast": bool(material),
        "decision_if_audit_passes": disposition,
    }
    np.savez(destination / "raw.npz", **raw)
    def serial(x):
        if isinstance(x, (np.ndarray, np.generic)):
            return x.tolist()
        raise TypeError(type(x))
    (destination / "results.json").write_text(json.dumps(result, default=serial, allow_nan=False,
                                                        indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact_root", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    run(args.artifact_root, args.destination)
