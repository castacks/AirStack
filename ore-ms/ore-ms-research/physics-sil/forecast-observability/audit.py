"""Independent T62 verifier from geometry, primitive roots and retained rosters."""
import argparse
from hashlib import sha256
from itertools import combinations
from pathlib import Path
import json
import math

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
P = json.loads((HERE / "protocol.json").read_text())
OLD = json.loads((HERE.parent / "dependence-sensitivity/protocol.json").read_text())
CONFIG = json.loads((ROOT / "m08/config.json").read_text())
ARMS = P["arms"]
D = list(P["designs"])
H = P["forecast_horizons_s"]
N = CONFIG["segments"]
LEVELS = [(i + 0.5) / CONFIG["marginal_size"] for i in range(CONFIG["marginal_size"])]
X = [(i + 0.5) * CONFIG["length_m"] / N for i in range(N)]
TARGET = [[(x, 0, t)] for t in (0, *H) for x in X]
POP = np.repeat(np.arange(len(ARMS)), P["evaluation_rows_per_law"])
PAIRS = list(combinations(range(len(ARMS)), 2))
TOL = P["numeric"]["audit"]
ERROR = {}


def require(test, message):
    if not test:
        raise ValueError(message)


def near(actual, expected, label, limit=TOL):
    a, b = np.asarray(actual), np.asarray(expected)
    require(a.shape == b.shape, f"{label} shape mismatch")
    error = float(np.max(np.abs(a - b)))
    require(math.isfinite(error) and error <= limit, f"{label}: {error} > {limit}")
    ERROR[label] = max(ERROR.get(label, 0), error)


def sha(file):
    return sha256(file.read_bytes()).hexdigest()


def coordinates(key):
    overrides = P["geometry_variants"].get(key, {})
    spec = P["designs"][overrides.get("base", key)] | overrides
    xyz = spec["event"]
    if spec["kind"] == "point":
        return [[tuple(point)] for point in xyz]
    return [[(x + spec["length_m"] * (i + 0.5) / spec["segments"], y, t)
             for i in range(spec["segments"])] for x, y, t in xyz]


def covariance_groups(groups, law, sd=0, noisy=0, speed=1, tau=6):
    points = np.asarray(sum(groups, []), dtype=float).T
    xx, yy, tt = points
    starts = np.cumsum([0] + [len(g) for g in groups])
    sizes = np.diff(starts)
    times, labels = np.unique(tt, return_inverse=True)
    xi = xx - speed * tt
    dist = np.subtract.outer(xi, xi)
    delta = np.abs(np.subtract.outer(tt, tt))
    dot_product = sum(w * np.cos(k * math.tau * dist / CONFIG["period_m"])
                      for k, w in enumerate(CONFIG["weights"]))
    if law == "spatial":
        pars = OLD["laws"][law]
        theta = pars["rotation_rad"] * (
            1 - np.exp(np.minimum(0, xi) / pars["upstream_length_m"])
            + np.tanh(yy / pars["crosswind_length_m"]))
        dot_product *= np.cos(np.subtract.outer(theta, theta))
    if law == "multiscale":
        pars = OLD["laws"][law]
        f = pars["fast_variance_fraction"]
        common = dot_product * (f * np.exp(-delta / pars["fast_tau_s"])
                                + (1 - f) * np.exp(-delta / pars["slow_tau_s"]))
    else:
        if law == "switching":
            tau = OLD["laws"][law]["carrier_tau_s"]
        common = dot_product * np.exp(-delta / tau)
    if law == "switching":
        flip_rate = OLD["laws"][law]["flip_rate_s_inv"]
        gap_flip = (1 - np.exp(-2 * flip_rate * np.diff(times))) / 2
        history = [(1.0, [1])]
        for p in gap_flip:
            history = [(mass * factor, signs + [signs[-1] * parity])
                       for mass, signs in history for factor, parity in [(1 - p, 1), (p, -1)]]
    else:
        history = [(1.0, np.ones(len(times)))]
    weights, covariances = [], []
    for probability, signs in history:
        signs_at_x = np.asarray(signs)[labels]
        component = common * np.outer(signs_at_x, signs_at_x)
        reduced = np.add.reduceat(np.add.reduceat(component, starts[:-1], axis=0),
                                  starts[:-1], axis=1) / np.outer(sizes, sizes)
        reduced += np.diag(np.r_[np.repeat(sd ** 2, noisy), np.zeros(len(groups) - noisy)])
        require(np.linalg.eigvalsh(reduced)[0] >= -P["numeric"]["psd"], "non-PSD oracle covariance")
        weights.append(probability)
        covariances.append(reduced)
    near(sum(weights), 1, "component mass")
    return np.array(weights), np.array(covariances)


def logs(z, weights, covariances):
    result = []
    for mass, cov in zip(weights, covariances, strict=True):
        sign, determinant = np.linalg.slogdet(cov)
        require(sign > 0, "ill-defined measurement density")
        q = np.einsum("ni,ij,nj->n", z, np.linalg.inv(cov), z)
        result.append(math.log(mass) - (len(cov) * math.log(math.tau) + determinant + q) / 2)
    return np.array(result).T


def stats(terms, w):
    columns = [w_i * np.mean(row, axis=0) for w_i, row in zip(w, terms, strict=True)]
    variance = sum((w_i * np.std(row, ddof=1, axis=0)) ** 2 / len(row)
                   for w_i, row in zip(w, terms, strict=True))
    avg = np.add.reduce(columns, axis=0)
    se = np.sqrt(variance)
    radius = P["critical_monte_carlo_multiplier"] * se
    return np.array([avg, se, avg - radius, avg + radius])


def info(name, sd, z, expected):
    groups = coordinates(name)
    laws = [covariance_groups(groups, m, sd, len(groups)) for m in ARMS]
    # In the audit the final index is the generating law.
    density = np.array([np.array([np.logaddexp.reduce(logs(rows, *law), axis=-1)
                                  for rows in z]).T for law in laws])
    for i, prior in enumerate(P["priors"]):
        mixture = np.logaddexp.reduce(density + np.log(prior)[:, None, None], axis=0)
        terms = [(density[k, :, k] - mixture[:, k]) * math.log2(math.e) for k in range(len(ARMS))]
        near(stats(terms, prior), expected["mi_bits"][i], "Bayesian information")
    for i, (a, b) in enumerate(PAIRS):
        values = []
        for m in (a, b):
            quotient = np.exp(-np.abs(density[a, :, m] - density[b, :, m]))
            values.append((1 - quotient) / (1 + quotient))
        near(stats(values, [0.5, 0.5]), expected["pairwise_tv"][i], "pairwise TV")
    return density


def rng(seed, arm):
    return np.random.default_rng(np.random.SeedSequence((seed, arm)))


def burden(fields):
    return (1 / (1 + np.exp(-fields))).reshape(*fields.shape[:-1], -1, N).mean(axis=-1)


def code_probability(x, grid, curve):
    index = np.clip(np.searchsorted(grid, x) - 1, 0, len(grid) - 2)
    fraction = np.clip((x - grid[index]) / (grid[index + 1] - grid[index]), 0, 1)
    return (1 - fraction) * curve[index] + fraction * curve[index + 1] - max(curve)


def generated_truth(a, base):
    design = [coordinates(name) for name in D]
    supports = TARGET + sum(design, [])
    records, fields, outcomes, measurements = [], [], [], []
    count = P["truth_proposals_per_law"]
    for law, name in enumerate(ARMS):
        w, K = covariance_groups(supports, name)
        root = a[f"truth_factor_{law}"]
        near(root @ root.swapaxes(1, 2), K, "truth covariance root")
        g = rng(P["truth_seed"], law)
        innovation, pick = g.normal(size=(count, len(supports))), g.uniform(size=count)
        component = np.searchsorted(w.cumsum()[:-1], pick, side="right")
        all_truth = np.einsum("nij,nj->ni", root[component], innovation)
        exact = burden(all_truth[:, :len(TARGET)])
        u = g.uniform(size=count)
        hit = np.flatnonzero(u < np.exp(code_probability(exact[:, 0], base["grid"], base["logs"])))
        index = hit[:P["evaluation_rows_per_law"]]
        records.extend((law, int(row)) for row in index)
        fields.extend(all_truth[index, :len(TARGET)])
        outcomes.extend(exact[index, 1:])
        noise = g.normal(0, P["obs_sd_nominal"], size=(len(index), len(supports) - len(TARGET)))
        measurements.extend(all_truth[index, len(TARGET):] + noise)
    require(np.array_equal(records, a["ids"]), "synthetic rejection roster mismatch")
    require(len({tuple(row) for row in records}) == len(records), "audit found duplicate histories")
    near(fields, a["truth_latent"], "independent truth field")
    near(outcomes, a["target"], "independent future targets")
    columns = np.cumsum([0] + [len(g) for g in design])
    for name, m, n in zip(D, columns[:-1], columns[1:], strict=True):
        near(np.array(measurements)[:, m:n], a[f"{name}_obs"], "independent observation operators")


def one_quantile(data, mass):
    order = np.lexsort((np.arange(len(mass)), data))
    cum = np.add.accumulate(mass[order])
    return data[order[np.searchsorted(cum, cum[-1] * np.array(LEVELS), side="left")]]


def forecast_draws(y, score, density, labels):
    # Shape is law, history, proposal, horizon. Normalization uses direct likelihoods.
    likelihood = np.exp(score)
    law_evidence = np.exp(density - density.max(axis=0)) * likelihood.mean(axis=-1)
    model = law_evidence / law_evidence.sum(axis=0)
    law_weight = likelihood / likelihood.sum(axis=-1, keepdims=True)
    ess = np.sum(law_weight * law_weight, axis=-1) ** -1
    expectation = np.sum(y * law_weight[..., None], axis=2)
    total_mean = np.sum(model[..., None] * expectation, axis=0)
    within = np.sum(model[..., None] * np.sum(
        (y - expectation[:, :, None, :]) ** 2 * law_weight[..., None], axis=2), axis=0)
    between = np.sum((expectation - total_mean) ** 2 * model[..., None], axis=0)
    both = np.empty((2, len(labels), len(LEVELS), len(H)))
    for r, m in enumerate(labels):
        integrated = model[:, r, None] * law_weight[:, r]
        for h in range(len(H)):
            both[0, r, :, h] = one_quantile(y[m, r, :, h], law_weight[m, r])
            both[1, r, :, h] = one_quantile(y[:, r, :, h].ravel(), integrated.ravel())
    mask = (model >= 0.01) | (np.arange(len(ARMS))[:, None] == labels)
    return both, model.T, np.stack([within, between], axis=1), np.min(np.where(mask, ess, np.inf), axis=0)


def posterior_replay(name, a, base):
    z = a[f"{name}_obs"]
    n = z.shape[1]
    generators = []
    for i, law in enumerate(ARMS):
        probability, K = covariance_groups(coordinates(name) + TARGET, law, P["obs_sd_nominal"], n)
        gain = np.array([one[n:, :n] @ np.linalg.inv(one[:n, :n]) for one in K])
        discrepancy = K[:, n:, n:] - gain @ K[:, :n, n:]
        factors = a[f"{name}_factor_{i}"]
        near(factors @ factors.swapaxes(1, 2), discrepancy, "Schur complement covariance")
        generators.append((probability, K[:, :n, :n], gain, factors))
    g = rng(P["forecast_seed"], D.index(name))
    full = P["forecast_proposals"][-1]
    for i in range(0, len(z), P["forecast_batch"]):
        stop = min(i + P["forecast_batch"], len(z))
        reading = z[i:stop]
        standard = g.normal(size=(len(reading), full, len(TARGET)))
        uniform = g.uniform(size=standard.shape[:2])
        path, weight, evidence = [], [], []
        if i == 0:
            near(standard[:2, :16], a[f"{name}_normal"], "forecast proposal seed")
            near(uniform[:2, :16], a[f"{name}_uniform"], "forecast parity seed")
        for law, (prior, K, transform, factor) in enumerate(generators):
            component_lp = logs(reading, prior, K)
            lp = np.logaddexp.reduce(component_lp, axis=1)
            cdf = np.cumsum(np.exp(component_lp - lp[:, None]), axis=1)
            index = np.array([np.searchsorted(q[:-1], row, side="right")
                              for q, row in zip(cdf, uniform, strict=True)])
            mu = np.einsum("kij,nj->kni", transform, reading)
            values = np.zeros_like(standard)
            for k, factor_k in enumerate(factor):
                chosen = np.where(index == k)
                values[chosen] = mu[k, chosen[0]] + np.einsum("ij,nj->ni", factor_k, standard[chosen])
            if i == 0:
                near(values[:2, :16], a[f"{name}_latent"][law], "conditional path witnesses")
            b = burden(values)
            path.append(b[:, :, 1:])
            weight.append(code_probability(b[:, :, 0], base["grid"], base["logs"]))
            evidence.append(lp)
        path, weight, evidence = map(np.array, (path, weight, evidence))
        for j, prefix in enumerate(P["forecast_proposals"]):
            sims, prob, var, ess = forecast_draws(path[:, :, :prefix], weight[:, :, :prefix],
                                                  evidence, POP[i:stop])
            near(sims, a[f"{name}_draws"][j, :, i:stop], "conditional predictive marginals")
        near(prob, a[f"{name}_model"][i:stop], "model posterior")
        near(var, a[f"{name}_variance"][i:stop], "model variance decomposition")
        near(ess, a[f"{name}_ess"][i:stop], "conditional Kish ESS", 1e-8)


def crps_terms(draws, actual):
    n, m, h = draws.shape
    x = np.sort(draws, axis=1)
    result = np.empty((n, h, 5))
    for j in range(h):
        # Independent identity for the empirical spread based on adjacent gaps.
        k = np.arange(1, m)
        spread = np.sum(np.diff(x[:, :, j], axis=1) * k * (m - k), axis=1) / m ** 2
        result[:, j, 0] = np.mean(np.abs(x[:, :, j] - actual[:, j:j+1]), axis=1) - spread
        flag = actual[:, j] > 0.8
        probability = np.sum(x[:, :, j] > 0.8, axis=1) / m
        result[:, j, 1] = np.square(probability - flag)
        lo, hi = [math.ceil(p * m) - 1 for p in CONFIG["interval"]]
        result[:, j, 2] = ((x[:, lo, j] <= actual[:, j]) & (actual[:, j] <= x[:, hi, j]))
        result[:, j, 3] = probability
        result[:, j, 4] = flag
    return result


def stratified(values):
    return stats([values[POP == k] for k in range(len(ARMS))], [1 / len(ARMS)] * len(ARMS))


def score_audit(a, result, data):
    bank = data["bank"][:, :, [CONFIG["horizons_s"].index(h) for h in H]]
    mass = data["mass"]
    sb = a["issue_forecast"]
    for j in range(len(H)):
        for k, path in enumerate(bank):
            expected = one_quantile(path[:, j], mass)
            near(sb[0, POP == k, :, j], np.tile(expected, (sum(POP == k), 1)), "T61 aware issue draws")
        mixed = one_quantile(bank[:, :, j].ravel(), np.tile(mass, len(bank)))
        near(sb[1, :, :, j], np.tile(mixed, (len(POP), 1)), "T61 uncertain issue draws")
    issue_mean = np.einsum("j,kjh->kh", mass, bank) / sum(mass)
    issue_inner = np.average((bank - issue_mean[:, None]) ** 2, weights=mass, axis=1).mean(axis=0)
    near([issue_inner, np.var(issue_mean, axis=0)], result["issue_only_variance_decomposition"],
         "issue variance decomposition")
    actual = a["target"]
    ref = [crps_terms(row, actual) for row in sb]
    for i in range(2):
        near(stratified(ref[i]), result["issue_only_score"][i], "issue only scores and uncertainty")
    for name in D:
        record = result["forecast"][name]
        prob = a[f"{name}_model"]
        near(prob.mean(axis=0), record["mean_posterior_probability"], "mean model probabilities")
        near(prob[np.arange(len(POP)), POP].mean(), record["probability_of_truth_model"],
             "mean truth model probability")
        near(a[f"{name}_variance"].mean(axis=0), record["variance_decomposition"], "mean variance split")
        near(a[f"{name}_ess"].min(), record["min_relevant_ess"], "minimum ESS", 1e-8)
        require(sum(a[f"{name}_ess"] < P["numeric"]["ess_min"]) == record["rows_below_ess"],
                "ESS refusal count mismatch")
        for j, prefix in enumerate(a[f"{name}_draws"]):
            for mode in range(2):
                scored = crps_terms(prefix[mode], actual)
                near(stratified(scored), record["by_prefix"][j]["score"][mode],
                     "augmented scores and uncertainty")
                near(stratified(ref[mode] - scored), record["by_prefix"][j]["gain"][mode],
                     "paired gains and uncertainty")


def physical_and_decision(result, density):
    z = [density[0, :, 0] >= density[1, :, 0], density[0, :, 1] < density[1, :, 1]]
    c = [stats(np.asarray([row], float), [1]) for row in z]
    near(c, result["planning"]["correct_per_model"], "physical planning accuracy")
    margin = min(item[2] for item in c) - 0.5
    expected = (math.ceil(-math.log(.05) / (2 * margin ** 2)) | 1) if margin > 0 else None
    require(expected == result["planning"]["synthetic_independent_history_count"],
            "planning bound mismatch")
    r = result["independent_confirmation"]
    limits = P["materials"]
    mi, tv = r["mi_bits"][0], np.array(r["pairwise_tv"])
    mi_ok = mi[2] > limits["identity_mi_bits"] and max(tv[:, 2]) > limits["pairwise_tv"]
    h = H.index(P["primary_horizon_s"])
    report = result["forecast"][result["selected"]]
    a, b = [np.array(row["gain"])[1, :, h, 0] for row in report["by_prefix"]]
    delta = abs(a[0] - b[0])
    ok = (b[2] > limits["forecast_crps_gain"] and delta <= limits["forecast_refinement"] and
          report["rows_below_ess"] == 0)
    uncertain = (delta > limits["forecast_refinement"] or report["rows_below_ess"] or
                 mi[2] <= limits["identity_mi_bits"] <= mi[3] or
                 any(row[2] <= limits["pairwise_tv"] <= row[3] for row in tv) or
                 b[2] <= limits["forecast_crps_gain"] <= b[3])
    decision = ("FORECAST VALUE DEMONSTRATED — SYNTHETIC ONLY" if ok else
                "DISCRIMINATING OBSERVATION IDENTIFIED" if mi_ok else
                "INCONCLUSIVE" if uncertain else "IDENTIFIABILITY LIMIT PERSISTS")
    near(delta, result["selected_forecast_refinement"], "primary refinement")
    require(bool(ok) == result["selected_forecast_material"] and
            bool(mi_ok) == result["selected_identity_resolved"] and
            decision == result["decision_if_audit_passes"], "locked disposition mismatch")
    return decision


def refusal(fn, name):
    try:
        fn()
    except (ValueError, FloatingPointError):
        return name
    raise ValueError(f"negative control accepted {name}")


def controls(arrays):
    # Imports serve mutation controls only. Numerical replay above is independent.
    from operators import CLOCK, FRAME, logsum, read_operator, root, validate_roster
    from study import information, posterior_draws

    z = arrays["A_0.2"]
    zero, _ = information(z, [np.ones(1)] * 4, [np.eye(3)[None]] * 4)
    near(zero["mi_bits"], np.zeros((2, 4)), "identical observation zero information")
    near(zero["pairwise_tv"], np.zeros((6, 4)), "identical observation zero TV")
    same_time = [covariance_groups(coordinates("B"), arm, 0.2, 4)[1][0] for arm in ARMS]
    near(same_time[0], same_time[2], "switching single-time equality")
    near(same_time[0], same_time[3], "multiscale single-time equality")
    event = np.array(P["designs"]["A"]["event"], dtype=float)
    bad_axis, bad_time, future = event.copy(), event.copy(), event.copy()
    bad_axis[:, [0, 1]] = bad_axis[:, [1, 0]]
    bad_time[0, 2] -= 0.01
    future[-1, 2] += 0.01
    shape = (4, 2, 128, len(H))
    y = np.linspace(0.1, 0.9, math.prod(shape)).reshape(shape)
    lw, density = np.zeros(shape[:-1]), np.zeros(shape[:2])
    run_1 = posterior_draws(y, lw, density, np.array([0, 1]), 128)
    run_2 = posterior_draws(y, lw, density, np.array([3, 2]), 128)
    near(run_1[0][1], run_2[0][1], "oracle label mutation cannot change mixed decision")
    near(run_1[1], run_2[1], "oracle label mutation cannot change model odds")
    near(logsum(np.array([[-1e6, -1e6 - 1]])), [-1e6 + math.log1p(math.exp(-1))], "stable density")

    def read(name, data, source="point", frame=FRAME, clock=CLOCK):
        return read_operator(name, data, frame=frame, clock=clock, source_kind=source)

    return [
        refusal(lambda: read("A", bad_axis), "wrong longitudinal/transverse support refused"),
        refusal(lambda: read("A", event, frame="unknown"), "wrong frame refused"),
        refusal(lambda: read("A", bad_time), "misaligned exposure clock refused"),
        refusal(lambda: read("A", event, clock="unknown"), "wrong clock epoch refused"),
        refusal(lambda: read("A", future), "future reading refused"),
        refusal(lambda: read("D", P["designs"]["D"]["event"]), "unqualified point-to-line conversion refused"),
        refusal(lambda: validate_roster(arrays["ids"][[0, 0]], arrays["truth_latent"][:2]),
                "duplicate history ID refused"),
        refusal(lambda: validate_roster(arrays["ids"][:2], arrays["truth_latent"][[0, 0]]),
                "duplicate realization refused"),
        refusal(lambda: root(np.array([[1.0, 2.0], [2.0, 1.0]])), "indefinite covariance refused"),
        refusal(lambda: root(np.array([[1.0, np.nan], [np.nan, 1.0]])), "nonfinite covariance refused"),
        refusal(lambda: logsum(np.array([[-np.inf, -np.inf]])), "undefined density refused"),
        "identical laws give zero information and TV",
        "oracle truth label mutation leaves model-uncertain samples and model odds intact",
    ]


def main(t61, evidence, out, repeat=None):
    result = json.loads((evidence / "results.json").read_text())
    require(sha(HERE / "protocol.json") == result["protocol_sha256"], "lock checksum mismatch")
    for line in (HERE / "sources.sha256").read_text().splitlines():
        digest, name = line.split()
        require(sha(ROOT / name) == digest, f"source checksum mismatch {name}")
    for name, digest in result["t61_hashes"].items():
        require(sha(t61 / name) == digest, f"T61 checksum mismatch {name}")
    past = json.loads((t61 / "run1/results.json").read_text())
    require(past["exact_issue_equivalence"] and result["t61_exact_issue_equivalence"], "T61 issue parity")
    require(past["disposition_if_audit_passes"] == result["t61_disposition"] ==
            "NO MATERIAL SENSITIVITY RESOLVED", "T61 primary result changed")
    near([d["point_persistence"][0][1] for d in past["prior_diagnostics"]],
         result["t61_point_persistence_plus2"], "T61 preserved +2 s descriptive persistence")
    with np.load(evidence / "raw.npz", allow_pickle=False) as raw:
        a = dict(raw)
    with np.load(t61 / "run1/arrays.npz", allow_pickle=False) as raw:
        base = {key: raw[key] for key in ("bank", "grid", "logs", "mass")}
    for tag, row in result["design_sensitivity"].items():
        name, sd = tag.rsplit("_", 1)
        info(name, float(sd), a[tag], row)
    winner = max(D, key=lambda name: result["design_sensitivity"][f"{name}_{P['obs_sd_nominal']}"]
                 ["mi_bits"][0][0])
    require(winner == result["selected"], "design ranking mismatch")
    density = info(winner, P["obs_sd_nominal"], a["confirmation"], result["independent_confirmation"])
    require(not np.array_equal(a["confirmation"], a[f"{winner}_{P['obs_sd_nominal']}"]),
            "confirmation sample overlaps design roster")
    for name in ("A", "C"):
        delta = 1e-4
        grp = coordinates(name)
        entries = np.triu_indices(len(grp), 1)
        derivatives = []
        for key, center in (("speed", 1), ("tau", 6)):
            plus = covariance_groups(grp, "frozen", **{key: center + delta})[1][0]
            minus = covariance_groups(grp, "frozen", **{key: center - delta})[1][0]
            derivatives.append((plus - minus)[entries] / (2 * delta))
        near(np.array(derivatives).T, result["transport_jacobians"][name]
             ["covariance_jacobian_speed_and_tau"], "speed and relaxation confounding")
    generated_truth(a, base)
    for name in D:
        posterior_replay(name, a, base)
    score_audit(a, result, base)
    decision = physical_and_decision(result, density)
    controls_log = controls(a)
    evidence_hash = {name: sha(evidence / name) for name in ("raw.npz", "results.json")}
    if repeat:
        require(all(sha(repeat / name) == digest for name, digest in evidence_hash.items()),
                "T62 repeated run bytes mismatch")
    out.write_text(json.dumps({"result": "PASS", "disposition": decision, "checks": ERROR,
                               "controls": controls_log, "evidence": evidence_hash,
                               "byte_repeat": repeat is not None}, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("t61", type=Path)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--repeat", type=Path)
    args = parser.parse_args()
    main(args.t61, args.evidence, args.out, args.repeat)
