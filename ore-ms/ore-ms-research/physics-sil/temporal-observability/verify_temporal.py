"""Independent T63 audit using scalar spectral covariances and impulse responses."""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
P = json.loads((HERE / "protocol.json").read_text())
OLD = json.loads((HERE.parent / "dependence-sensitivity/protocol.json").read_text())
CONFIG = json.loads((ROOT / "m08/config.json").read_text())
sys.path.insert(0, str(HERE.parent / "forecast-observability"))
from audit import ERROR, code_probability, covariance_groups, crps_terms, near, one_quantile, require, sha

ARMS = P["laws"]
PAIRS = list(combinations(range(len(ARMS)), 2))
H = P["horizons_s"]
POP = np.repeat(np.arange(len(ARMS)), P["evaluation_rows_per_law"])
X = (np.arange(CONFIG["segments"]) + 0.5) * CONFIG["length_m"] / CONFIG["segments"]


def cfg(name, use_scalar=True):
    options = P["scenarios"][name]
    values = P["scenarios"].get(options.get("base"), {}) | options
    times = np.array(values.get("times", P["times_s"]), dtype=float)
    select = values.get("keep", list(range(len(times)))) if use_scalar else []
    t = times[select]
    x = P["anchor_m"] + values["map"] * t
    multipliers = np.array(P["nominal_clock_offsets_multipliers"])[select]
    unknown = not values.get("known", False)
    speed = P["uncertain_speed_m_s"] if unknown else [P["known_speed_m_s"]]
    uncertainty = values.get("jitter", P["clock_halfwidth_s"] if unknown and use_scalar else 0)
    shifts = [-uncertainty, uncertainty] if uncertainty else [0]
    noise = values.get("noise", P["scalar_sd"])
    flow = values.get("velocity_sd", P["velocity_sd_m_s"]) if unknown and values.get("velocity", True) else None
    return t, x, multipliers, speed, shifts, noise, flow


def law_params(name):
    p = OLD["laws"][name]
    if name == "frozen":
        return [(1, p["tau_s"])], 0
    if name == "switching":
        return [(1, p["carrier_tau_s"])], p["flip_rate_s_inv"]
    fraction = p["fast_variance_fraction"]
    return [(fraction, p["fast_tau_s"]), (1 - fraction, p["slow_tau_s"])], 0


def features(x):
    phase = math.tau * x / CONFIG["period_m"]
    w = [math.sqrt(value) for value in CONFIG["weights"]]
    return np.array([np.full_like(phase, w[0]), w[1] * np.cos(phase), w[1] * np.sin(phase),
                     w[2] * np.cos(2 * phase), w[2] * np.sin(2 * phase)]).swapaxes(-1, 0)


def history_distribution(times, rate):
    if rate == 0:
        return [(1., np.ones(len(times)))]
    intervals = np.diff(times)
    q = (1 - np.exp(-2 * rate * intervals)) / 2
    result = []
    for h in range(2 ** max(0, len(times) - 1)):
        bits = (h >> np.arange(len(q) - 1, -1, -1)) & 1
        weight = math.prod(q[i] if bit else 1 - q[i] for i, bit in enumerate(bits))
        sign = np.array([(-1) ** sum(bits[i:]) for i in range(len(times))])
        result.append((weight, sign))
    return result


def parts(name, law, with_scalar=True, augment=False, noise_override=None):
    nominal, x, pattern, speeds, offsets, noise, flow = cfg(name, with_scalar)
    n = len(nominal)
    tau, rate = law_params(law)
    output = []
    if noise_override is not None:
        noise = noise_override
    for u_idx, u in enumerate(speeds):
        for offset_idx, offset in enumerate(offsets):
            t = nominal + pattern * offset
            xi = x - u * t
            dx = math.tau * np.subtract.outer(xi, xi) / CONFIG["period_m"]
            kernel = sum(w * np.cos(k * dx) for k, w in enumerate(CONFIG["weights"]))
            lag = np.abs(np.subtract.outer(t, t))
            marginal = sum(w * np.exp(-lag / a) for w, a in tau) * kernel
            for weight, sign in history_distribution(np.r_[t, 0] if augment else t, rate):
                s = sign[:n]
                matrix = marginal * np.outer(s, s) + np.eye(n) * noise ** 2
                velocity_group = len(offsets) * u_idx + offset_idx
                cross = np.hstack([np.sqrt(w) * features(xi) * (np.exp(t / a) * s)[:, None]
                                   for w, a in tau])
                output.append((weight / (len(speeds) * len(offsets)), u, velocity_group, matrix, cross))
    near(sum(v[0] for v in output), 1, "oracle mixture mass")
    return output, flow


def log_table(z, mixture, flow):
    result = []
    for mass, u, _, S, _ in mixture:
        n = len(S)
        lp = np.full(len(z), math.log(mass))
        if n:
            s, logdet = np.linalg.slogdet(S)
            require(s > 0 and np.linalg.eigvalsh(S)[0] > 0, "invalid temporal observation covariance")
            row = z[:, :n]
            lp -= (n * math.log(math.tau) + logdet + (row * np.linalg.solve(S, row.T).T).sum(axis=1)) / 2
        if flow is not None:
            lp -= ((z[:, -1] - u) ** 2 / flow ** 2 + math.log(math.tau * flow ** 2)) / 2
        result.append(lp)
    return np.array(result).T


def interval(terms, weights):
    average = sum(w * row.mean(axis=0) for row, w in zip(terms, weights, strict=True))
    sigma = np.sqrt(sum((w * row.std(ddof=1, axis=0)) ** 2 / len(row)
                        for row, w in zip(terms, weights, strict=True)))
    radius = P["critical"] * sigma
    return np.array([average, sigma, average - radius, average + radius])


def score_interval(terms):
    return interval([terms[POP == i] for i in range(len(ARMS))], [1 / len(ARMS)] * len(ARMS))


def verify_identity(name, raw, recorded, misspecified=False):
    n, limit, d = raw.shape
    rows = raw.reshape(n * limit, d)
    lp = []
    for law in ARMS:
        likelihood = log_table(rows, *parts(name, law))
        lp.append(np.logaddexp.reduce(likelihood, axis=1).reshape(n, limit))
    lp = np.array(lp)
    for i, prior in enumerate(P["priors"]):
        mix = np.logaddexp.reduce(lp + np.log(prior)[:, None, None], axis=0)
        evidence = [(lp[k, k] - mix[k]) * math.log2(math.e) for k in range(n)]
        key = "nominal_log_gain_bits" if misspecified else "information_bits"
        near(interval(evidence, prior), recorded[key][i], "identity information and intervals")
    if misspecified:
        right = (lp.argmax(axis=0) == np.arange(n)[:, None]).astype(float)
        near(interval(right, P["priors"][0]), recorded["nominal_equal_prior_accuracy"],
             "misspecified classification accuracy")
        return lp
    for k, (a, b) in enumerate(PAIRS):
        r = np.exp(-np.abs(lp[a, [a, b]] - lp[b, [a, b]]))
        near(interval((1 - r) / (1 + r), [0.5, 0.5]), recorded["pairwise_tv"][k],
             "identity total variation and intervals")
    return lp


def verify_moments(name, raw, record):
    plan = cfg(name)
    noise = plan[-2]
    for law, y, target in zip(ARMS, raw, record, strict=True):
        mixture, _ = parts(name, law)
        matrices = np.array([S for _, _, _, S, _ in mixture])
        weights = np.array([w for w, *_ in mixture])
        mean = np.einsum("i,ijk->jk", weights, matrices)
        r2, r4 = mean[0, 1], mean[0, 2]
        fourth = 2 * (weights @ matrices[:, 0, 1] ** 2 - r2 ** 2)
        near([r2, r4, r4 - r2 ** 2, fourth], target["analytic"], "covariance semigroup and fourth moment")
        a, b, c = y[:, :3].T
        c2, c4 = a * b, a * c
        var_a, var_b = a ** 2, b ** 2
        all_var = (a ** 2 + b ** 2 + c ** 2) / 3 - noise ** 2
        q = c2 ** 2
        scale = all_var.mean()
        x2, x4 = c2.mean() / scale, c4.mean() / scale
        r2_if = (c2 - x2 * all_var) / scale
        r4_if = (c4 - x4 * all_var) / scale
        cumulant = q.mean() - var_a.mean() * var_b.mean() - 2 * c2.mean() ** 2
        cumulant_if = q - var_a.mean() * var_b - var_b.mean() * var_a - 4 * c2.mean() * c2
        errors = np.std([r2_if, r4_if, r4_if - 2 * x2 * r2_if, cumulant_if], axis=1, ddof=1)
        error = errors / math.sqrt(len(y))
        mu = np.array([x2, x4, x4 - x2 ** 2, cumulant])
        near([mu, error, mu - P["critical"] * error, mu + P["critical"] * error],
             target["estimate"], "moment influence intervals")
    for law, expected in zip(ARMS, record, strict=True):
        variance = []
        for sd in (0, noise):
            mix, _ = parts(name, law, augment=True, noise_override=sd)
            variance.append(sum(w * (1 - np.trace(B.T @ np.linalg.solve(S, B)) / B.shape[1])
                                for w, _, _, S, B in mix))
        yield variance


def rng(seed, *ids):
    return np.random.default_rng(np.random.SeedSequence([seed, *ids]))


def burden(coeff, speed, time):
    answer = np.zeros(speed.shape)
    for value in np.unique(speed):
        group = speed == value
        latent = np.einsum("...k,xk->...x", coeff[group], features(X - value * time))
        answer[group] = np.mean(1 / (1 + np.exp(-latent)), axis=-1)
    return answer


def truth_replay(scenario, raw, baseline):
    name = f"replay_{scenario}"
    position = P["forecast_scenarios"].index(scenario)
    times, x, pattern, speed, offset, noise, vel = cfg(scenario)
    n = P["truth_proposals"]
    pooled = []
    for idx, law in enumerate(ARMS):
        tau, rate = law_params(law)
        variances, scales = np.array(tau).T
        g = rng(P["evaluation_seed"], position, idx)
        stream_u = np.array(speed)[g.integers(len(speed), size=n)]
        stream_phase = g.choice([-1, 1], size=n) * max(offset)
        chronological = np.r_[times, 0, H]
        t = chronological + stream_phase[:, None] * np.r_[pattern, 0, 0, 0]
        initials = g.normal(size=(n, len(tau), 5))
        independent = [initials]
        survival = np.ones(n)
        observations, ray = [], []
        for j, nominal in enumerate(chronological):
            if j:
                independent.append(g.normal(size=initials.shape))
                dt = t[:, j] - t[:, j - 1]
                u = g.uniform(size=n)
                survival = np.where(u < (1 - np.exp(-2 * rate * dt)) / 2, -survival, survival)
            state = independent[0] * np.exp(-(t[:, j] - t[:, 0])[:, None, None] / scales[:, None])
            for i in range(1, j + 1):
                dt = (t[:, i] - t[:, i - 1])[:, None, None] / scales[:, None]
                lag = (t[:, j] - t[:, i])[:, None, None] / scales[:, None]
                state += np.sqrt(1 - np.exp(-2 * dt)) * np.exp(-lag) * independent[i]
            coeff = np.sum(state * np.sqrt(variances)[:, None], axis=1) * survival[:, None]
            if j < len(times):
                material = x[j] - stream_u * t[:, j]
                scalar = np.einsum("ij,ij->i", features(material), coeff)
                observations.append(scalar + g.normal(scale=noise, size=n))
            else:
                ray.append(burden(coeff, stream_u, nominal))
        if vel is not None:
            observations.append(stream_u + g.normal(scale=vel, size=n))
        all_ray = np.column_stack(ray)
        log_weights = code_probability(all_ray[:, 0], baseline["grid"], baseline["logs"])
        hits = np.flatnonzero(g.uniform(size=n) < np.exp(log_weights))[:P["evaluation_rows_per_law"]]
        pooled.append((np.column_stack((np.full(len(hits), idx), hits)),
                       np.column_stack(observations)[hits], all_ray[hits], stream_u[hits]))
    for columns, key in zip(zip(*pooled, strict=True), ("ids", "z", "outcome", "speed"), strict=True):
        near(np.concatenate(columns), raw[f"{name}_{key}"], "independent truth " + key)
    roster = raw[f"{name}_ids"]
    require(len({tuple(row) for row in roster}) == len(roster), "duplicate evaluation histories")


def conditional_particles(z, scenario, law, use_scalar, individual, normal, uniforms):
    mixture, flow = individual
    probabilities = log_table(z, mixture, flow)
    total = np.logaddexp.reduce(probabilities, axis=1)
    cumulative = np.cumsum(np.exp(probabilities - total[:, None]), axis=1)
    choice = np.array([np.searchsorted(row[:-1], col, side="right")
                       for row, col in zip(cumulative, uniforms[..., 0], strict=True)])
    pars, rate = law_params(law)
    w, scales = np.asarray(pars).T
    d = len(pars) * 5
    initial = np.zeros((*choice.shape, d))
    speed = np.zeros(choice.shape)
    strata = np.empty(choice.shape, dtype=int)
    for i, (_, u, group, S, B) in enumerate(mixture):
        rows, particle = np.where(choice == i)
        if not len(rows):
            continue
        gain = np.linalg.inv(S) @ B
        cross = np.eye(d) - B.T @ gain
        near(cross, cross.T, "independent Schur symmetry")
        factor = np.linalg.cholesky(0.5 * (cross + cross.T))
        n = len(S)
        initial[rows, particle] = (z[rows, :n] @ gain
                                   + np.einsum("ij,nj->ni", factor, normal[0, rows, particle, :d]))
        speed[rows, particle] = u
        strata[rows, particle] = group
    initial = initial.reshape(*choice.shape, len(scales), 5)
    sign = np.ones_like(speed)
    path = [burden(np.sum(initial * np.sqrt(w)[:, None], axis=2), speed, 0)]
    times = [0, *H]
    for j, now in enumerate(H, 1):
        state = initial * np.exp(-now / scales[:, None])
        for k in range(1, j + 1):
            dt = times[k] - times[k - 1]
            decay = np.sqrt(1 - np.exp(-2 * dt / scales)) * np.exp(-(now - times[k]) / scales)
            state += normal[k, :, :, :d].reshape(initial.shape) * decay[:, None]
        flip = (1 - np.exp(-2 * rate * (times[j] - times[j - 1]))) / 2
        sign = np.where(uniforms[..., j] < flip, -sign, sign)
        path.append(burden(np.sum(state * np.sqrt(w)[:, None], axis=2) * sign[..., None], speed, now))
    return np.stack(path, axis=-1), total, strata


def distribution(components, baseline, truth, prefix):
    ray, log_obs, stratum = components
    paths = ray[:, :, :prefix, 1:]
    groups = stratum[:, :, :prefix]
    weights = np.exp(code_probability(ray[:, :, :prefix, 0], baseline["grid"], baseline["logs"]))
    q = np.exp(log_obs - np.max(log_obs, axis=0)) * weights.mean(axis=2)
    q /= q.sum(axis=0)
    weights /= weights.sum(axis=2, keepdims=True)
    spread = np.empty((len(truth), 3, len(H)))
    draws = np.empty((2, len(truth), CONFIG["marginal_size"], len(H)))
    ess = np.empty(len(truth))
    for i, oracle in enumerate(truth):
        model_weight = q[:, i]
        m_weights = weights[:, i]
        support = paths[:, i]
        inner, middle, model = [], [], []
        for h in range(len(H)):
            values = support[..., h]
            weighted = model_weight[:, None] * m_weights
            means = np.sum(m_weights * values, axis=1)
            average = model_weight @ means
            draws[0, i, :, h] = one_quantile(values[oracle], m_weights[oracle])
            draws[1, i, :, h] = one_quantile(values.ravel(), weighted.ravel())
            residual = np.sum(m_weights * (values - means[:, None]) ** 2, axis=1)
            nuisance = []
            for j, mean in enumerate(means):
                member = groups[j, i]
                numerator = np.bincount(member, weights=m_weights[j] * values[j])
                mass = np.bincount(member, weights=m_weights[j])
                centers = np.divide(numerator, mass, out=np.zeros_like(numerator), where=mass > 0)
                nuisance.append(mass @ (centers - mean) ** 2)
            middle.append(model_weight @ nuisance)
            inner.append(model_weight @ residual - middle[-1])
            model.append(model_weight @ (means - average) ** 2)
        spread[i] = [inner, middle, model]
        kk = (model_weight >= 0.01) | (oracle == np.arange(len(ARMS)))
        ess[i] = 1 / (m_weights[kk] ** 2).sum(axis=1).max()
    return draws, q.T, spread, ess


def verify_forecast(name, raw, baseline, result):
    tag = f"replay_{name}"
    z = raw[tag + "_z"]
    draws_record = raw[tag + "_draws"]
    oracle_odds = raw[tag + "_odds"]
    spread = raw[tag + "_variance"]
    ess = raw[tag + "_ess"]
    target = raw[tag + "_outcome"][:, 1:]
    case = P["forecast_scenarios"].index(name)
    g = rng(P["proposal_seed"], case)
    conditions = [[parts(name, law, state, True) for law in ARMS] for state in (False, True)]
    for i in range(0, len(z), P["forecast_batch"]):
        j = min(i + P["forecast_batch"], len(z))
        full = P["proposal_counts"][-1]
        normal = g.normal(size=(1 + len(H), j - i, full, 10))
        uniforms = g.uniform(size=(j - i, full, 1 + len(H)))
        for state in (0, 1):
            h = z[i:j] if state else z[i:j, len(cfg(name)[0]):]
            population = [conditional_particles(h, name, law, state, distribution, normal, uniforms)
                          for law, distribution in zip(ARMS, conditions[state], strict=True)]
            columns = [np.array(k) for k in zip(*population, strict=True)]
            if i == 0:
                near(columns[0][:, :2, :16], raw[tag + "_witnesses"][state], "conditional path witness")
            for q, prefix in enumerate(P["proposal_counts"]):
                predicted, probs, variances, ess_result = distribution(
                    columns, baseline, POP[i:j], prefix)
                near(predicted, draws_record[state, q, :, i:j], "independent predictive quantiles")
            near(probs, oracle_odds[state, i:j], "model posterior")
            near(variances, spread[state, i:j], "law and nuisance variance decomposition")
            near(ess_result, ess[state, i:j], "conditional Kish ESS", 1e-8)
    for q, reference in enumerate(result["prefixes"]):
        b, t = [[crps_terms(row, target) for row in pred[q]] for pred in draws_record]
        near([score_interval(row) for row in b], reference["issue"], "baseline scores and uncertainty")
        near([score_interval(row) for row in t], reference["temporal"], "temporal scores and uncertainty")
        near([score_interval(c0 - c1) for c0, c1 in zip(b, t, strict=True)],
             reference["gain"], "paired forecast gains and uncertainty")
    near(spread.mean(axis=1), result["variance"], "mean variance partition")
    near(oracle_odds[:, np.arange(len(POP)), POP].mean(axis=1),
         result["mean_true_model_probability"], "mean truth-model probability")
    near(ess.min(axis=1), result["min_ess"], "minimum Kish ESS", 1e-8)
    near((ess < P["thresholds"]["minimum_ess"]).sum(axis=1), result["low_ess"], "ESS roster count")


def decision(report, design, confirm):
    T = P["thresholds"]
    ident = report["confirmation"][P["primary"]]
    info, tv = ident["information_bits"][0], np.array(ident["pairwise_tv"])
    passing = tv[:, 2] > T["pair_tv"]
    resolved = info[2] > T["information_bits"] and passing.any()
    for (a, b), record in zip(PAIRS, report["planning"], strict=True):
        train = np.tanh((design[a, [a, b]] - design[b, [a, b]]) / 2)
        held_out = np.tanh((confirm[a, [a, b]] - confirm[b, [a, b]]) / 2)
        point = train.mean()
        near(point, record["threshold"], "pilot training midpoint")
        margins = [interval([held_out[0] - point], [1]), interval([point - held_out[1]], [1])]
        near(margins, record["margin"], "pilot margins on unseen histories")
        margin = min(row[2] for row in margins)
        count = math.ceil(2 * math.log(20) / margin ** 2) if margin > 0 else None
        require(count == record["synthetic_histories"], "pilot Hoeffding bound mismatch")
    forecasts = report["forecasts"][P["primary"]]
    i = H.index(P["primary_horizon_s"])
    a, b = [np.array(row["gain"])[1, :, i, 0] for row in forecasts["prefixes"]]
    refine = abs(a[0] - b[0])
    near(refine, report["forecast_refinement"], "forecast refinement")
    stable = not any(forecasts["low_ess"]) and refine <= T["forecast_refinement"]
    material = stable and b[2] > T["forecast_crps_gain"]
    overlap = (b[2] <= T["forecast_crps_gain"] <= b[3] or
               info[2] <= T["information_bits"] <= info[3] or
               any(low <= T["pair_tv"] <= hi for _, _, low, hi in tv))
    status = ("FORECAST VALUE RESOLVED — SYNTHETIC ONLY" if material else
              "TEMPORAL DISCRIMINATION RESOLVED" if resolved else
              "INCONCLUSIVE" if not stable or overlap else "IDENTIFIABILITY LIMIT PERSISTS")
    names = [[ARMS[a], ARMS[b]] for yes, (a, b) in zip(passing, PAIRS, strict=True) if yes and resolved]
    require(status == report["decision_if_audit_passes"] and bool(material) == report["material_forecast"]
            and bool(resolved) == report["identity_pass"] and names == report["resolved_pairs"],
            "disposition or pairwise gate mismatch")
    return status


def controls(raw, baseline):
    # Mutate production contracts after completing the separate numerical audit.
    from temporal import check_packet, logsum, schedule, validate_roster
    from run_temporal import posterior

    name = P["primary"]
    plan = schedule(name)
    z = raw[f"replay_{name}_z"]
    frame, clock = P["frame"], P["clock"]
    bad_path = plan.position.copy()
    bad_path[:, 0] += 0.25 * plan.times
    future = plan.times.copy()
    future[-1] = 0.01
    ids = raw[f"replay_{name}_ids"]
    rng_case = rng(71991, 0)
    bank = (rng_case.uniform(.15, .85, size=(3, 2, 256, 3)), np.zeros((3, 2)),
            np.zeros((3, 2, 256), dtype=int))
    a = posterior(bank, baseline, np.array([0, 1]), 256)
    b = posterior(bank, baseline, np.array([2, 0]), 256)
    near(a[0][1], b[0][1], "oracle law mutation leaves mixed forecast invariant")
    near(a[1], b[1], "oracle law mutation leaves posterior model odds invariant")
    near(logsum(np.array([[-1e6, -1e6 - 1]])), [-1e6 + math.log1p(math.exp(-1))], "stable log mixture")

    def reject(name, fn):
        try:
            fn()
        except (ValueError, FloatingPointError):
            return name
        raise ValueError(f"negative control accepted {name}")

    return [
        reject("wrong flow-aligned support refused",
               lambda: check_packet(name, bad_path, plan.times, frame, clock, z)),
        reject("wrong clock epoch refused",
               lambda: check_packet(name, plan.position, plan.times, frame, "other", z)),
        reject("swapped temporal order refused",
               lambda: check_packet(name, plan.position[::-1], plan.times[::-1], frame, clock, z)),
        reject("future exposure refused",
               lambda: check_packet(name, plan.position, future, frame, clock, z)),
        reject("duplicated history IDs refused",
               lambda: validate_roster(ids[[0, 0]], z[:2])),
        reject("duplicated realizations refused",
               lambda: validate_roster(ids[:2], z[[0, 0]])),
        reject("nonfinite readings refused",
               lambda: check_packet(name, plan.position, plan.times, frame, clock, z * np.nan)),
        "truth-law mutation leaves model-uncertain predictions and odds invariant",
        "issue-only replay uses velocity column exclusively in uncertain cases",
        "single-time spatial design and one-reading scalar control preserve exact temporal nonidentifiability",
    ]


def audit(artifact_root, evidence, output, repeat):
    report = json.loads((evidence / "results.json").read_text())
    require(sha(HERE / "protocol.json") == report["protocol"], "protocol hash mismatch")
    for line in (HERE / "sources.sha256").read_text().splitlines():
        hash_value, file = line.split()
        require(sha(ROOT / file) == hash_value, f"source changed {file}")
    for file, hash_value in report["pins"].items():
        require(sha(artifact_root / file) == hash_value, f"previous evidence changed {file}")
    t62 = json.loads((artifact_root / "t62/run4/results.json").read_text())
    require(t62["independent_confirmation"] == report["previous"]["retained_t62_spatial_reference"],
            "stored T62 spatial comparison changed")
    original = json.loads((HERE.parent / "forecast-observability/protocol.json").read_text())
    geom = [[tuple(row)] for row in original["designs"]["B"]["event"]]
    common = [covariance_groups(geom, law, 0.2, 4)[1][0] for law in ARMS]
    near(common, np.broadcast_to(common[0], (3, 4, 4)), "T62 spatial temporal null")
    with np.load(evidence / "raw.npz", allow_pickle=False) as f:
        raw = dict(f)
    with np.load(artifact_root / "t61/run1/arrays.npz", allow_pickle=False) as f:
        data = {key: f[key] for key in ("grid", "logs")}
    design, confirmed = {}, {}
    for name, record in report["design"].items():
        design[name] = verify_identity(name, raw["design_" + name], record)
    near(report["design"]["track_single"]["information_bits"], np.zeros((2, 4)), "one-reading no identity")
    for name, record in report["confirmation"].items():
        confirmed[name] = verify_identity(name, raw["confirm_" + name], record)
        require(not np.array_equal(raw["confirm_" + name], raw["design_" + name]),
                "confirmation reuses design data")
        if name.endswith("_known"):
            noise_inflation = list(verify_moments(name, raw["confirm_" + name],
                                                 report["known_flow_moments"][name]))
            near(noise_inflation, report["conditional_issue_state_mean_variance_noiseless_and_nominal"][name],
                 "issue-state observation-noise contribution")
    for name, row in report["parameter_misspecification"].items():
        verify_identity(P["primary"], raw["misspec_" + name], row, True)
    for name, record in report["forecasts"].items():
        truth_replay(name, raw, data)
        verify_forecast(name, raw, data, record)
    outcome = decision(report, design[P["primary"]], confirmed[P["primary"]])
    actions = controls(raw, data)
    hashes = {name: sha(evidence / name) for name in ("results.json", "raw.npz")}
    if repeat:
        require(all(sha(repeat / name) == digest for name, digest in hashes.items()), "byte repeat mismatch")
    output.write_text(json.dumps({"result": "PASS", "checks": ERROR, "controls": actions,
                                  "disposition": outcome, "byte_repeat": repeat is not None,
                                  "evidence": hashes}, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact_root", type=Path)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeat", type=Path)
    args = parser.parse_args()
    audit(args.artifact_root, args.evidence, args.output, args.repeat)
