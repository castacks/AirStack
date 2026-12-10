"""T65 spatial decomposition on the unchanged physical-x T64 pair roster."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
T64 = HERE.parent / "turbulence-evidence-bridge"
sys.path.insert(0, str(T64))
import score as previous

P = json.loads((HERE / "protocol.json").read_text())
N = P["native_shape"][0]
STEP = P["anchor_stride_cells"]
AXES = P["native_axes"]
SHAPE = (N // STEP,) * 3
STATS = ("D_pooled", "H_rho", "H_location_scale_interaction", "third_interaction",
         "local_cumulant_scaled", "D_gaussian_predictor", "adjusted_residual",
         "mean_local_D", "D_local_standardized_pool", "rho_pooled")
SPLIT = ("H_cross_half", "H_minus_cross_half", "mean_absolute_half_rho_difference")
VIEWS = P["transforms"]
TOL = P["thresholds"]["audit"]


def require(ok, desc):
    if not ok:
        raise ValueError(desc)


def near(actual, target, label, tolerance=TOL):
    a, b = np.asarray(actual), np.asarray(target)
    require(a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
            and np.max(np.abs(a - b)) <= tolerance, label)


def evidence(t64, audited):
    require(previous.digest(T64 / "independent-audit.json") == previous.digest(audited),
            "T64 independent audit was not reproduced")
    for line in (HERE / "sources.sha256").read_text().splitlines():
        sha, name = line.split()
        require(previous.digest(ROOT / name) == sha, f"frozen source mismatch {name}")
    checked = {}
    for line in (T64 / "evidence.sha256").read_text().splitlines():
        sha, name = line.split()
        require(previous.digest(t64 / name) == sha, f"original T64 evidence mismatch {name}")
        checked[name] = sha
    return checked


def load_baseline(t64):
    """Verify every T64 physical-x primary result before the decomposition."""
    ref = json.loads((t64 / "physical-axis-results.json").read_text())
    require(ref["decision_if_audit_passes"] == "PHYSICAL TEST INCONCLUSIVE" and
            previous.P["native_axes"] == AXES == ["z", "y", "x"] and
            previous.P["supports"][0] == ["x", P["physical_x_offset_cells"]],
            "incorrect T64 baseline contract")
    roster, paths = previous.qualify(t64 / "originals")
    decode = previous.decoder()
    prepared, baseline = [], []
    axis = AXES.index("x")
    offset = P["physical_x_offset_cells"]
    for i, (record, path) in enumerate(previous.originals(roster, paths, decode)):
        original = decode(path, "<f4", N**3)
        require(np.isfinite(original).all() and original.min() < original.max(), "bad original cube")
        lattice = original.reshape((N,) * 3)[::STEP, ::STEP, ::STEP].astype(float)
        rank, ties = previous.rank_normal(lattice)
        rank, raw = previous.centers(rank), previous.centers(lattice)
        require(int(record["seed"]) == P["seed_order"][i] and ties == ref["rows"][i]["tied_observations"]
                and sha256(lattice.astype("<f4").tobytes()).hexdigest()
                == ref["rows"][i]["anchor_value_sha256"], "changed seed lattice")
        pairs = []
        row = {}
        for name, transformed in (("rank_normal", rank), ("raw_affine", raw)):
            a = transformed.ravel()
            b = np.roll(transformed, -offset // STEP, axis=axis).ravel()
            rho, effect = previous.residual(previous.moment_matrix(a, b).mean(axis=0, keepdims=True))
            known = ref["supports"][0]["normalizations"][name]["seeds"][i]
            near([rho[0], effect[0]], [known["rho"], known["effect"]], "T64 seed statistics mismatch")
            row[name] = [rho[0], effect[0]]
            pairs.append((a, b))
        prepared.append(pairs)
        baseline.append({"seed": record["seed"], **row})
    require(len(baseline) == len(P["seed_order"]), "wrong T64 roster size")
    return baseline, prepared


def coordinates():
    return np.indices(SHAPE).reshape(3, -1).T * STEP


def index_blocks(coords, cells, origin):
    indices = ((coords - np.asarray(origin)) % N) // cells
    return np.ravel_multi_index(indices.T, (N // cells,) * 3)


def monomials(a, b):
    return np.einsum("in,jn->nij", np.array([np.ones_like(a), a, a * a]),
                     np.array([np.ones_like(b), b, b * b])).reshape(-1, 9)


def group_sums(moments, groups, count):
    return np.column_stack([np.bincount(groups, weights=column, minlength=count)
                            for column in moments.T])


def partials(m):
    """Central mixed moments using explicit binomial expansions."""
    a, b = m[..., 1, 0], m[..., 0, 1]
    va, vb = m[..., 2, 0] - a * a, m[..., 0, 2] - b * b
    c = m[..., 1, 1] - a * b
    require(np.isfinite(m).all() and np.all(va > 0) and np.all(vb > 0), "degenerate local moments")
    e12 = m[..., 1, 2] - a * m[..., 0, 2] - 2 * b * m[..., 1, 1] + 2 * a * b**2
    e21 = m[..., 2, 1] - b * m[..., 2, 0] - 2 * a * m[..., 1, 1] + 2 * b * a**2
    e22 = (m[..., 2, 2] - 2 * b * m[..., 2, 1] - 2 * a * m[..., 1, 2] + b * b * m[..., 2, 0]
           + a * a * m[..., 0, 2] + 4 * a * b * m[..., 1, 1] - 3 * a * a * b * b)
    return a, b, va, vb, c, e12, e21, e22


def decompose(sums):
    count = sums[..., 0]
    require(np.all(count > 0), "empty anchor region")
    f = count / count.sum(axis=-1, keepdims=True)
    local = (sums / count[..., None]).reshape(*count.shape, 3, 3)
    pooled = np.einsum("...g,...gij->...ij", f, local)
    mu, nu, vx, vy, cxy, _, _, fourth = partials(pooled)
    a, b, va, vb, c, t12, t21, m22 = partials(local)
    denom = vx * vy
    rho = cxy / np.sqrt(denom)
    r = c / np.sqrt(va * vb)
    rbar = np.sum(f * r, axis=-1)
    H = 2 * np.sum(f * (r - rbar[..., None]) ** 2, axis=-1)
    alpha, beta = a - mu[..., None], b - nu[..., None]
    gaussian = va * vb + 2 * c * c
    centered_gaussian = (gaussian + alpha * alpha * vb + beta * beta * va
                          + 4 * alpha * beta * c + (alpha * beta) ** 2)
    DG = np.sum(f * centered_gaussian, axis=-1) / denom - 1 - 2 * rho**2
    third = 2 * np.sum(f * (alpha * t12 + beta * t21), axis=-1) / denom
    cumulant = m22 - gaussian
    within = np.sum(f * cumulant, axis=-1) / denom
    local_D = cumulant / (va * vb)
    ave = np.sum(f * local_D, axis=-1)
    D = fourth / denom - 1 - 2 * rho**2
    near(D, DG + third + within, "mixed fourth decomposition fails numerical closure")
    return np.stack([D, H, DG - H, third, within, DG, D - DG, ave, H + ave, rho], axis=-1), r, local_D


def splits(a, b, groups, count, half):
    features = monomials(a, b)
    s = group_sums(features, 2 * groups + half, 2 * count).reshape(count, 2, 9)
    require(np.all(s[:, :, 0] == s[:, :1, 0]), "halves must have balanced regional anchors")
    _, r0, _ = decompose(s[:, 0])
    _, r1, _ = decompose(s[:, 1])
    H, _, _ = decompose(s.sum(axis=1))
    centered = (r0 - r0.mean()) * (r1 - r1.mean())
    Hcross = 2 * centered.mean()
    return np.array([Hcross, H[1] - Hcross, np.mean(np.abs(r0 - r1))])


def local_normal(a, b, bins):
    x, y = np.empty_like(a), np.empty_like(b)
    for mask in bins:
        x[mask] = previous.centers(previous.rank_normal(a[mask])[0])
        y[mask] = previous.centers(previous.rank_normal(b[mask])[0])
    return x, y


def dependency_draws(coords, seed):
    cfg = P["bootstrap"]
    out = []
    for i, (width, origin) in enumerate(zip(cfg["scales_cells"], cfg["origins_zyx"], strict=True)):
        g = index_blocks(coords, width, origin)
        rng = np.random.Generator(np.random.PCG64(cfg["base_seed"] + 10 * seed + i))
        w = rng.exponential(1, size=(cfg["draws"], (N // width)**3))
        out.append((g, w, sha256(w.astype("<f8").tobytes()).hexdigest()))
    return out


def weighted_groups(features, regions, count, block, weights):
    cross = region_block_ids(regions, block, weights.shape[1])
    table = group_sums(features, cross, count * weights.shape[1]).reshape(count, weights.shape[1], 9)
    out = np.empty((len(weights), count, 9))
    for index, row in enumerate(table):
        active = row[:, 0] > 0
        out[:, index] = weights[:, active] @ row[active]
    return out


def region_block_ids(regions, block, nblocks):
    return regions * nblocks + block


def neighbors(values, count_per_axis):
    tensor = (values - values.mean()).reshape((count_per_axis,) * 3)
    energy = np.sum(tensor**2)
    require(energy > 0, "constant local statistic")
    return [float(np.sum(tensor * np.roll(tensor, 1, axis=AXES.index(a))) / energy) for a in "xyz"]


def bands(data):
    data = np.asarray(data)
    n = len(data)
    center = np.mean(data, axis=0)
    spread = P["t_critical"][str(n - 1)] * np.std(data, axis=0, ddof=1) / np.sqrt(n)
    return {"mean": center, "t_interval": np.stack([center - spread, center + spread]),
            "positive": np.sum(data > 0, axis=0), "negative": np.sum(data < 0, axis=0)}


def classify(partitions):
    margin = P["equivalence_margin"]
    idx = {name: STATS.index(name) for name in STATS}

    def intervals(view, name):
        k = idx[name]
        return np.vstack([np.asarray(view["across_seeds"]["t_interval"])[:, k],
                          np.asarray(view["fixed_seed_spatial_intervals"])[:, :, k]])

    details = {}
    for name in P["gate_partitions"]:
        a = partitions[name]["global_rank"]
        b = partitions[name]["local_rank"]
        gap = np.array(a["split_across_seeds"]["t_interval"])[:, 1]
        residuals = np.vstack([intervals(a, "adjusted_residual"), intervals(b, "mean_local_D")])
        details[name] = {
            "positive_pooled_and_gaussian_predictor": bool(np.min(
                np.vstack([intervals(a, "D_pooled"), intervals(a, "D_gaussian_predictor")])[:, 0]) > 0),
            "residuals_equivalent": bool((residuals[:, 0] > -margin).all() and (residuals[:, 1] < margin).all()),
            "residuals_beyond_positive_margin": bool((residuals[:, 0] > margin).all()),
            "finite_window_guard": bool(gap[0] > -margin and gap[1] < margin),
        }
    if all(v["positive_pooled_and_gaussian_predictor"] and v["residuals_equivalent"]
           and v["finite_window_guard"] for v in details.values()):
        status = "HETEROGENEITY EXPLAINS OBSERVED EXCESS — EXPLORATORY"
    elif all(v["residuals_beyond_positive_margin"] and v["finite_window_guard"] for v in details.values()):
        status = "RESIDUAL DEPENDENCE EXCESS OBSERVED — EXPLORATORY"
    else:
        status = "MECHANISMS NOT IDENTIFIABLE"
    return status, details


def normal_quadrature(spec):
    nodes, w = np.polynomial.hermite.hermgauss(16)
    x, y = np.meshgrid(nodes * np.sqrt(2), nodes * np.sqrt(2), indexing="ij")
    product_weight = np.outer(w, w).ravel() / np.pi
    groups = []
    for components in spec:
        mixture = []
        for mass, a, b, vx, vy, r in components:
            u = a + np.sqrt(vx) * x
            v = b + np.sqrt(vy) * (r * x + np.sqrt(1 - r**2) * y)
            mixture.append(mass * np.einsum("i,ij->j", product_weight, monomials(u.ravel(), v.ravel())))
        groups.append(sum(mixture))
    return np.array(groups)


def analytic_cases():
    g = lambda rho: (1, 0, 0, 1, 1, rho)
    ng = [(0.75, 0, 0, 1, 1, 0.7), (0.25, 0, 0, 1, 1, -0.7)]
    return {
        "homogeneous": [[g(0.35)]] * 2,
        "regional_correlation": [[g(0.05)], [g(0.65)]],
        "regional_location_scale": [[(1, -0.4, 0.3, 0.64, 0.49, 0.1)],
                                    [(1, 0.4, -0.2, 1.44, 1.96, 0.6)]],
        "matched_covariance_non_gaussian": [ng] * 2,
    }


def sample_correlations(a, b):
    u, v = a - a.mean(axis=1, keepdims=True), b - b.mean(axis=1, keepdims=True)
    return np.sum(u * v, axis=1) / np.sqrt(np.sum(u * u, axis=1) * np.sum(v * v, axis=1))


def randomized_controls(coords):
    cfg = P["finite_control"]
    rng = np.random.default_rng(cfg["seed"])
    finite = {}
    for size in cfg["sizes"]:
        panel = []
        for _ in range(cfg["panel_repeats"]):
            shape = (cfg["groups"], size)
            a = rng.normal(size=shape)
            b = cfg["rho"] * a + np.sqrt(1 - cfg["rho"]**2) * rng.normal(size=shape)
            full = sample_correlations(a, b)
            p, q = [sample_correlations(a[:, i::2], b[:, i::2]) for i in (0, 1)]
            panel.append((2 * full.var(), 2 * np.mean((p - p.mean()) * (q - q.mean()))))
        finite[str(size)] = np.mean(panel, axis=0)
    require(all(abs(v[1]) < P["thresholds"]["finite_split_control"] for v in finite.values()) and
            finite["64"][0] > finite["512"][0] > finite["4096"][0] > 0,
            "finite-window Gaussian control failed")
    cfg = P["dependent_control"]
    rng = np.random.default_rng(cfg["seed"])
    group = index_blocks(coords, 64, [0, 0, 0])
    half = (coords // 16).sum(axis=1) % 2
    array = []
    f0, fx, fy, fz = cfg["filter_weights"]
    for _ in range(cfg["panels"]):
        noise = rng.normal(size=tuple(cfg["periodic_lattice"]))
        field = (f0 * noise + fx * np.roll(noise, 4, axis=2)
                 + fy * np.roll(noise, 1, axis=1) + fz * np.roll(noise, 1, axis=0))
        a, b = field.ravel(), np.roll(field, -cfg["shift_lattice_nodes"], axis=2).ravel()
        assert group.max() + 1 == 64
        values, _, _ = decompose(group_sums(monomials(a, b), group, 64))
        splitter = splits(a, b, group, 64, half)
        array.append([values[0], values[1], values[-1], splitter[0]])
    return finite, {"theoretical_rho": f0 * fx / (f0*f0 + fx*fx + fy*fy + fz*fz),
                    "columns": ["D", "H", "rho", "H_split"], "panels": array,
                    "mean": np.mean(array, axis=0)}


def controls(coords):
    cases = {}
    for name, spec in analytic_cases().items():
        cases[name], _, _ = decompose(normal_quadrature(spec))
    tol = P["thresholds"]["quadrature"]
    near(cases["homogeneous"][[0, 1, 6, 7, 9]], [0, 0, 0, 0, 0.35], "homogeneous control", tol)
    near(cases["regional_correlation"][[0, 1, 6, 7, 9]], [0.18, 0.18, 0, 0, 0.35],
         "regional Gaussian control", tol)
    near(cases["regional_location_scale"][[6, 7]], [0, 0], "general Gaussian mixture control", tol)
    require(abs(cases["regional_location_scale"][2]) > 0.1, "location/scale term not exercised")
    near(cases["matched_covariance_non_gaussian"][[0, 1, 6, 7, 9]], [0.735, 0, 0.735, 0.735, 0.35],
         "non-Gaussian matched covariance control", tol)
    values = np.rint(11 * np.sin(np.arange(40) * 0.8) + np.arange(40) / 13)
    transform, ties = previous.rank_normal(values)
    mapped, mapped_ties = previous.rank_normal(np.exp(values / 7))
    near(transform, mapped, "strictly monotone rank control", P["thresholds"]["rank_invariance"])
    require(ties == mapped_ties and ties > 0, "rank ties altered")
    finite, dependent = randomized_controls(coords)
    return {"quadrature": cases, "finite_window_IID": finite,
            "homogeneous_spatially_correlated": dependent,
            "rank_fixture": {"scores": transform, "tied_observations": ties}}


def run(t64, t64_audit, output):
    pins = evidence(t64, t64_audit)
    baseline, pairs = load_baseline(t64)
    coords = coordinates()
    half = ((coords // 16).sum(axis=1) % 2).astype(int)
    require(np.array_equal(half, ((coords + [0, 0, P["physical_x_offset_cells"]]) % N // 16).sum(axis=1) % 2),
            "split parity changed across partner")
    fixtures = controls(coords)
    draws = [dependency_draws(coords, seed) for seed in P["seed_order"]]
    report = {}
    for plan in P["partitions"]:
        name = plan["id"]
        size = N // plan["cells"]
        count = size ** 3
        region = index_blocks(coords, plan["cells"], plan["origin_zyx"])
        good = np.bincount(region)
        require(good.size == count and len(set(good)) == 1, "unbalanced locked partition")
        bins = np.split(np.argsort(region, kind="stable"), np.cumsum(good)[:-1])
        report[name] = {}
        for mode in VIEWS:
            output_rows, seed_stats, split_rows = [], [], []
            boot = np.zeros((2, P["bootstrap"]["draws"], len(STATS)))
            for (rank_pair, raw_pair), multipliers in zip(pairs, draws, strict=True):
                a, b = raw_pair if mode == "raw_affine" else rank_pair
                if mode == "local_rank":
                    a, b = local_normal(*raw_pair, bins)
                m = monomials(a, b)
                stat, rho, local_d = decompose(group_sums(m, region, count))
                row = {"statistics": stat, "local_rho": rho, "local_D": local_d,
                       "rho_neighbor_xyz": neighbors(rho, size), "D_neighbor_xyz": neighbors(local_d, size)}
                split = splits(a, b, region, count, half)
                row["split"] = split
                if mode in P["bootstrap"]["modes"]:
                    dr = []
                    for i, (block, weight, _) in enumerate(multipliers):
                        draws_i, _, _ = decompose(weighted_groups(m, region, count, block, weight))
                        boot[i] += draws_i / len(pairs)
                        dr.append(np.quantile(draws_i, P["quantiles"], axis=0))
                    row["within_seed_intervals"] = dr
                output_rows.append(row)
                seed_stats.append(stat)
                split_rows.append(split)
            known = {"seeds": output_rows, "across_seeds": bands(seed_stats),
                     "earlier_seeds": bands(seed_stats[:-1]), "split_across_seeds": bands(split_rows)}
            if mode in P["bootstrap"]["modes"]:
                known["fixed_seed_spatial_intervals"] = np.quantile(boot, P["quantiles"], axis=1).transpose(1, 0, 2)
            report[name][mode] = known
    status, gates = classify(report)
    result = {
        "protocol_sha256": previous.digest(HERE / "protocol.json"),
        "pinned_T64": pins,
        "T64_audit_sha256": previous.digest(t64_audit),
        "T64_reproduced_primary": baseline,
        "stats_order": STATS, "split_order": SPLIT,
        "dependency_weights_sha256": [[d[2] for d in items] for items in draws],
        "controls": fixtures,
        "partitions": report,
        "disposition_if_audit_passes": status,
        "gates": gates,
    }
    with output.open("x") as f:
        json.dump(result, f, default=lambda x: x.tolist(), indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("t64", type=Path)
    parser.add_argument("verified_t64_audit", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.t64, args.verified_t64_audit, args.output)
