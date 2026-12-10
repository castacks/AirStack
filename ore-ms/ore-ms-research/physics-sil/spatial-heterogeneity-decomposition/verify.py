"""Independent T65 verifier using polynomial translations of moment tensors."""
import argparse
import ctypes as ct
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PREVIOUS = HERE.parent / "turbulence-evidence-bridge"
sys.path.insert(0, str(PREVIOUS))
from audit import CHECKS, checksum, index_geometry, near, normal_score, provenance, read_archive, require

P = json.loads((HERE / "protocol.json").read_text())
N = P["native_shape"][0]
ORDER = ("D_pooled", "H_rho", "H_location_scale_interaction", "third_interaction",
         "local_cumulant_scaled", "D_gaussian_predictor", "adjusted_residual",
         "mean_local_D", "D_local_standardized_pool", "rho_pooled")
VIEWS = P["transforms"]


def high_order(a, b):
    return np.column_stack([a**i * b**j for i in range(3) for j in range(3)])


def translate(du, dv, tensor):
    if np.ndim(du):
        a, b = np.asarray(du), np.asarray(dv)
    else:
        a, b = np.array(du), np.array(dv)
    ones, zeros = np.ones_like(a), np.zeros_like(a)
    left = np.stack([ones, zeros, zeros, a, ones, zeros, a*a, 2*a, ones], axis=-1)
    right = np.stack([ones, zeros, zeros, b, ones, zeros, b*b, 2*b, ones], axis=-1)
    left = left.reshape(*a.shape, 3, 3)
    right = right.reshape(*a.shape, 3, 3)
    return left @ tensor @ right.swapaxes(-1, -2)


def oracle(sums):
    total = np.sum(sums[..., 0], axis=-1)
    count = sums[..., 0]
    mass = count / total[..., None]
    shape = count.shape
    local = sums.reshape(*shape, 3, 3) / count[..., None, None]
    whole = (sums.sum(axis=-2) / total[..., None]).reshape(*shape[:-1], 3, 3)
    mu, nu = whole[..., 1, 0], whole[..., 0, 1]
    gmu, gnu = local[..., 1, 0], local[..., 0, 1]
    lc = translate(-gmu, -gnu, local)
    wc = translate(-mu, -nu, whole)
    denom = wc[..., 2, 0] * wc[..., 0, 2]
    rho = wc[..., 1, 1] / np.sqrt(denom)
    d = wc[..., 2, 2] / denom - 1 - 2 * rho**2
    srho = lc[..., 1, 1] / np.sqrt(lc[..., 0, 2] * lc[..., 2, 0])
    second = 2 * (np.sum(mass * srho * srho, axis=-1) - np.sum(mass * srho, axis=-1)**2)
    gauss = np.zeros_like(lc)
    for a, b in ((0, 0), (0, 2), (2, 0), (1, 1)):
        gauss[..., a, b] = lc[..., a, b]
    gauss[..., 2, 2] = lc[..., 2, 0] * lc[..., 0, 2] + 2 * lc[..., 1, 1]**2
    dx, dy = gmu - mu[..., None], gnu - nu[..., None]
    transferred = translate(dx, dy, gauss)
    fitted = np.sum(mass * transferred[..., 2, 2], axis=-1) / denom - 1 - 2 * rho**2
    remainder = lc - gauss
    fourth = np.sum(mass * remainder[..., 2, 2], axis=-1) / denom
    shifted = translate(dx, dy, remainder)
    third = np.sum(mass * (shifted[..., 2, 2] - remainder[..., 2, 2]), axis=-1) / denom
    dependent = remainder[..., 2, 2] / (lc[..., 2, 0] * lc[..., 0, 2])
    average = np.sum(mass * dependent, axis=-1)
    near(d, fitted + fourth + third, "decomposition identities")
    return np.stack([d, second, fitted - second, third, fourth, fitted, d - fitted,
                     average, second + average, rho], axis=-1), srho, dependent


def groups_for(coords, cells, origin):
    side = N // cells
    bins = np.floor_divide(np.remainder(coords - np.asarray(origin, dtype=np.int64), N), cells)
    return bins @ np.array([side**2, side, 1], dtype=np.int64)


def grouped(rows, bins, size):
    output = np.zeros((size, rows.shape[1]))
    np.add.at(output, bins, rows)
    return output


def random(seed):
    return np.random.default_rng(seed)


def cross_half(a, b, ids, even):
    k = max(ids) + 1
    left = grouped(high_order(a[even], b[even]), ids[even], k)
    right = grouped(high_order(a[~even], b[~even]), ids[~even], k)
    require(np.array_equal(left[:, 0], right[:, 0]), "unbalanced held halves")
    _, ar, _ = oracle(left)
    _, br, _ = oracle(right)
    adjusted = 2 * (np.mean(ar * br) - np.mean(ar) * np.mean(br))
    both, _, _ = oracle(left + right)
    return [adjusted, both[1] - adjusted, np.mean(np.abs(ar - br))]


def rank_local(a, b, labels, k):
    x, y = np.empty_like(a), np.empty_like(b)
    for g in range(k):
        t = labels == g
        x[t] = normal_score(a[t])[0]
        y[t] = normal_score(b[t])[0]
    return x, y


def summary(array, record, label):
    x = np.asarray(array)
    n = len(x)
    center = np.add.reduce(x, axis=0) / n
    se = np.sqrt(np.add.reduce((x - center)**2, axis=0) / (n * (n - 1)))
    radius = P["t_critical"][str(n - 1)] * se
    near(center, record["mean"], label)
    near([center - radius, center + radius], record["t_interval"], label + " uncertainty")
    resolved = (np.abs(x) > P["thresholds"]["audit"]).all(axis=0)
    actual_counts = np.array([np.count_nonzero(x > 0, axis=0), np.count_nonzero(x < 0, axis=0)])
    reported_counts = np.array([record["positive"], record["negative"]])
    require(np.array_equal(actual_counts[:, resolved], reported_counts[:, resolved]),
            "seed sign counts beyond numeric tolerance")


def spatial_weights(coords, seed, expected):
    config = P["bootstrap"]
    for i, (cells, origin) in enumerate(zip(config["scales_cells"], config["origins_zyx"], strict=True)):
        block = groups_for(coords, cells, np.asarray(origin))
        require(len(np.unique(block)) == (N // cells)**3, "incomplete dependence block grid")
        g = random(config["base_seed"] + 10 * seed + i)
        w = g.standard_exponential((config["draws"], (N // cells)**3))
        require(sha256(w.astype("<f8").tobytes()).hexdigest() == expected[i], "block random stream changed")
        yield block, w


def spatial_resampling(rows, region, count, labels, weights):
    """Sparse intersection reduction independent of the scorer's dense layout."""
    paired = np.column_stack([region, labels])
    edges, ix = np.unique(paired, return_inverse=True, axis=0)
    table = grouped(rows, ix, len(edges))
    out = np.empty((len(weights), count, 9))
    for k in range(count):
        mask = edges[:, 0] == k
        columns = edges[mask, 1]
        out[:, k] = np.einsum("nb,bm->nm", weights[:, columns], table[mask])
    return oracle(out)[0]


def periodic_lags(values, size):
    grid = np.reshape(values - np.mean(values), (size,) * 3)
    return [
        np.vdot(grid, np.take(grid, (np.arange(size) + 1) % size, axis=axis)) / np.vdot(grid, grid)
        for axis in (2, 1, 0)
    ]


def control_moments(record, coords):
    q = record["quadrature"]
    near(q["homogeneous"], [0,0,0,0,0,0,0,0,0,.35], "homogeneous quadrature control")
    near(q["regional_correlation"], [.18,.18,0,0,0,.18,0,0,.18,.35],
         "different Gaussian correlations control")
    near(q["matched_covariance_non_gaussian"], [.735,0,0,0,.735,0,.735,.735,.735,.35],
         "matched covariance fourth dependence control")
    # Analytic Gaussian central moments, then translate to each distinct mean.
    loc = []
    for m, n, varx, vary, corr in [(-.4,.3,.64,.49,.1),(.4,-.2,1.44,1.96,.6)]:
        cov = corr * math.sqrt(varx * vary)
        central = np.array([[1,0,vary],[0,cov,0],[varx,0,varx*vary + 2*cov**2]])
        loc.append(translate(m, n, central).ravel())
    expected, _, _ = oracle(np.array(loc))
    near(expected, q["regional_location_scale"], "Gaussian location and scale control")
    vals = np.rint(11 * np.sin(np.arange(40) * .8) + np.arange(40) / 13)
    reference, ties = normal_score(vals.copy())
    observed = np.asarray(record["rank_fixture"]["scores"])
    observed = (observed - observed.mean()) / np.sqrt(np.mean((observed - observed.mean())**2))
    near(reference, observed, "independent rank-score fixture")
    near(reference, normal_score(np.exp(vals / 7))[0], "independent monotone ranks")
    require(ties == record["rank_fixture"]["tied_observations"] and ties > 0, "tie rules failed")
    c = P["finite_control"]
    rng = random(c["seed"])
    for size in c["sizes"]:
        acc = []
        for _ in range(c["panel_repeats"]):
            a = rng.standard_normal((c["groups"], size))
            b = c["rho"] * a + math.sqrt(1 - c["rho"]**2) * rng.standard_normal(a.shape)

            def corr(x, y):
                return np.array([np.corrcoef(xx, yy)[0, 1] for xx, yy in zip(x, y, strict=True)])

            full = corr(a, b)
            left, right = [corr(a[:, selectors], b[:, selectors]) for selectors in
                           (np.arange(size) % 2 == 0, np.arange(size) % 2 == 1)]
            acc.append([2 * np.var(full), 2 * (np.mean(left * right) - left.mean() * right.mean())])
        near(np.mean(acc, axis=0), record["finite_window_IID"][str(size)], "finite IID window control")
    c = P["dependent_control"]
    rng = random(c["seed"])
    points = groups_for(coords, 64, np.zeros(3))
    even = (coords // 16).sum(axis=1) % 2 == 0
    shape = tuple(c["periodic_lattice"])
    weights = np.asarray(c["filter_weights"])
    boundary = np.indices(shape)
    linear = np.ravel_multi_index(boundary.reshape(3, -1), shape)
    def shifted(axis, lag):
        cc = boundary.copy()
        cc[axis] = (cc[axis] + lag) % shape[axis]
        return np.ravel_multi_index(cc.reshape(3, -1), shape)
    sources = np.array([linear, shifted(2,-4), shifted(1,-1), shifted(0,-1)])
    partner = shifted(2, c["shift_lattice_nodes"])
    panels = []
    for _ in range(c["panels"]):
        noise = rng.standard_normal(shape).ravel()
        a = np.sum(weights[:, None] * noise[sources], axis=0)
        b = a[partner]
        stat, _, _ = oracle(grouped(high_order(a, b), points, 64))
        panels.append([stat[0], stat[1], stat[-1], cross_half(a, b, points, even)[0]])
    rec = record["homogeneous_spatially_correlated"]
    near(weights[0] * weights[1] / sum(weights * weights), rec["theoretical_rho"],
         "dependent Gaussian filter correlation")
    near(panels, rec["panels"], "spatially dependent Gaussian control")
    near(np.mean(panels, axis=0), rec["mean"], "dependent Gaussian summary")


def baseline_and_original(t64, t65, report):
    for line in (HERE / "sources.sha256").read_text().splitlines():
        digest, name = line.split()
        require(checksum(ROOT / name) == digest, f"protected input changed {name}")
    require(checksum(t65 / "t64-reverified.json") == report["T64_audit_sha256"]
            == checksum(PREVIOUS / "independent-audit.json"), "T64 verification not reproduced")
    require(report["protocol_sha256"] == checksum(HERE / "protocol.json"), "T65 lock changed")
    pinned = {}
    for entry in (PREVIOUS / "evidence.sha256").read_text().splitlines():
        digest, name = entry.split()
        require(checksum(t64 / name) == digest, f"T64 identity mismatch {name}")
        pinned[name] = digest
    require(pinned == report["pinned_T64"], "incomplete predecessor pinset")
    reference = json.loads((t64 / "physical-axis-results.json").read_text())
    require(reference["decision_if_audit_passes"] == "PHYSICAL TEST INCONCLUSIVE", "T64 disposition")
    dataset = t64 / "originals"
    roster = provenance(dataset, reference)
    lib = ct.CDLL(os.environ.get("T64_BLOSC_LIB", "libblosc.so.1"))
    lib.blosc_cbuffer_validate.argtypes = [ct.c_void_p, ct.c_size_t, ct.POINTER(ct.c_size_t)]
    lib.blosc_cbuffer_validate.restype = ct.c_int
    lib.blosc_decompress.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t]
    lib.blosc_decompress.restype = ct.c_int
    lib.blosc_set_nthreads(1)
    coords = index_geometry()
    native = np.ravel_multi_index(coords.T, (N,) * 3)
    target = coords.copy()
    target[:, 2] = (coords[:, 2] + P["physical_x_offset_cells"]) % N
    partner = np.ravel_multi_index((target // P["anchor_stride_cells"]).T,
                                   (N // P["anchor_stride_cells"],) * 3)
    require(len(np.unique(partner)) == len(coords) and np.all(
        (target[:, 2] - coords[:, 2]) % N == P["physical_x_offset_cells"]), "wrong native partner coordinates")
    rows = []
    for i, (member, row) in enumerate(zip(roster, report["T64_reproduced_primary"], strict=True)):
        require(member["seed"] == row["seed"] == P["seed_order"][i], "wrong seed lineage")
        field = read_archive(lib, dataset / member["local_path"], "<f4")
        raw = field[native].astype(float)
        require(sha256(raw.astype("<f4").tobytes()).hexdigest() == reference["rows"][i]["anchor_value_sha256"],
                "physical native lattice mismatch")
        norm = normal_score(raw)[0]
        s = (raw - raw.mean()) / raw.std()
        prepared = []
        for key, a in (("rank_normal", norm), ("raw_affine", s)):
            b = a[partner]
            mat = high_order(a, b).sum(axis=0).reshape(1, 9)
            stat, _, _ = oracle(mat)
            ref = reference["supports"][0]["normalizations"][key]["seeds"][i]
            near(stat[[9, 0]], [ref["rho"], ref["effect"]], "T64 frozen physical-x baseline")
            near(stat[[9, 0]], row[key], "T65 reproduced T64 baseline row")
            prepared.append((a, b))
        rows.append((raw, raw[partner], prepared))
    return coords, rows


def decision(partitions, target):
    margin = P["equivalence_margin"]
    verdict = {}
    for name in P["gate_partitions"]:
        rank, local = [partitions[name][key] for key in ("global_rank", "local_rank")]
        r = np.concatenate([np.asarray(rank["across_seeds"]["t_interval"])[None],
                            rank["fixed_seed_spatial_intervals"]], axis=0)
        l = np.concatenate([np.asarray(local["across_seeds"]["t_interval"])[None],
                            local["fixed_seed_spatial_intervals"]], axis=0)
        residual_intervals = np.vstack([r[..., 6], l[..., 7]])
        split = np.asarray(rank["split_across_seeds"]["t_interval"])[:, 1]
        verdict[name] = {
            "positive_pooled_and_gaussian_predictor": bool(min(r[:, 0, 0].min(), r[:, 0, 5].min()) > 0),
            "residuals_equivalent": bool(np.abs(residual_intervals).max() < margin),
            "residuals_beyond_positive_margin": bool(residual_intervals[:, 0].min() > margin),
            "finite_window_guard": bool(np.abs(split).max() < margin),
        }
    require(verdict == target["gates"], "locked mechanism gate mismatch")
    if all(q["positive_pooled_and_gaussian_predictor"] and q["residuals_equivalent"]
           and q["finite_window_guard"] for q in verdict.values()):
        result = "HETEROGENEITY EXPLAINS OBSERVED EXCESS — EXPLORATORY"
    elif all(q["residuals_beyond_positive_margin"] and q["finite_window_guard"] for q in verdict.values()):
        result = "RESIDUAL DEPENDENCE EXCESS OBSERVED — EXPLORATORY"
    else:
        result = "MECHANISMS NOT IDENTIFIABLE"
    require(target["disposition_if_audit_passes"] == result, "decision mismatch")
    return result


def run(t64, t65, result, repeat, receipt):
    report = json.loads(result.read_text())
    require(list(ORDER) == report["stats_order"], "analysis column order changed")
    coords, originals = baseline_and_original(t64, t65, report)
    controls = report["controls"]
    control_moments(controls, coords)
    even = (coords // 16).sum(axis=1) % 2 == 0
    dep = [list(spatial_weights(coords, seed, report["dependency_weights_sha256"][i]))
           for i, seed in enumerate(P["seed_order"])]
    for scheme in P["partitions"]:
        cell = scheme["cells"]
        k = (N // cell)**3
        labels = groups_for(coords, cell, np.array(scheme["origin_zyx"]))
        require(len(np.unique(labels)) == k and np.min(np.bincount(labels)) == (cell // 8)**3
                and np.max(np.bincount(labels)) == (cell // 8)**3, "wrong region occupancy")
        for mode in VIEWS:
            output = report["partitions"][scheme["id"]][mode]
            pool, halves = [], []
            combined = np.zeros((2, P["bootstrap"]["draws"], len(ORDER)))
            for (a, b, (rank, raw)), weights, expected in zip(originals, dep, output["seeds"], strict=True):
                if mode == "global_rank":
                    x, y = rank
                elif mode == "raw_affine":
                    x, y = raw
                else:
                    x, y = rank_local(a, b, labels, k)
                m = high_order(x, y)
                estimates, local_rho, local_d = oracle(grouped(m, labels, k))
                near(estimates, expected["statistics"], "all original-data mechanism moments")
                near(local_rho, expected["local_rho"], "local physical correlations")
                near(local_d, expected["local_D"], "local mixed fourth residuals")
                near(periodic_lags(local_rho, N // cell), expected["rho_neighbor_xyz"],
                     "local-rho neighbor dependence")
                near(periodic_lags(local_d, N // cell), expected["D_neighbor_xyz"],
                     "local-fourth neighbor dependence")
                split = cross_half(x, y, labels, even)
                near(split, expected["split"], "cross-half finite-window sensitivity")
                pool.append(estimates)
                halves.append(split)
                if mode in P["bootstrap"]["modes"]:
                    for i, (block, w) in enumerate(weights):
                        draws = spatial_resampling(m, labels, k, block, w)
                        combined[i] += draws / len(originals)
                        near(np.percentile(draws, [2.5,97.5], axis=0), expected["within_seed_intervals"][i],
                             "within-seed spatial uncertainty")
            summary(pool, output["across_seeds"], "across-seed mechanism summaries")
            summary(pool[:-1], output["earlier_seeds"], "earlier seed sensitivity")
            summary(halves, output["split_across_seeds"], "split across seed summaries")
            if mode in P["bootstrap"]["modes"]:
                independent = np.array([np.percentile(draw, [2.5,97.5], axis=0) for draw in combined])
                near(independent, output["fixed_seed_spatial_intervals"], "fixed-seed mean spatial uncertainty")
    outcome = decision(report["partitions"], report)
    require(checksum(result) == checksum(repeat), "independent repeat result bytes differ")
    status = {
        "result": "PASS", "disposition": outcome, "checks": CHECKS,
        "byte_identical_repeat": True, "verified_seed_count": len(originals),
        "verified_partitions": [q["id"] for q in P["partitions"]],
        "verified_T64_audit_and_rejected_axis_record": True,
        "result_sha256": checksum(result),
    }
    with receipt.open("x") as f:
        json.dump(status, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("t64", type=Path)
    parser.add_argument("t65", type=Path)
    parser.add_argument("result", type=Path)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("audit", type=Path)
    args = parser.parse_args()
    run(args.t64, args.t65, args.result, args.repeat, args.audit)
