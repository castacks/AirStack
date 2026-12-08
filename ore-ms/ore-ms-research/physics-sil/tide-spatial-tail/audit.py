"""Independent T50 audit using expanded samples, SciPy ranks, and Owen's T."""
import argparse
import hashlib
import json
from pathlib import Path

from numcodecs import Blosc
import numpy as np
from scipy.integrate import quad
from scipy.special import ndtr, ndtri, owens_t
from scipy.stats import kendalltau, rankdata

HERE = Path(__file__).resolve().parent
T49 = HERE.parent / "public-data-qualification"
SEEDS = {0: 0, 1: 150, 2: 300, 3: 440, 4: 583, 5: 733, 7: 835, 8: 939}
PROTOCOL = "76683604e9c7490bb603284b700e9e4016efe341dfcec8830d67e99e71f09584"
MANIFEST = "d398fbe38931cea6d495cbe9af2afb61af905849836d888fcde6d0da82c003fa"
SAMPLES = (0, 1, 127, 7999, 15999)
Q = ndtri(0.1)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def check_file(path, expected):
    data = path.read_bytes()
    if sha(data) != expected:
        raise ValueError(f"digest mismatch: {path.name}")
    return data


def save(path, result):
    with path.open("x") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")


def calibration(tau):
    rho = np.sin(np.asarray(tau) * np.pi / 2)
    a = np.sqrt((1 - rho) / (1 + rho))
    return 10 * (0.1 - 2 * owens_t(Q, a))


def direct(a, b):
    u = (rankdata(a) - 0.5) / a.size
    v = (rankdata(b) - 0.5) / b.size
    lower_u, upper_u = u < 0.1, u > 0.9
    lower_v, upper_v = v < 0.1, v > 0.9
    low = int(lower_u.sum())
    high = int(upper_u.sum())
    ll = int(np.count_nonzero(lower_u & lower_v))
    hh = int(np.count_nonzero(upper_u & upper_v))
    tau = kendalltau(a, b, variant="b").statistic
    reference = float(calibration(tau))
    observed = (ll / low + hh / high) / 2
    n0 = a.size * (a.size - 1) // 2
    ties = []
    crossings = []
    for values in (a, b):
        _, sizes = np.unique(values, return_counts=True)
        ties.append(int(np.sum(sizes * (sizes - 1) // 2)))
        right_ranks = np.cumsum(sizes)
        left_ranks = right_ranks - sizes
        first, last = (left_ranks + 0.5) / a.size, (right_ranks - 0.5) / a.size
        crossing = ((first < 0.1) & (last >= 0.1)) | ((first <= 0.9) & (last > 0.9))
        crossings.append(int(crossing.sum()))
    difference = tau * np.sqrt(float(n0 - ties[0]) * (n0 - ties[1]))
    assert abs(difference - round(difference)) < 1e-6
    return ([a.size, round(difference), *ties, low, high, ll, hh, *crossings],
            [tau, observed, reference, 100 * (observed - reference)], (u, v))


def check_controls(out):
    report = json.loads((out / "scorer-controls.json").read_text())
    assert report["status"] == "PASS"
    rank_grid = np.arange(100, dtype=float) + 1
    anchor_ind, partner_ind = np.meshgrid(rank_grid, rank_grid, indexing="ij")
    x = np.concatenate((rank_grid, rank_grid))
    y = np.concatenate((rank_grid, np.flip(rank_grid)))
    for label, a, b in (
        ("independent", anchor_ind.ravel(), partner_ind.ravel()),
        ("tail_mixture", x, y),
    ):
        count, value, _ = direct(a, b)
        assert count == report[label]["counts"]
        np.testing.assert_allclose(value, report[label]["endpoints"], atol=1e-11)
        assert direct(np.exp(a / 10), b**2)[0] == count

    np.testing.assert_allclose(
        calibration(report["cdf_grid"]["tau"]), report["cdf_grid"]["retention"], atol=2e-11, rtol=0
    )
    for tau, retained in zip(report["cdf_grid"]["tau"], report["cdf_grid"]["retention"], strict=True):
        rho = np.sin(np.pi * tau / 2)
        sd = np.sqrt(1 - rho**2)
        def density(t):
            return np.exp(-t**2 / 2) * ndtr((Q - rho * t) / sd) / np.sqrt(2 * np.pi)
        integration = 10 * quad(density, -np.inf, Q, epsabs=1e-13)[0]
        np.testing.assert_allclose(integration, retained, rtol=0, atol=2e-11)

    for i, weights in enumerate(([0, 2, 3, 1], [3, 0, 1, 0])):
        multiplicity = np.repeat(weights, 50)
        assert direct(np.repeat(x, multiplicity), np.repeat(y, multiplicity))[0] == report["weighted_fixture"][i]
    for label in ("wrong_axis", "wrong_shift", "duplicate_object", "corrupted_identity"):
        assert label in report
    return {
        "status": "PASS",
        "cdf_owens_t_and_conditional_quadrature_grid": len(report["cdf_grid"]["tau"]),
        "expanded_fixture_checks": 4,
        "scorer_controls_sha256": sha((out / "scorer-controls.json").read_bytes()),
    }


def cube_inputs(data):
    check_file(T49 / "T49_PUBLIC_DATA_QUALIFICATION.md", PROTOCOL)
    catalog = json.loads(check_file(T49 / "T49_ACQUIRED_DATA_MANIFEST.json", MANIFEST))["sources"]["tide"]
    entries = {row["local_path"]: row for row in catalog["source_metadata"]}
    coord = {}
    for basename, dtype in (
        ("tide-seed-0", "<i8"), ("tide-t-0", "<f8"), ("tide-k_max_eta-0", "<f8"),
    ):
        coord[basename] = np.frombuffer(
            Blosc().decode(check_file(data / basename, entries[basename]["sha256"])), dtype
        )
    layout_file = "tide-theta-.zarray"
    layout = json.loads(check_file(data / layout_file, entries[layout_file]["sha256"]))
    assert layout["shape"] == [1089, 256, 256, 256] and layout["dtype"] == "<f4"
    objects = catalog["acquired_cubes"]
    assert {o["seed"]: o["frame_index"] for o in objects} == SEEDS
    assert len(objects) == len({o["sha256"] for o in objects}) == 8
    for entry in objects:
        seed, frame = entry["seed"], entry["frame_index"]
        assert coord["tide-seed-0"][frame] == seed == entry["seed"]
        assert next(i for i, s in enumerate(coord["tide-seed-0"]) if s == seed) == frame
        assert coord["tide-t-0"][frame] == entry["native_time"]
        assert coord["tide-k_max_eta-0"][frame] == entry["resolution_kmax_eta"] >= 1.5
        assert entry["archive_path"] == "theta/" + str(frame) + ".0.0.0"
        compressed = check_file(data / entry["local_path"], entry["lfs_object_sha256_verified"])
        assert len(compressed) == entry["bytes"] and sha(compressed) == entry["sha256"]
        values = np.frombuffer(Blosc().decode(compressed), dtype="<f4")
        assert values.size == 256**3 and np.isfinite(values).all() and values.min() < values.max()
        yield seed, values


def pairs_and_anchors(values):
    # Use linear addresses, independently of the scorer's slicing and roll.
    row, column, height = np.unravel_index(np.arange(32**3), (32, 32, 32))
    x, y, z = row * 8, column * 8, height * 8
    anchor = 65536 * x + 256 * y + z
    partner = 65536 * ((x + 16) % 256) + 256 * y + z
    return values[anchor], values[partner], (x, y, z)


def require_all_draws(c, reported):
    n, concord, ties_x, ties_y, lower, upper, ll, hh = c[:, :8].T
    assert np.all(n == 32768)
    assert np.all((0 <= ll) & (ll <= lower) & (0 <= hh) & (hh <= upper))
    n0 = n * (n - 1) // 2
    with np.errstate(invalid="ignore", divide="ignore"):
        tau = concord / np.sqrt((n0 - ties_x).astype(float) * (n0 - ties_y))
        g = calibration(tau)
        p = (ll / lower + hh / upper) / 2
        delta = (p - g) * 100
    calc = np.column_stack((tau, p, g, delta))
    np.testing.assert_allclose(calc, reported, atol=2e-9, rtol=0, equal_nan=True)
    bad = np.count_nonzero(~np.isfinite(calc).all(axis=1))
    if bad:
        return None, int(bad)
    return np.quantile(delta, [0.00125, 0.99875], method="linear").tolist(), 0


def audit_seed(seed, values, out, row):
    a, b, (x, y, z) = pairs_and_anchors(values)
    assert row["anchor_partner_sha256"] == [sha(a.tobytes()), sha(b.tobytes())]
    count, point, (u, v) = direct(a, b)
    assert row["counts"] == count
    names = ("tau", "observed_retention", "gaussian_retention", "discrepancy_pp")
    np.testing.assert_allclose(point, [row[k] for k in names], rtol=0, atol=2e-9)
    _, _, g, _ = point
    lower, upper = (u < 0.1), (u > 0.9)
    r0 = lower.astype(float) * ((v < 0.1).astype(float) - g) / lower.mean()
    r1 = upper.astype(float) * ((v > 0.9).astype(float) - g) / upper.mean()
    residual = 0.5 * (r0 + r1)
    field = residual.reshape(4, 8, 4, 8, 4, 8).mean(axis=(1, 3, 5))
    np.testing.assert_allclose(np.load(out / f"seed-{seed}-residual-64.npy"), field, atol=2e-12)
    ac = [float(np.corrcoef(field.ravel(), np.roll(field, 1, axis=i).ravel())[0, 1]) for i in range(3)]
    np.testing.assert_allclose(row["lag_one_residual_xyz"], ac, atol=2e-10, rtol=0)

    intervals = []
    checks = 0
    for j, scale in enumerate((32, 64), 1):
        scale_row = row["scales"][j - 1]
        assert scale_row["scale"] == scale and scale_row["rng_seed"] == 26_004_900 + 10 * seed + j
        nb = 256 // scale
        ix = np.ravel_multi_index((x // scale, y // scale, z // scale), (nb,) * 3)
        gen = np.random.Generator(np.random.PCG64(26_004_900 + 10 * seed + j))
        indexes = gen.integers(0, nb**3, (16000, nb**3), dtype=np.int64)
        assert sha(indexes.astype("<i8").tobytes()) == scale_row["draw_index_sha256_le64"]
        with np.load(out / f"seed-{seed}-blocks-{scale}.npz", allow_pickle=False) as f:
            counts, endpoints = f["counts"], f["endpoints"]
        assert counts.shape == (16000, 10) and endpoints.shape == (16000, 4)
        interval, bad = require_all_draws(counts, endpoints)
        assert bad == scale_row["undefined_draws"]
        if interval is None:
            assert scale_row["interval_pp"] is None
        else:
            np.testing.assert_allclose(interval, scale_row["interval_pp"], atol=2e-9, rtol=0)
        intervals.append(interval)
        for k in SAMPLES:
            repetitions = np.bincount(indexes[k], minlength=nb**3)[ix]
            d, e, _ = direct(np.repeat(a, repetitions), np.repeat(b, repetitions))
            np.testing.assert_array_equal(d, counts[k])
            np.testing.assert_allclose(e, endpoints[k], atol=2e-9, rtol=0)
            checks += 1

    stable = all(it is not None for it in intervals)
    gates = {
        "full_support": count[0] == 32768 and min(count[4:6]) >= 3000,
        "no_cutoff_crossing_tie": count[-2:] == [0, 0],
        "finite_nondegenerate_association": bool(np.isfinite(point[0]) and abs(point[0]) < 0.98),
        "no_undefined_draws": stable,
        "interval_stability": stable and max(abs(a - b) for a, b in zip(*intervals)) <= 3,
        "long_range_dependence": all(np.isfinite(r) and abs(r) <= 0.3 for r in ac),
    }
    assert gates == row["gates"]
    return intervals, all(gates.values()), checks


def verify(out, data):
    source = json.loads((out / "result.json").read_text())
    report = {"status": "PASS", "controls": check_controls(out)}
    cubes = list(cube_inputs(data))
    intervals, all_gates, samples = [], True, 0
    for (seed, values), row in zip(cubes, source["per_seed"], strict=True):
        assert row["seed"] == seed
        audited, gate, expanded = audit_seed(seed, values, out, row)
        intervals.extend(audited)
        all_gates &= gate
        samples += expanded

    if any(x is None for x in intervals):
        outer, verdict = None, "INCONCLUSIVE"
    else:
        widest = np.asarray(intervals)
        lower, upper = float(widest[:, 0].min()), float(widest[:, 1].max())
        outer = [lower, upper]
        verdict = "INCONCLUSIVE"
        if all_gates and lower > -5 and upper < 5:
            verdict = "PASS"
        if all_gates and (lower > 5 or upper < -5):
            verdict = "FAIL"
    assert verdict == source["disposition"] and all_gates == source["all_seed_gates_pass"]
    if outer is None:
        assert source["outer_interval_pp"] is None
    else:
        np.testing.assert_allclose(outer, source["outer_interval_pp"], atol=2e-9, rtol=0)
    report.update({
        "disposition_verified": verdict, "outer_interval_pp": outer,
        "independently_recomputed_full_cube_endpoints": len(cubes),
        "replayed_expanded_bootstrap_draws": samples,
        "derived_bootstrap_rows_verified": len(cubes) * 2 * 16000,
        "result_sha256": sha((out / "result.json").read_bytes()),
    })
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("controls", "audit"))
    parser.add_argument("out", type=Path)
    parser.add_argument("--data", type=Path, default=Path("/root/ore-ms-artifacts/t49"))
    args = parser.parse_args()
    path = args.out / ("independent-controls.json" if args.mode == "controls" else "audit.json")
    try:
        report = check_controls(args.out) if args.mode == "controls" else verify(args.out, args.data)
    except Exception as exc:
        save(path, {"status": "FAIL", "error": f"{type(exc).__name__}: {exc}"})
        raise
    save(path, report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
