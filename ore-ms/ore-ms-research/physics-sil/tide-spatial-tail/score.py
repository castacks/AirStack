"""Run the frozen T49 comparison using only the eight admitted CPU cubes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from hashlib import sha256
import importlib.metadata
import json
from pathlib import Path
import sys

import numba
from numcodecs import Blosc
import numpy as np
from scipy.special import ndtri

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "public-data-qualification"
PROTOCOL = SOURCE / "T49_PUBLIC_DATA_QUALIFICATION.md"
MANIFEST = SOURCE / "T49_ACQUIRED_DATA_MANIFEST.json"
PROTOCOL_SHA = "76683604e9c7490bb603284b700e9e4016efe341dfcec8830d67e99e71f09584"
MANIFEST_SHA = "d398fbe38931cea6d495cbe9af2afb61af905849836d888fcde6d0da82c003fa"
ROSTER = ((0, 0), (1, 150), (2, 300), (3, 440), (4, 583), (5, 733), (7, 835), (8, 939))
SCALES = (32, 64)
DRAWS = 16_000
SIZE, STRIDE, SHIFT = 256, 8, 16
NPAIRS = (SIZE // STRIDE) ** 3
NODES, QUAD_WEIGHTS = np.polynomial.legendre.leggauss(32)
Q = ndtri(0.1)


def write_json(path, record):
    with path.open("x") as output:
        json.dump(record, output, indent=2, allow_nan=False)
        output.write("\n")


def utc():
    return datetime.now(timezone.utc).isoformat()


def digest(path):
    with path.open("rb") as stream:
        from hashlib import file_digest
        return file_digest(stream, "sha256").hexdigest()


def checked_bytes(path, expected, length=None):
    raw = path.read_bytes()
    if sha256(raw).hexdigest() != expected or (length is not None and len(raw) != length):
        raise ValueError(f"corrupted object identity: {path.name}")
    return raw


def check_objects(records):
    ids = [row["sha256"] for row in records]
    names = [row["local_path"] for row in records]
    if len(set(ids)) != len(ids) or len(set(names)) != len(names):
        raise ValueError("duplicate object")
    if [(row["seed"], row["frame_index"]) for row in records] != list(ROSTER):
        raise ValueError("wrong roster")


def decode_chunks(data_root):
    tide = json.loads(checked_bytes(MANIFEST, MANIFEST_SHA))["sources"]["tide"]
    known = {entry["local_path"]: entry for entry in tide["source_metadata"]}

    def read(name):
        record = known[name]
        return checked_bytes(data_root / name, record["sha256"], record["bytes"])

    layout = json.loads(read("tide-theta-.zarray"))
    if (layout["dtype"], layout["shape"], layout["chunks"], layout["order"], layout["filters"]) != (
        "<f4", [1089, 256, 256, 256], [1, 256, 256, 256], "C", None
    ) or layout["compressor"] != {
        "blocksize": 0, "clevel": 3, "cname": "zstd", "id": "blosc", "shuffle": 1
    }:
        raise ValueError("unexpected native tensor encoding")

    def coord(name, dtype):
        return np.frombuffer(Blosc().decode(read(name)), dtype=dtype)

    seeds = coord("tide-seed-0", "<i8")
    times = coord("tide-t-0", "<f8")
    resolution = coord("tide-k_max_eta-0", "<f8")
    if not (seeds.shape == times.shape == resolution.shape == (1089,)):
        raise ValueError("unexpected native coordinate support")
    records = tide["acquired_cubes"]
    check_objects(records)
    cubes = {}
    receipts = []
    for row in records:
        seed, frame = row["seed"], row["frame_index"]
        if (seeds[frame] != seed or np.flatnonzero(seeds == seed)[0] != frame
                or times[frame] != row["native_time"]
                or resolution[frame] != row["resolution_kmax_eta"]
                or not np.isfinite(resolution[frame]) or resolution[frame] < 1.5
                or row["archive_path"] != f"theta/{frame}.0.0.0"
                or row["sha256"] != row["lfs_object_sha256_verified"]):
            raise ValueError(f"incorrect native identity or resolution for seed {seed}")
        raw = checked_bytes(data_root / row["local_path"], row["sha256"], row["bytes"])
        scalars = np.frombuffer(Blosc().decode(raw), dtype="<f4")
        if scalars.size != SIZE**3 or not np.isfinite(scalars).all() or scalars.min() == scalars.max():
            raise ValueError(f"invalid scalar volume for seed {seed}")
        cubes[seed] = scalars.reshape(SIZE, SIZE, SIZE)
        receipts.append({
            "seed": seed, "frame": frame, "time": float(times[frame]),
            "kmax_eta": float(resolution[frame]), "object_sha256": row["sha256"],
            "bytes": row["bytes"], "native_dtype": scalars.dtype.str,
            "shape": list(cubes[seed].shape),
        })
    return cubes, receipts


def pairs(cube):
    a = cube[::STRIDE, ::STRIDE, ::STRIDE]
    b = np.roll(a, -(SHIFT // STRIDE), axis=0)
    return a.ravel(), b.ravel()


def pair_oracle(candidate):
    """Check every source and partner index on a coordinate-coded grid."""
    x, y, z = np.indices((SIZE // STRIDE,) * 3) * STRIDE
    left = (x * SIZE + y) * SIZE + z
    right = (((x + SHIFT) % SIZE) * SIZE + y) * SIZE + z
    if any(not np.array_equal(arr, ref.ravel()) for arr, ref in zip(candidate, (left, right), strict=True)):
        raise ValueError("axis/shift fault")


@numba.njit(nogil=True)
def prefix_sum(tree, i):
    total = 0
    while i > 0:
        total += tree[i]
        i -= i & -i
    return total


@numba.njit(nogil=True)
def tails(groups, total, flags):
    previous = 0
    tied = 0
    crosses = 0
    for group in range(groups.size):
        count = groups[group]
        middle = 5 * (2 * previous + count)
        flags[group] = -1 if middle < total else (1 if middle > 9 * total else 0)
        if count > 1:
            low = 5 * (2 * previous + 1)
            high = 5 * (2 * (previous + count) - 1)
            if low < total <= high or low <= 9 * total < high:
                crosses += 1
        previous += count
        tied += count * (count - 1) // 2
    return tied, crosses


@numba.njit(nogil=True)
def weighted_counts(x_group, y_group, x_order, blocks, multiplicities, nx, ny):
    # Each row carries the multiplicity of its anchor block. Integer
    # weights exactly reproduce all ties and repeated pairs in an expanded draw.
    hist_x, hist_y = np.zeros(nx, np.int64), np.zeros(ny, np.int64)
    tails_x, tails_y = np.empty(nx, np.int8), np.empty(ny, np.int8)
    weights = np.empty(x_order.size, np.int64)
    tree = np.zeros(ny + 1, np.int64)
    out = np.empty((multiplicities.shape[0], 10), np.int64)
    for draw_index in range(multiplicities.shape[0]):
        hist_x.fill(0)
        hist_y.fill(0)
        tree.fill(0)
        total = 0
        for j in range(x_order.size):
            w = multiplicities[draw_index, blocks[j]]
            weights[j] = w
            hist_x[x_group[j]] += w
            hist_y[y_group[j]] += w
            total += w
        tie_x, cross_x = tails(hist_x, total, tails_x)
        tie_y, cross_y = tails(hist_y, total, tails_y)

        earlier = 0
        concordance = 0
        low = high = both_low = both_high = 0
        start = 0
        while start < x_order.size:
            end = start + 1
            group = x_group[x_order[start]]
            while end < x_order.size and x_group[x_order[end]] == group:
                end += 1
            for i in range(start, end):
                row = x_order[i]
                w = weights[row]
                if w == 0:
                    continue
                partner = y_group[row]
                cum = prefix_sum(tree, partner)
                cum_inclusive = prefix_sum(tree, partner + 1)
                concordance += w * (cum + cum_inclusive - earlier)
                if tails_x[group] == -1:
                    low += w
                    if tails_y[partner] == -1:
                        both_low += w
                elif tails_x[group] == 1:
                    high += w
                    if tails_y[partner] == 1:
                        both_high += w
            for i in range(start, end):
                row = x_order[i]
                w = weights[row]
                if w == 0:
                    continue
                j = y_group[row] + 1
                while j <= ny:
                    tree[j] += w
                    j += j & -j
                earlier += w
            start = end
        out[draw_index] = (
            total, concordance, tie_x, tie_y, low, high,
            both_low, both_high, cross_x, cross_y,
        )
    return out


def prepare(a, b):
    _, x_group = np.unique(a, return_inverse=True)
    _, y_group = np.unique(b, return_inverse=True)
    return x_group, y_group, np.argsort(x_group, kind="stable"), int(x_group.max()) + 1, int(y_group.max()) + 1


def tally(prepared, block_index, multiplicities):
    x, y, order, nx, ny = prepared
    return weighted_counts(x, y, order, block_index, multiplicities, nx, ny)


def gaussian_retention(tau):
    # Plackett derivative integrated after rho=sin(angle). The transformation
    # avoids the integrable 1/sqrt(1-rho^2) term at either endpoint.
    half_angle = np.asarray(tau, dtype=np.float64) * np.pi / 4
    angle = half_angle[..., None] * (NODES + 1)
    integrand = np.exp(-(Q * Q) / (1 + np.sin(angle)))
    return 0.1 + (10 / (2 * np.pi)) * half_angle * (integrand @ QUAD_WEIGHTS)


def endpoints(counts):
    total, numerator, tie_x, tie_y, low, high, ll, hh, _, _ = counts.T
    possible = total * (total - 1) // 2
    with np.errstate(divide="ignore", invalid="ignore"):
        tau = numerator / np.sqrt((possible - tie_x).astype(float) * (possible - tie_y))
        observed = 0.5 * (ll / low + hh / high)
        reference = gaussian_retention(tau)
        discrepancy = 100 * (observed - reference)
    return np.column_stack((tau, observed, reference, discrepancy))


def anchor_blocks(scale):
    axis = (np.arange(0, SIZE, STRIDE) // scale)
    n = SIZE // scale
    return ((axis[:, None, None] * n + axis[None, :, None]) * n + axis[None, None, :]).ravel()


def counts_once(a, b):
    return tally(prepare(a, b), np.zeros(a.size, np.int64), np.ones((1, 1), np.int16))


def block_residuals(a, b, reference, counts):
    x, y, _, nx, ny = prepare(a, b)
    xa, ya = np.zeros(nx, np.int8), np.zeros(ny, np.int8)
    tails(np.bincount(x), a.size, xa)
    tails(np.bincount(y), b.size, ya)
    low, high = np.asarray(counts[4:6], dtype=float) / a.size
    alo, ahi = xa[x] == -1, xa[x] == 1
    residual = 0.5 * (
        ((alo & (ya[y] == -1)) - reference * alo) / low
        + ((ahi & (ya[y] == 1)) - reference * ahi) / high
    )
    blocks = anchor_blocks(64)
    shape = (SIZE // 64,) * 3
    field = (np.bincount(blocks, weights=residual) / np.bincount(blocks)).reshape(shape)
    centered = field - np.mean(field)
    square = np.sum(centered**2)
    if not np.isfinite(square) or square == 0:
        return field, [None] * 3
    return field, [
        float(np.sum(centered * np.roll(centered, -1, axis=axis)) / square)
        for axis in range(3)
    ]


def bootstrap(prepared, scale, seed, out):
    blocks = anchor_blocks(scale)
    count = (SIZE // scale) ** 3
    rng_seed = 26_004_900 + 10 * seed + SCALES.index(scale) + 1
    rng = np.random.Generator(np.random.PCG64(rng_seed))
    draws = rng.integers(0, count, size=(DRAWS, count), dtype=np.int64)
    multiplicities = per_block_counts(draws, count)
    c = tally(prepared, blocks, multiplicities)
    e = endpoints(c)
    undefined = int((~np.isfinite(e).all(axis=1)).sum())
    interval = np.percentile(e[:, 3], [0.125, 99.875], method="linear").tolist()
    np.savez_compressed(out / f"seed-{seed}-blocks-{scale}.npz", counts=c, endpoints=e)
    return {
        "scale": scale, "rng_seed": rng_seed, "draw_count": DRAWS,
        "blocks_per_draw": count,
        "draw_index_sha256_le64": sha256(draws.astype("<i8", copy=False).tobytes()).hexdigest(),
        "undefined_draws": undefined, "interval_pp": interval if undefined == 0 else None,
    }


@numba.njit(nogil=True)
def per_block_counts(draws, count):
    weights = np.zeros(draws.shape, np.int16)
    for i in range(draws.shape[0]):
        for j in range(draws.shape[1]):
            weights[i, draws[i, j]] += 1
    return weights


def score_seed(seed, cube, out):
    a, b = pairs(cube)
    prepared = prepare(a, b)
    c = tally(prepared, np.zeros(a.size, np.int64), np.ones((1, 1), np.int16))
    tau, observed, reference, discrepancy = endpoints(c)[0]
    raw = c[0].tolist()
    gates = {
        "full_support": raw[0] == NPAIRS and min(raw[4:6]) >= 3_000,
        "no_cutoff_crossing_tie": raw[8:10] == [0, 0],
        "finite_nondegenerate_association": bool(np.isfinite(tau) and abs(tau) < 0.98),
    }
    field, autocorr = block_residuals(a, b, reference, raw)
    scales = [bootstrap(prepared, scale, seed, out) for scale in SCALES]
    intervals = [entry["interval_pp"] for entry in scales]
    complete = all(x is not None for x in intervals)
    change = [abs(a - b) for a, b in zip(*intervals)] if complete else None
    gates.update({
        "no_undefined_draws": complete,
        "interval_stability": change is not None and max(change) <= 3,
        "long_range_dependence": all(x is not None and abs(x) <= 0.3 for x in autocorr),
    })
    record = {
        "seed": seed, "count_columns": COUNT_COLUMNS, "counts": raw,
        "tau": finite_or_none(tau), "observed_retention": finite_or_none(observed),
        "gaussian_retention": finite_or_none(reference), "discrepancy_pp": finite_or_none(discrepancy),
        "scales": scales, "interval_endpoint_changes_pp": change,
        "lag_one_residual_xyz": autocorr,
        "anchor_partner_sha256": [sha256(x.astype("<f4", copy=False).tobytes()).hexdigest() for x in (a, b)],
        "gates": gates,
    }
    np.save(out / f"seed-{seed}-residual-64.npy", field, allow_pickle=False)
    write_json(out / f"seed-{seed}.json", record)
    print(f"{utc()} seed {seed} finished", flush=True)
    return record


COUNT_COLUMNS = ("pairs", "concordant_minus_discordant", "x_tied_pairs", "y_tied_pairs",
                 "low", "high", "both_low", "both_high", "x_cutoff_ties", "y_cutoff_ties")


def finite_or_none(value):
    return float(value) if np.isfinite(value) else None


def decide(intervals, gates_pass):
    if any(x is None for x in intervals):
        return "INCONCLUSIVE", None
    outer = [min(x[0] for x in intervals), max(x[1] for x in intervals)]
    if not gates_pass:
        return "INCONCLUSIVE", outer
    lo, hi = outer
    if lo > -5 and hi < 5:
        return "PASS", outer
    if lo > 5 or hi < -5:
        return "FAIL", outer
    return "INCONCLUSIVE", outer


def control_inputs():
    base = np.arange(100, dtype=np.float64) + 1
    return {
        "independent": (np.repeat(base, base.size), np.tile(base, base.size)),
        "tail_mixture": (np.tile(base, 2), np.concatenate((base, base[::-1]))),
    }


def expect_rejection(call, message):
    try:
        call()
    except ValueError as exc:
        if message in str(exc):
            return str(exc)
        raise
    raise ValueError(f"control allowed {message}")


def run_controls(out):
    report = {}
    for name, (a, b) in control_inputs().items():
        c = counts_once(a, b)
        e = endpoints(c)[0]
        expected = (0, 0.1, 0.1, 0) if name == "independent" else (0, 0.5, 0.1, 40)
        np.testing.assert_allclose(e, expected, atol=1e-12)
        np.testing.assert_array_equal(c, counts_once((a + 1) ** 3, np.log(b + 1)))
        report[name] = {"counts": c[0].tolist(), "endpoints": e.tolist(), "monotone_remap": True}

    coord = np.arange(SIZE**3, dtype=np.int32).reshape((SIZE,) * 3)
    pair_oracle(pairs(coord))
    base = coord[::STRIDE, ::STRIDE, ::STRIDE]
    for label, axis, shift in (("wrong_axis", 1, -2), ("wrong_shift", 0, -1)):
        bad = (base.ravel(), np.roll(base, shift, axis=axis).ravel())
        report[label] = expect_rejection(lambda: pair_oracle(bad), "axis/shift fault")

    records = json.loads(checked_bytes(MANIFEST, MANIFEST_SHA))["sources"]["tide"]["acquired_cubes"]
    check_objects(records)
    duplicated = [row.copy() for row in records]
    duplicated[1]["sha256"] = duplicated[0]["sha256"]
    report["duplicate_object"] = expect_rejection(lambda: check_objects(duplicated), "duplicate object")
    report["corrupted_identity"] = expect_rejection(
        lambda: checked_bytes(MANIFEST, "0" * 64), "corrupted object identity")
    grid = np.array([-0.999, -0.98, -0.75, -0.25, 0.0, 0.25, 0.75, 0.98, 0.999])
    report["cdf_grid"] = {"tau": grid.tolist(), "retention": gaussian_retention(grid).tolist()}
    a, b = control_inputs()["tail_mixture"]
    blocks = np.arange(a.size) // 50
    weights = np.array([[0, 2, 3, 1], [3, 0, 1, 0]], dtype=np.int16)
    report["weighted_fixture"] = tally(prepare(a, b), blocks, weights).tolist()
    a, b = pairs(coord)
    counts = counts_once(a, b)
    reference = endpoints(counts)[0, 2]
    residual, correlations = block_residuals(a, b, reference, counts[0].tolist())
    np.testing.assert_allclose(residual.mean(), endpoints(counts)[0, 3] / 100, atol=1e-12)
    if any(r is None or not np.isfinite(r) for r in correlations):
        raise ValueError("dependence regression failed")
    report["diagnostic_fixture"] = {"shape": list(residual.shape), "mean": float(residual.mean())}
    report["status"] = "PASS"
    write_json(out / "scorer-controls.json", report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("controls", "score"))
    parser.add_argument("out", type=Path)
    parser.add_argument("--data", type=Path, default=Path("/root/ore-ms-artifacts/t49"))
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    path = args.out
    checked_bytes(PROTOCOL, PROTOCOL_SHA)
    checked_bytes(MANIFEST, MANIFEST_SHA)
    sources = {name: digest(HERE / name) for name in ("score.py", "audit.py", "EXECUTION.md")}
    if args.mode == "controls":
        path.mkdir(parents=True, exist_ok=True)
        write_json(path / "experiment-lock.json", {
            "recorded_utc": utc(), "protocol_sha256": PROTOCOL_SHA,
            "manifest_sha256": MANIFEST_SHA, "sources": sources,
            "runtime": {name: importlib.metadata.version(name)
                        for name in ("numpy", "scipy", "numba", "llvmlite", "numcodecs")},
            "python": sys.version,
        })
        run_controls(path)
        return
    lock = json.loads((path / "experiment-lock.json").read_text())
    if lock["sources"] != sources:
        raise ValueError("scoring sources differ from the lock")
    for name in ("scorer-controls.json", "independent-controls.json"):
        controls = json.loads((path / name).read_text())
        if controls["status"] != "PASS":
            raise ValueError(f"pre-scoring controls failed: {name}")
    write_json(path / "attempt.json", {"started_utc": utc(), "sources": sources})
    try:
        cubes, admitted = decode_chunks(args.data)
    except (ValueError, OSError) as exc:
        write_json(path / "result.json", {
            "disposition": "INCONCLUSIVE", "input_error": str(exc), "per_seed": [],
        })
        return
    write_json(path / "input-admission.json", admitted)
    print(f"{utc()} eight inputs admitted", flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        outcomes = list(pool.map(lambda seed: score_seed(seed, cubes[seed], path), cubes))
    intervals = [scale["interval_pp"] for row in outcomes for scale in row["scales"]]
    gates_pass = all(all(row["gates"].values()) for row in outcomes)
    verdict, outer = decide(intervals, gates_pass)
    write_json(path / "result.json", {
        "disposition": verdict, "outer_interval_pp": outer, "all_seed_gates_pass": gates_pass,
        "per_seed": outcomes,
    })
    print(f"{utc()} {verdict} outer interval {outer}", flush=True)


if __name__ == "__main__":
    main()
