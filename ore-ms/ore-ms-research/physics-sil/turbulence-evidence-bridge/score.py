"""Locked T64 equal-time mixed-fourth diagnosis on original TIDE scalar fields."""
import argparse
import ctypes as ct
from hashlib import file_digest, sha256
import json
import math
import os
from pathlib import Path
from statistics import NormalDist
import struct
import zipfile

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
P = json.loads((HERE / "protocol.json").read_text())
MANIFEST = HERE.parent / "public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json"
EDGE = P["native_shape"][0]
STEP = P["anchor_stride_cells"]
NODES = EDGE // STEP
SHAPE = (NODES,) * 3
QUANTILES = [0.025, 0.975]
AXES = P["native_axes"]
STATS = P["supports"]
EXPECTED_LAYOUT = {"blocksize": 0, "clevel": 3, "cname": "zstd", "id": "blosc", "shuffle": 1}
COORD_LAYOUT = EXPECTED_LAYOUT | {"clevel": 5, "cname": "lz4"}


def digest(file):
    with file.open("rb") as reader:
        return file_digest(reader, "sha256").hexdigest()


def verify_pins():
    for line in (HERE / "sources.sha256").read_text().splitlines():
        expected, name = line.split()
        if digest(ROOT / name) != expected:
            raise ValueError(f"frozen source mismatch {name}")
    if digest(MANIFEST) != P["tide_manifest_sha256"]:
        raise ValueError("manifest mismatch")


def qualify(root):
    src = json.loads(MANIFEST.read_text())["sources"]["tide"]
    roster = src["acquired_cubes"]
    if [[r["seed"], r["frame_index"]] for r in roster] != P["roster_seed_frame"]:
        raise ValueError("unqualified seed/frame roster")
    if len({r["sha256"] for r in roster}) != len(roster):
        raise ValueError("duplicate original fields")
    files = src["source_metadata"] + roster
    path = {}
    for row in files:
        file = root / row["local_path"]
        if file.stat().st_size != row["bytes"] or digest(file) != row["sha256"]:
            raise ValueError(f"incorrect original byte identity {file.name}")
        path[row["local_path"]] = file
    layout = json.loads(path["tide-theta-.zarray"].read_text())
    if (layout["shape"], layout["chunks"], layout["dtype"], layout["order"], layout["compressor"],
        layout["filters"], layout["zarr_format"]) != (
            [1089, EDGE, EDGE, EDGE], [1, EDGE, EDGE, EDGE], "<f4", "C", EXPECTED_LAYOUT, None, 2):
        raise ValueError("unsupported scalar encoding")
    for axis, dtype in (("t", "<f8"), ("seed", "<i8")):
        value = json.loads(path[f"tide-{axis}-.zarray"].read_text())
        if (value["shape"], value["chunks"], value["dtype"], value["order"], value["compressor"],
            value["filters"]) != ([1089], [1089], dtype, "C", COORD_LAYOUT, None):
            raise ValueError(f"unsupported {axis} array encoding")
    summary = path["tide-doi-DATASHEET.md"].read_text()
    if "own independent stochastic forcing drive" not in summary:
        raise ValueError("publisher forcing pedigree not established")
    with zipfile.ZipFile(path["TIDE-code-v1.0.zip"]) as source:
        yaml = source.read("experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml").decode()
        driver = source.read("experiments/phase_ext/run_scalar_hit.py").decode()
        grid = source.read("solver/grids.py").decode()
        export = source.read("experiments/phase0/corpus_to_zarr.py").decode()
    for token in ("N: 256", "nu: 0.0022", "kappa: 0.0022", "ou_seed: 1234", "mean_grad: 1.0", "seed: 7"):
        if token not in yaml:
            raise ValueError(f"missing scalar setup declaration {token}")
    if "int(cfg.solver.forcing.ou_seed) + int(cfg.seed)" not in driver:
        raise ValueError("missing forcing seed derivation")
    if (f"spatial axes ({', '.join(AXES)})" not in grid or
            "th = torch.fft.irfftn(scal.theta_hat[0], s=(N, N, N), dim=(-3, -2, -1))" not in driver or
            '"theta": th.to(torch.float32).cpu()' not in driver or "z_extra[i] = ex.numpy()" not in export):
        raise ValueError("unsupported physical coordinate to storage axis binding")
    return roster, path


def decoder():
    lib = ct.CDLL(os.environ.get("T64_BLOSC_LIB", "libblosc.so.1"))
    function = lib.blosc_decompress_ctx
    function.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int]
    function.restype = ct.c_int

    def decode(file, dtype, count):
        disk = file.read_bytes()
        data_type = np.dtype(dtype)
        decoded_bytes, blocksize, raw_bytes = struct.unpack_from("<III", disk, 4)
        if (raw_bytes != len(disk) or decoded_bytes != data_type.itemsize * count
                or disk[3] != data_type.itemsize or not 0 < blocksize <= decoded_bytes):
            raise ValueError(f"invalid compressed header {file.name}")
        output = np.empty(count, dtype=data_type)
        actual = function(disk, output.ctypes.data, output.nbytes, 1)
        if actual != output.nbytes:
            raise ValueError(f"decompression error {file.name}")
        return output

    return decode


def originals(roster, paths, decode):
    seed_array = decode(paths["tide-seed-0"], "<i8", 1089)
    time = decode(paths["tide-t-0"], "<f8", 1089)
    resolution = decode(paths["tide-k_max_eta-0"], "<f8", 1089)
    if (np.unique(seed_array).tolist() != [s for s, _ in P["roster_seed_frame"]]
            or not np.isfinite(time).all() or not np.isfinite(resolution).all()):
        raise ValueError("unexpected native coordinate roster or nonfinite support")
    for seed, frame in P["roster_seed_frame"]:
        selected = np.flatnonzero(seed_array == seed)
        if selected[0] != frame or (np.diff(time[selected]) <= 0).any():
            raise ValueError(f"wrong or disordered native frame for seed {seed}")
    for row in roster:
        seed, frame = row["seed"], row["frame_index"]
        if (seed_array[frame] != seed or time[frame] != row["native_time"]
                or resolution[frame] != row["resolution_kmax_eta"] or resolution[frame] < 1.5
                or row["archive_path"] != f"theta/{frame}.0.0.0"
                or row["lfs_object_sha256_verified"] != row["sha256"]):
            raise ValueError("unqualified stored support")
        path = paths[row["local_path"]]
        yield row, path


def rank_normal(values):
    _, reverse, counts = np.unique(values, return_inverse=True, return_counts=True)
    mid_percentile = (np.cumsum(counts) - counts / 2) / values.size
    normal = NormalDist()
    transformed = np.fromiter(map(normal.inv_cdf, mid_percentile), dtype=np.float64)
    return transformed[reverse].reshape(values.shape), int(np.sum(counts[counts > 1]))


def centers(values):
    return (values - values.mean()) / values.std()


def moment_matrix(a, b):
    return np.column_stack([a, b, a * a, b * b, a * b, a * a * b, a * b * b, (a * b) ** 2])


def residual(raw):
    a, b, x2, y2, xy, x2y, xy2, x2y2 = raw.T
    var = (x2 - a * a) * (y2 - b * b)
    if (var <= 0).any() or not np.isfinite(var).all():
        raise ValueError("ill-conditioned pair moment")
    corr = (xy - a * b) / np.sqrt(var)
    centered = (x2y2 - 2 * b * x2y - 2 * a * xy2 + b * b * x2 + a * a * y2
                + 4 * a * b * xy - 3 * (a * b) ** 2) / var
    return corr, centered - 1 - 2 * corr ** 2


def block_average(samples, size):
    """Block-major mean with C-order IDs and complete anchor counts."""
    k = NODES // size
    return samples.reshape(k, size, k, size, k, size, -1).mean(axis=(1, 3, 5)).reshape(k**3, -1)


def rosters(seed):
    out = []
    for j, scale in enumerate(P["block_scales_cells"]):
        count = (EDGE // scale) ** 3
        draw = np.random.Generator(np.random.PCG64(641000 + 10 * seed + j)).integers(
            count, size=(P["block_draws"], count))
        counts = np.stack([np.bincount(r, minlength=count) for r in draw])
        out.append((scale, counts / count, sha256(draw.astype("<i8").tobytes()).hexdigest()))
    return out


def lag_one(x, y, r, scale):
    q = np.mean(x * x * y * y)
    infl = (x * x * y * y - q - 2 * np.mean(x * y * y) * x - 2 * np.mean(x * x * y) * y
            - 4 * r * (x * y - r) + (2 * r * r - q) * (x * x + y * y - 2))
    k = EDGE // scale
    blocks = block_average(infl[:, None], scale // STEP).reshape(k, k, k)
    centered = blocks - blocks.mean()
    if (centered == 0).all():
        raise ValueError("constant block influence")
    return [float(np.sum(centered * np.roll(centered, 1, axis=axis)) / np.sum(centered ** 2))
            for axis in (AXES.index(name) for name in "xyz")]


def compare_support(values, axis, offset, draws):
    a = values.ravel()
    b = np.roll(values, -offset // STEP, axis=axis).ravel()
    moments = moment_matrix(a, b)
    rho, effect = residual(moments.mean(axis=0, keepdims=True))
    resamples = []
    intervals = []
    for scale, weights, _ in draws:
        mean_blocks = block_average(moments, scale // STEP)
        _, bootstrap = residual(weights @ mean_blocks)
        resamples.append(bootstrap)
        intervals.append(np.percentile(bootstrap, np.asarray(QUANTILES) * 100))
    return {"rho": rho[0], "effect": effect[0], "block_intervals": intervals,
            "large_block_lag_one": lag_one(a, b, rho[0], draws[-1][0])}, np.asarray(resamples)


def summaries(data):
    n = len(data)
    avg = np.mean(data)
    radius = P["t_critical"][str(n - 1)] * np.std(data, ddof=1) / np.sqrt(n)
    positive, negative = int(np.count_nonzero(data > 0)), int(np.count_nonzero(data < 0))
    active, k = positive + negative, min(positive, negative)
    p = min(1.0, 2 * sum(math.comb(active, i) for i in range(k + 1)) / 2**active)
    return {"mean": avg, "median": np.median(data),
            "range": [np.min(data), np.max(data)], "t_interval": [avg - radius, avg + radius],
            "positive": positive, "negative": negative, "sign_p_two_sided": p}


def classify(report):
    six = report["supports"][0]["normalizations"]["rank_normal"]
    res = six["across_seeds"]
    positive, negative = res["positive"], res["negative"]
    direction = 1 if positive == len(P["roster_seed_frame"]) else -1
    hand = [res["t_interval"], *six["fixed_seed_block_intervals"], report["earlier_seeds_t_interval"]]
    supported = ((positive == len(P["roster_seed_frame"]) or negative == len(P["roster_seed_frame"]))
                 and all(direction * interval[0 if direction == 1 else 1] > 0 for interval in hand))
    return "PHYSICAL DISCREPANCY OBSERVED — EXPLORATORY" if supported else "PHYSICAL TEST INCONCLUSIVE"


def run(data, output):
    verify_pins()
    roster, path = qualify(data)
    supports = [{"axis": axis, "offset_cells": offset,
                 "normalizations": {mode: {"seeds": []} for mode in ("rank_normal", "raw_affine")}}
                for axis, offset in STATS]
    reporter = {"protocol_sha256": digest(HERE / "protocol.json"), "tide_manifest": digest(MANIFEST),
                "rows": [], "supports": supports}
    retained = np.zeros((len(supports), 2, 2, P["block_draws"]))
    decode = decoder()
    for record, field in originals(roster, path, decode):
        grid = decode(field, "<f4", EDGE**3).reshape(EDGE, EDGE, EDGE)
        if not np.isfinite(grid).all() or grid.max() == grid.min():
            raise ValueError("ineligible scalar field")
        selected = grid[::STEP, ::STEP, ::STEP].astype(np.float64)
        rank, ties = rank_normal(selected)
        views = {"rank_normal": centers(rank), "raw_affine": centers(selected)}
        draws = rosters(record["seed"])
        reporter["rows"].append({
            **{k: record[k] for k in ("seed", "frame_index", "native_time", "resolution_kmax_eta",
                                     "local_path", "sha256", "bytes")},
            "forcing_rng_seed": 1234 + record["seed"], "scalar_ic_seed": 7,
            "lattice_count": selected.size, "tied_observations": ties,
            "anchor_value_sha256": sha256(selected.astype("<f4").tobytes()).hexdigest(),
            "draw_sha256": [item[2] for item in draws],
        })
        for i, (axis, offset) in enumerate(STATS):
            for j, (mode, values) in enumerate(views.items()):
                result, boot = compare_support(values, AXES.index(axis), offset, draws)
                supports[i]["normalizations"][mode]["seeds"].append(result)
                retained[i, j] += boot / len(roster)
    for i, support in enumerate(supports):
        for j, normalization in enumerate(support["normalizations"].values()):
            effects = np.array([v["effect"] for v in normalization["seeds"]])
            normalization["across_seeds"] = summaries(effects)
            normalization["fixed_seed_block_intervals"] = np.quantile(
                retained[i, j], QUANTILES, axis=1).T
    primary = [row["effect"] for row in supports[0]["normalizations"]["rank_normal"]["seeds"]]
    reporter["earlier_seeds_t_interval"] = summaries(np.array(primary[:-1]))["t_interval"]
    reporter["decision_if_audit_passes"] = classify(reporter)
    reporter["runtime"] = {"numpy": np.__version__, "c_blosc": Path(os.environ.get(
        "T64_BLOSC_LIB", "libblosc.so.1")).name}
    with output.open("x") as target:
        json.dump(reporter, target, indent=2, allow_nan=False, default=lambda x: x.tolist())
        target.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("verified_originals", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.verified_originals, args.output)
