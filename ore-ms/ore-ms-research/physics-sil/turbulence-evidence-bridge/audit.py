"""Independent T64 source, index, moment and resampling verification."""
import argparse
import ast
import ctypes as ct
from hashlib import file_digest, sha256
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import zipfile

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BASE = HERE.parent
LOCK = json.loads((HERE / "protocol.json").read_text())
MANIFEST = BASE / "public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json"
N = 256
STEP = LOCK["anchor_stride_cells"]
SUPPORT = LOCK["supports"]
CRIT = LOCK["t_critical"]
TOL = LOCK["audit_tolerance"]
CHECKS = {}


def require(cond, label):
    if not cond:
        raise ValueError(label)


def near(a, b, label):
    x, y = np.asarray(a), np.asarray(b)
    require(x.shape == y.shape, f"{label} shape")
    discrepancy = float(np.max(np.abs(x - y)))
    require(math.isfinite(discrepancy) and discrepancy <= TOL, f"{label} error {discrepancy}")
    CHECKS[label] = max(CHECKS.get(label, 0), discrepancy)


def checksum(file, algorithm="sha256"):
    with file.open("rb") as f:
        return file_digest(f, algorithm).hexdigest()


def read_archive(lib, disk, dtype):
    count = ct.c_size_t()
    payload = disk.read_bytes()
    result = lib.blosc_cbuffer_validate(payload, len(payload), ct.byref(count))
    require(result == 0 and count.value > 0 and count.value % np.dtype(dtype).itemsize == 0,
            f"codec rejected {disk.name}")
    raw = ct.create_string_buffer(count.value)
    result = lib.blosc_decompress(payload, raw, count.value)
    require(result == count.value, f"codec did not decode full object {disk.name}")
    return np.frombuffer(raw, dtype=dtype)


def provenance(disk, report):
    require(checksum(MANIFEST) == LOCK["tide_manifest_sha256"] == report["tide_manifest"],
            "T49 manifest SHA-256 mismatch")
    source = json.loads(MANIFEST.read_bytes())["sources"]["tide"]
    for line in (HERE / "sources.sha256").read_text().splitlines():
        expected, path = line.split()
        require(checksum(ROOT / path) == expected, f"frozen input changed {path}")
    for obj in source["source_metadata"] + source["acquired_cubes"]:
        file = disk / obj["local_path"]
        require(checksum(file) == obj["sha256"] and file.stat().st_size == obj["bytes"], file.name)
        if "verified_publisher_md5" in obj:
            require(checksum(file, "md5") == obj["verified_publisher_md5"], "publisher MD5 mismatch")
    layout = json.loads((disk / "tide-theta-.zarray").read_text())
    require(layout["shape"][1:] == LOCK["native_shape"] and layout["shape"][0] == 1089 and
            layout["chunks"][1:] == LOCK["native_shape"] and layout["chunks"][0] == 1 and
            layout["dtype"] == "<f4" and layout["order"] == "C" and
            layout["zarr_format"] == 2 and layout["filters"] is None and
            layout["compressor"]["id"] == "blosc" and layout["compressor"]["cname"] == "zstd",
            "unverified scalar tensor layout")
    attrs = json.loads((disk / "tide-.zattrs").read_text())
    require(attrs["complete"] and attrs["case"] == "scalar_sc1_256_fp64"
            and attrs["compute_precision"] == "fp64" and attrs["storage_precision"] == "fp32"
            and attrs["n_frames"] == 1089 and attrs["n_seeds"] == 8, "snapshot release attributes differ")
    with zipfile.ZipFile(disk / "TIDE-code-v1.0.zip") as source_code:
        config = source_code.read("experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml").decode()
        py = source_code.read("experiments/phase_ext/run_scalar_hit.py").decode()
        grid = source_code.read("solver/grids.py").decode()
        exporter = source_code.read("experiments/phase0/corpus_to_zarr.py").decode()
    # Check scalar initialization in its own YAML section, apart from velocity initialization.
    scalar = config.split("\nscalar:\n", 1)[1]
    require(scalar.split("seed: ")[-1].splitlines()[0] == "7" and
            "mean_grad: 1.0" in scalar and "kappa: 0.0022" in scalar, "scalar lineage or gradient changed")
    force = config.split("  forcing:\n", 1)[1].split("\nscalar:", 1)[0]
    require("ou_seed: 1234" in force and "stochastic_ou" in force, "forcing configuration changed")
    adders = [node for node in ast.walk(ast.parse(py)) if isinstance(node, ast.Assign)
              and isinstance(node.value, ast.BinOp) and isinstance(node.value.op, ast.Add)]
    require(any(ast.unparse(a.targets[0]) == "cfg.solver.forcing.ou_seed" and
                ast.unparse(a.value.left) == "int(cfg.solver.forcing.ou_seed)" and
                ast.unparse(a.value.right) == "int(cfg.seed)" for a in adders)
            and "--ou-seed-per-ic" in py, "run driver no longer binds forcing seed to velocity IC")
    require(LOCK["native_axes"] == ["z", "y", "x"] and "spatial axes (z, y, x)" in grid and
            "self.dx = 2.0 * torch.pi / N" in grid and
            "KZ, KY, KX = torch.meshgrid(kz, ky, kx" in grid,
            "native solver coordinates differ from the declared physical axes")
    require("irfftn(scal.theta_hat[0]" in py and '"theta": th.to(torch.float32).cpu()' in py and
            "ex = d[EXTRA]" in exporter and "z_extra[i] = ex.numpy()" in exporter,
            "scalar exporter does not preserve the native storage axis order")
    roster = source["acquired_cubes"]
    require(len({r["sha256"] for r in roster}) == len(roster) and
            len({r["local_path"] for r in roster}) == len(roster), "duplicate original cube")
    return roster


def index_geometry():
    coords = np.arange(0, N, STEP, dtype=np.int64)
    z = np.repeat(coords, len(coords)**2)
    y = np.tile(np.repeat(coords, len(coords)), len(coords))
    x = np.tile(coords, len(coords)**2)
    return np.column_stack([z, y, x])


def normal_score(x):
    # Stable roster order and independent low/high rank boundaries for ties.
    order = np.argsort(x, kind="stable")
    ordered = x[order]
    breaks = np.r_[0, np.flatnonzero(ordered[1:] != ordered[:-1]) + 1, len(ordered)]
    widths = np.diff(breaks)
    p = (breaks[1:] + breaks[:-1]) / (2 * len(x))
    lo = np.full(len(p), -9.0)
    hi = -lo
    for _ in range(54):
        midpoint = (lo + hi) / 2
        below = np.fromiter((math.erfc(-v / math.sqrt(2)) / 2 for v in midpoint),
                            dtype=float, count=len(midpoint)) < p
        lo = np.where(below, midpoint, lo)
        hi = np.where(below, hi, midpoint)
    result = np.empty_like(x)
    result[order] = np.repeat((lo + hi) / 2, widths)
    return standard(result), int(np.sum(widths[widths > 1]))


def standard(x):
    centered = x - np.add.reduce(x) / len(x)
    return centered * np.sqrt(len(x) / np.dot(centered, centered))


def matrix_moments(a, b):
    return np.array([(a**i) * (b**j) for i in range(3) for j in range(3)]).T


def fourth(m):
    mat = m.reshape(-1, 3, 3)
    x, y = mat[:, 1, 0], mat[:, 0, 1]
    one = np.ones_like(x)
    vx, vy = mat[:, 2, 0] - x * x, mat[:, 0, 2] - y * y
    cx = np.stack([x * x, -2 * x, one], axis=1)
    cy = np.stack([y * y, -2 * y, one], axis=1)
    cross = np.einsum("bi,bij,bj->b", cx, mat, cy)
    rho = (mat[:, 1, 1] - x * y) / np.sqrt(vx * vy)
    return rho, cross / (vx * vy) - 1 - 2 * rho * rho


def uncertainty_rosters(coords, seed, expected):
    res = []
    for i, width in enumerate(LOCK["block_scales_cells"]):
        k = N // width
        b = coords // width
        labels = b[:, 0] * k**2 + b[:, 1] * k + b[:, 2]
        require(np.unique(labels).size == k**3 and np.unique(np.bincount(labels)).size == 1,
                "spatial blocks not balanced over anchors")
        rng = np.random.default_rng(641000 + 10 * seed + i)
        samples = rng.integers(0, k**3, size=(LOCK["block_draws"], k**3), dtype=np.int64)
        require(sha256(samples.astype("<i8").tobytes()).hexdigest() == expected[i],
                "resampling roster mismatch")
        res.append((labels, samples, k))
    return res


def block_rows(aggregates, labels):
    n = np.bincount(labels)
    return np.column_stack([np.bincount(labels, weights=c) for c in aggregates.T]) / n[:, None]


def evaluate(a, b, draws, record):
    data = matrix_moments(a, b)
    center = np.sum(data, axis=0) / len(data)
    rho, effect = fourth(center)
    near(rho[0], record["rho"], "original pair correlation")
    near(effect[0], record["effect"], "direct Gaussian fourth contrast")
    u, v = standard(a), standard(b)
    true_rho = float(np.dot(u, v) / len(u))
    true_q = float(np.dot(u * u, v * v) / len(u))
    near([true_rho, true_q - 1 - 2 * true_rho**2], [rho[0], effect[0]], "direct standardized oracle")
    retained = []
    for idx, (labels, draws_n, width) in enumerate(draws):
        pieces = block_rows(data, labels)
        output = []
        for i in range(0, len(draws_n), 256):
            moments = pieces[draws_n[i:i + 256]].mean(axis=1)
            output.extend(fourth(moments)[1])
        near(np.percentile(output, [2.5, 97.5]), record["block_intervals"][idx], "seed block intervals")
        retained.append(output)
        if idx == len(draws) - 1:
            shift = np.eye(len(center)) * 1e-25j
            gradient = fourth(center + shift)[1].imag * 1e25
            infl = ((pieces - center) @ gradient).reshape((width,) * 3)
            infl -= infl.mean()
            neighbors = [
                np.dot(infl.ravel(), np.take(infl, (np.arange(width) + 1) % width, axis=axis).ravel())
                / np.dot(infl.ravel(), infl.ravel()) for axis in (2, 1, 0)
            ]
            near(neighbors, record["large_block_lag_one"], "influence block neighbor dependence")
    return np.array(retained)


def summary(effects, expected=None):
    n = len(effects)
    avg = math.fsum(effects) / n
    se = math.sqrt(math.fsum((x - avg) ** 2 for x in effects) / (n - 1) / n)
    radius = CRIT[str(n - 1)] * se
    ci = [avg - radius, avg + radius]
    if expected is not None:
        near(expected["t_interval"], ci, "across-seed interval")
        near([expected["median"], expected["mean"], *expected["range"]],
             [float(np.median(effects)), avg, min(effects), max(effects)], "across-seed statistics")
        k = sum(x < 0 for x in effects)
        q = sum(x > 0 for x in effects)
        t = k + q
        p = min(1, sum(math.comb(t, i) for i in range(min(k, q) + 1)) / 2 ** (t - 1))
        near([k, q, p], [expected["negative"], expected["positive"], expected["sign_p_two_sided"]],
             "exact sign probability")
    return ci


def prior_evidence(palm):
    source = BASE / "d6-replication-gate"
    result = subprocess.run([sys.executable, "-B", str(source / "audit.py"), str(palm)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
    require(result.stdout == (source / "independent-audit.json").read_bytes(),
            "T60 retained manifest and lineage audit changed")
    t50 = (BASE / "tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md").read_text()
    require("**INCONCLUSIVE.**" in t50 and "[−5.255, +6.997]" in t50
            and "seed 1 along z and seed 2 along y" in t50, "T50 interpretation changed")
    t50_source = BASE / "tide-spatial-tail"
    scorer = (t50_source / "score.py").read_text()
    auditor = (t50_source / "audit.py").read_text()
    require("b = np.roll(a, -(SHIFT // STRIDE), axis=0)" in scorer and
            "partner = 65536 * ((x + 16) % 256) + 256 * y + z" in auditor,
            "T50 storage-axis cross-reference changed")
    return {"T60_metadata_audit_byte_match": True, "T60_audit_source_sha256": checksum(source / "audit.py"),
            "T50_existing_status": "INCONCLUSIVE", "T50_rescored": False,
            "T50_storage_axis_0_is_physical_z": True,
            "T50_scorer_sha256": checksum(t50_source / "score.py"),
            "T50_auditor_sha256": checksum(t50_source / "audit.py")}


def reconcile_rejected_pass(path, corrected):
    wrong = json.loads(path.read_text())
    require(wrong["protocol_sha256"] != corrected["protocol_sha256"] and
            wrong["tide_manifest"] == corrected["tide_manifest"], "wrong-axis record lineage")
    for old_name, physical in (("x", "z"), ("y", "y"), ("z", "x")):
        old, new = [next(s for s in report["supports"] if s["axis"] == axis and
                         s["offset_cells"] == 32) for report, axis in
                    ((wrong, old_name), (corrected, physical))]
        for name, mode in old["normalizations"].items():
            corrected_mode = new["normalizations"][name]
            for a, b in zip(mode["seeds"], corrected_mode["seeds"], strict=True):
                for quantity in ("rho", "effect", "block_intervals"):
                    near(a[quantity], b[quantity], "physical-axis reconciliation")
                near(a["large_block_lag_one"][::-1], b["large_block_lag_one"],
                     "influence axis reconciliation")
    return checksum(path)


def audit(data, result_file, palm, output, repeat, rejected):
    report = json.loads(result_file.read_text())
    require(report["protocol_sha256"] == checksum(HERE / "protocol.json"), "prospective lock changed")
    fields = provenance(data, report)
    lib = ct.CDLL(os.environ.get("T64_BLOSC_LIB", "libblosc.so.1"))
    lib.blosc_cbuffer_validate.argtypes = [ct.c_void_p, ct.c_size_t, ct.POINTER(ct.c_size_t)]
    lib.blosc_cbuffer_validate.restype = ct.c_int
    lib.blosc_decompress.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t]
    lib.blosc_decompress.restype = ct.c_int
    lib.blosc_set_nthreads(1)
    seed = read_archive(lib, data / "tide-seed-0", "<i8")
    times = read_archive(lib, data / "tide-t-0", "<f8")
    eta = read_archive(lib, data / "tide-k_max_eta-0", "<f8")
    require(seed.size == times.size == eta.size == 1089 and np.isfinite(times).all()
            and np.isfinite(eta).all(), "tide coordinates incomplete")
    require(list(np.unique(seed)) == [pair[0] for pair in LOCK["roster_seed_frame"]],
            "coordinate data seed IDs differ")
    coords = index_geometry()
    base_index = np.ravel_multi_index(coords.T, (N, N, N))
    total = np.zeros((len(SUPPORT), 2, 2, LOCK["block_draws"]))
    for i, (obj, record) in enumerate(zip(fields, report["rows"], strict=True)):
        label, frame = LOCK["roster_seed_frame"][i]
        n = np.flatnonzero(seed == label)
        require(n[0] == frame and np.all(np.diff(times[n]) > 0)
                and obj["seed"] == record["seed"] == label and obj["frame_index"] == record["frame_index"] == frame
                and times[frame] == obj["native_time"] == record["native_time"]
                and eta[frame] == obj["resolution_kmax_eta"] == record["resolution_kmax_eta"] >= 1.5
                and obj["sha256"] == obj["lfs_object_sha256_verified"] == record["sha256"]
                and obj["archive_path"] == f"theta/{frame}.0.0.0"
                and obj["local_path"] == record["local_path"] and record["forcing_rng_seed"] == 1234 + label
                and record["scalar_ic_seed"] == 7 and record["lattice_count"] == len(coords),
                "unverified original scalar frame and lineage")
        cube = read_archive(lib, data / obj["local_path"], "<f4")
        require(cube.size == N ** 3 and np.isfinite(cube).all() and cube.min() < cube.max(),
                "original scalar cube incomplete")
        raw = cube[base_index]
        require(sha256(raw.astype("<f4").tobytes()).hexdigest() == record["anchor_value_sha256"],
                "wrong lattice axes or stride")
        normalized, ties = normal_score(raw.astype(float))
        require(record["tied_observations"] == ties, "native tie roster")
        native = standard(raw.astype(float))
        samples = uncertainty_rosters(coords, label, record["draw_sha256"])
        for si, (ax, distance) in enumerate(SUPPORT):
            s = report["supports"][si]
            require(s["axis"] == ax and s["offset_cells"] == distance, "unlocked support")
            # Assemble native partner linear addresses independently from the scorer's roll.
            axis = LOCK["native_axes"].index(ax)
            target = coords.copy()
            target[:, axis] = (target[:, axis] + distance) % N
            wrapped = np.ravel_multi_index((target // STEP).T, (N // STEP,) * 3)
            require(len(np.unique(wrapped)) == len(coords) and
                    np.count_nonzero(target[:, axis] < coords[:, axis]) == len(coords) * distance // N and
                    np.all((target[:, axis] - coords[:, axis]) % N == distance),
                    "invalid periodic partner identity")
            for oi, (name, values) in enumerate((("rank_normal", normalized), ("raw_affine", native))):
                target_report = s["normalizations"][name]["seeds"][i]
                total[si, oi] += evaluate(values, values[wrapped], samples, target_report) / len(fields)
    for j, record in enumerate(report["supports"]):
        for k, mode in enumerate(record["normalizations"].values()):
            summary([row["effect"] for row in mode["seeds"]], mode["across_seeds"])
            near(np.percentile(total[j, k], [2.5, 97.5], axis=1).T,
                 mode["fixed_seed_block_intervals"], "fixed-seed spatial resampling")
    p = report["supports"][0]["normalizations"]["rank_normal"]
    near(summary([v["effect"] for v in p["seeds"][:-1]]), report["earlier_seeds_t_interval"],
         "later first-frame sensitivity")
    s = p["across_seeds"]
    all_positive = s["positive"] == 8
    all_negative = s["negative"] == 8
    bands = [s["t_interval"], *p["fixed_seed_block_intervals"], report["earlier_seeds_t_interval"]]
    confirmed = ((all_positive and min(x[0] for x in bands) > 0)
                 or (all_negative and max(x[1] for x in bands) < 0))
    disposition = ("PHYSICAL DISCREPANCY OBSERVED — EXPLORATORY" if confirmed
                   else "PHYSICAL TEST INCONCLUSIVE")
    require(disposition == report["decision_if_audit_passes"], "protocol disposition")
    if repeat:
        require(checksum(result_file) == checksum(repeat), "repeat result bytes mismatch")
    hashes = {key: checksum(data / key) for key in ("restoration.json", "TIDE-code-v1.0.zip")}
    if rejected:
        hashes["axis-label-mismatch.json"] = reconcile_rejected_pass(rejected, report)
    result = {
        "result": "PASS", "resolved_disposition": disposition, "checks": CHECKS,
        "reference_lineage": prior_evidence(palm),
        "byte_identical_repeat": repeat is not None,
        "verified_source_files": len(fields) + 10,
        "verified_scalar_snapshots": len(fields),
        "result_sha256": checksum(result_file), "input_sha256": hashes,
    }
    with output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("originals", type=Path)
    parser.add_argument("results", type=Path)
    parser.add_argument("palm_metadata", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeat", type=Path)
    parser.add_argument("--rejected-axis-pass", type=Path)
    args = parser.parse_args()
    audit(args.originals, args.results, args.palm_metadata, args.output, args.repeat,
          args.rejected_axis_pass)
