"""Reconstruct the released history set from retained metadata without reading scalar fields."""
import argparse
import ast
from collections import Counter
import ctypes as ct
from hashlib import file_digest
import json
import os
from pathlib import Path
import re
import struct
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
SIL = HERE.parent


def check(ok, label):
    if not ok:
        raise ValueError(label)


def sha(path):
    with path.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def load(path):
    return json.loads(path.read_text())


def decode(lib, path, fmt, count):
    raw = path.read_bytes()
    output = ct.create_string_buffer(8 * count)
    decoded = lib(raw, output, len(output), 1)
    check(decoded == len(output), f"bad coordinate chunk {path.name}")
    return struct.unpack("<" + str(count) + fmt, output)


def audit(originals, t65):
    expected = load(HERE / "eligibility.json")
    for row in (HERE / "sources.sha256").read_text().splitlines():
        digest, rel = row.split()
        check(sha(RESEARCH / rel) == digest, f"source mismatch {rel}")
    source = load(SIL / "public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json")["sources"]["tide"]
    check(source["doi"] == expected["release_doi"] and
          source["repository_revision"] == expected["revision"], "incorrect release identity")
    required = {"tide-.zattrs", "tide-doi-DATASHEET.md", "tide-README.md", "tide-theta-.zarray",
                "tide-seed-0", "tide-t-0", "tide-k_max_eta-0", "TIDE-code-v1.0.zip"}
    metadata = {row["local_path"]: row for row in source["source_metadata"]}
    for name in sorted(required):
        path = originals / name
        check(path.stat().st_size == metadata[name]["bytes"] and sha(path) == metadata[name]["sha256"],
              f"original metadata mismatch {name}")
    attrs = load(originals / "tide-.zattrs")
    layout = load(originals / "tide-theta-.zarray")
    count = attrs["n_frames"]
    check(attrs["case"] == expected["case"] and attrs["complete"] and "theta" in attrs["channels"]
          and layout["shape"] == [count,256,256,256] and layout["chunks"] == [1,256,256,256]
          and layout["order"] == "C" and layout["dtype"] == "<f4", "native layout")
    lib = ct.CDLL(os.environ.get("T64_BLOSC_LIB", "libblosc.so.1")).blosc_decompress_ctx
    lib.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int]
    lib.restype = ct.c_int
    seeds = decode(lib, originals / "tide-seed-0", "q", count)
    times = decode(lib, originals / "tide-t-0", "d", count)
    resolution = decode(lib, originals / "tide-k_max_eta-0", "d", count)
    roster = sorted(Counter(seeds).items())
    check([list(x) for x in roster] == expected["histories"] and
          len(roster) == attrs["n_seeds"] and count == expected["release_frames"], "release history counts")
    check([(x["seed"], x["frame_count"]) for x in source["seed_roster"]] == roster,
          "manifest and decoded seed roster differ")
    for row in source["acquired_cubes"]:
        ix = seeds.index(row["seed"])
        check(ix == row["frame_index"] and times[ix] == row["native_time"] and
              resolution[ix] == row["resolution_kmax_eta"] and resolution[ix] >= 1.5, "first-frame binding")
    with ZipFile(originals / "TIDE-code-v1.0.zip") as z:
        def read(name):
            return z.read(name).decode()
        grid = read("solver/grids.py")
        driver = read("experiments/phase_ext/run_scalar_hit.py")
        exporter = read("experiments/phase0/corpus_to_zarr.py")
        split = ast.parse(read("experiments/phase0/make_splits.py"))
        variant = read("experiments/phase_ext/configs/scalar_grad2_256_fp64.yaml")
        config = read("experiments/phase_ext/configs/scalar_sc1_256_fp64.yaml")
    values = {node.targets[0].id: node.value for node in split.body
              if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)}
    configs = ast.literal_eval(values["CONFIGS"])
    check([name for name in configs if "scalar" in name] == [expected["case"]] and
          "mean_grad: 2.0" in variant and "mean_grad: 1.0" in config, "qualified scalar case inventory")
    check("scalar 8/1089" in (originals / "tide-doi-DATASHEET.md").read_text(), "publisher cohort count")
    check("spatial axes (z, y, x)" in grid and "self.dx = 2.0 * torch.pi / N" in grid
          and "irfftn(scal.theta_hat[0]" in driver and "z_extra[i] = ex.numpy()" in exporter
          and "int(cfg.solver.forcing.ou_seed) + int(cfg.seed)" in driver
          and "cfg.seed = a.seed" in driver and "seed: 7" in config, "orientation and lineage")
    previous = load(t65 / "results.json")
    audit65 = load(SIL / "spatial-heterogeneity-decomposition/independent-audit.json")
    check(sha(t65 / "results.json") == audit65["result_sha256"], "T65 exposure artifact identity")
    seen65 = {r["seed"] for r in previous["T64_reproduced_primary"]}
    seen64 = {r["seed"] for r in source["acquired_cubes"]}
    history50 = (SIL / "tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md").read_text()
    seen50 = {int(s) for s in re.findall(r"^\| ([0-9]+) \|", history50, flags=re.M)}
    check(seen50 == seen64 == seen65 == set(expected["exposed_seeds"]), "exposure roster mismatch")
    unseen = sorted(set(seeds) - (seen50 | seen64 | seen65))
    val_test = [seed for seed, _ in roster][ast.literal_eval(values["N_TRAIN"]):]
    check(unseen == expected["candidate_holdout_seeds"] == [] and
          val_test == expected["publisher_benchmark_val_test_already_exposed"] and
          all(s in seen65 for s in val_test) and count - len(seen65) == expected["other_frames_in_exposed_histories"],
          "holdout decision")
    check(expected["matching_axis_order"] == ["z","y","x"]
          and expected["physical_x_array_axis"] == 2 and expected["shift_native_cells"] == 32, "support mapping")
    check("**INCONCLUSIVE.**" in history50 and not expected["holdout_scored"]
          and not expected["holdout_protocol_frozen"], "frozen disposition or blocked scope")
    return {"result":"PASS", "released_configs":len(configs), "native_roster":roster,
            "independent_unexposed_seed_ids":unseen, "publisher_val_test_already_exposed":val_test,
            "scalar_values_opened":0, "disposition":expected["disposition"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("retained_tide_metadata", type=Path)
    parser.add_argument("t65_artifacts", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.retained_tide_metadata, args.t65_artifacts), indent=2))
