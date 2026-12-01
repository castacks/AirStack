"""Score sealed native RTX transmission against the frozen M02 direct term."""

import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean
import struct
import sys

HERE = Path(__file__).resolve().parent
PLAN_PATH = HERE / "plan.json"
PLAN = json.loads(PLAN_PATH.read_text())
M02 = HERE.parent / "m02"
sys.path.insert(0, str(M02))
from rgb_model import Layer, transfer


def digest(data):
    return hashlib.sha256(data).hexdigest()


def hashed(value):
    return isinstance(value, str) and len(value) == 64 and all(c in "0123456789abcdef" for c in value)


def natural(value):
    return type(value) is int and value >= 0


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite numerical measurement")
    return value


def checked(root, file, expected):
    path = (root / file).resolve()
    if Path(file).is_absolute() or not path.is_relative_to(root.resolve()):
        raise ValueError("receipt or image path escapes its bundle")
    payload = path.read_bytes()
    if digest(payload) != expected:
        raise ValueError(f"receipt or image hash mismatch: {file}")
    return payload


def load_setup(root):
    payload = (root / "setup.json").read_bytes()
    setup = json.loads(payload)
    schema = {"schema": PLAN["comparison"], "origin": "native_isaac_rtx", "length_unit": "m", "stage_meters_per_unit": 1,
              "format": PLAN["format"], "shape_hwc": PLAN["shape_hwc"], "signal_unit": PLAN["signal_unit"]}
    if any(setup.get(k) != value for k, value in schema.items()):
        raise ValueError("setup is outside the native linear-renderer and SI contract")
    identity_files = {"runtime_sha256": "runtime-identity.json", "stage_sha256": "stage.usda",
                      "acquisition_sha256": "acquisition-source.json", "witness_sha256": "witness-source.json"}
    identities = [setup[name] for name in identity_files]
    if not all(map(hashed, identities)) or identities[2] == identities[3]:
        raise ValueError("independent acquisition and witness identity is required")
    if not all(isinstance(setup.get(key), str) and setup[key] for key in ("session", "render_product", "attenuation_state")):
        raise ValueError("renderer session, render product and attenuation state must be identified")
    for key, name in identity_files.items():
        checked(root, name, setup[key])
    receipts = setup["receipts"]
    if set(receipts) != {"native-settings.json", "geometry-witness.json", "radiometry-witness.json"}:
        raise ValueError("incomplete setup receipt roster")
    controls = {name: json.loads(checked(root, name, sha)) for name, sha in receipts.items()}
    native, geometry, radiometry = (controls[key] for key in ("native-settings.json", "geometry-witness.json", "radiometry-witness.json"))
    if (native.get("producer") != "native_rtx" or native.get("runtime_sha256") != setup["runtime_sha256"]
            or native.get("attenuation_state") != setup["attenuation_state"]
            or not isinstance(native.get("effective_settings"), dict) or not native["effective_settings"]
            or native.get("homogeneous_absorption_only") is not True
            or native.get("unprocessed_linear_color") is not True or native.get("native_update_verified") is not True):
        raise ValueError("native absorption, linear color or update behavior is unqualified")
    for receipt in (geometry, radiometry):
        if receipt.get("witness_sha256") != setup["witness_sha256"]:
            raise ValueError("qualification did not come from the independent witness")
        supporting = receipt.get("supporting_files_sha256")
        if not isinstance(supporting, dict) or not supporting or not all(map(hashed, supporting.values())):
            raise ValueError("independent witness supporting evidence is missing")
        for name, sha in supporting.items():
            checked(root, name, sha)
    for role in ("reference", "holdout"):
        length = number(geometry[f"{role}_m"])
        if abs(length - PLAN[f"{role}_m"]) > PLAN["survey_tolerance_m"]:
            raise ValueError("surveyed path is outside the locked geometry")
    if radiometry.get("source_isolation_qualified") is not True:
        raise ValueError("source-correlated path and other light are unbounded")
    bounds = radiometry["transmission_bounds"]
    if set(bounds) != {"linearity", "source_leakage", "drift", "geometry_and_format"}:
        raise ValueError("uncertainty budget is incomplete")
    values = [number(value) for value in bounds.values()]
    if min(values) < 0 or math.fsum(values) > PLAN["max_systematic_bound_T"]:
        raise ValueError("uncertainty budget exceeds the prospective limit")
    return setup, digest(payload), geometry, math.fsum(values)


def pixel(payload):
    height, width, channels = PLAN["shape_hwc"]
    if len(payload) != 2 * height * width * channels:
        raise ValueError("native color buffer size does not match the locked dtype and shape")
    row, col = PLAN["pixel_rc"]
    offset = 2 * ((row * width + col) * channels + PLAN["channel"])
    value = struct.unpack_from("<e", payload, offset)[0]
    if not 0 <= value < 65504:
        raise ValueError("invalid or saturated center sample")
    return value


def bind_frame(frame, witness, setup):
    fields = ("id", "block", "state", "attenuation_state", "sequence", "packet_reference", "native_time_hex")
    if any(frame[k] != witness[k] for k in fields) or witness.get("witness_sha256") != setup["witness_sha256"]:
        raise ValueError("frame and independent native witness disagree")
    state = setup["attenuation_state"] if frame["state"].startswith("fog_") else "clear"
    if frame["attenuation_state"] != state or not natural(frame["block"]):
        raise ValueError("frame does not bind to the locked attenuation state")
    if witness.get("committed_state_verified") is not True or witness.get("fresh_render_verified") is not True:
        raise ValueError("fresh render or effective state is unqualified")
    ref = frame["packet_reference"]
    if not isinstance(ref, list) or len(ref) != 2 or not all(map(natural, ref)) or not natural(frame["sequence"]):
        raise ValueError("missing native reference or witness sequence")
    value = float.fromhex(frame["native_time_hex"])
    if not 0 <= value < math.inf or value.hex() != frame["native_time_hex"]:
        raise ValueError("expected exact native time in canonical float hex form")
    return tuple(ref), value


def bundle(root, role, setup, setup_sha):
    payload = (root / "manifest.json").read_bytes()
    manifest = json.loads(payload)
    if any(manifest.get(k) != v for k, v in {"role": role, "setup_sha256": setup_sha, "origin": setup["origin"],
                    "session": setup["session"], "render_product": setup["render_product"]}.items()):
        raise ValueError("bundle role or native run binding is wrong")
    files = manifest["files"]
    frames, witnesses = (json.loads(checked(root, name, files[name])) for name in ("frames.json", "witness.json"))
    if not isinstance(frames, list) or not isinstance(witnesses, list):
        raise ValueError("frame and witness ledgers must be lists")
    expected = {(block, state) for block in range(PLAN["blocks_per_length"]) for state in PLAN["states"]}
    paired = {(frame["block"], frame["state"]): frame for frame in frames}
    witness_by_id = {row["id"]: row for row in witnesses}
    ids = {row["id"] for row in frames}
    image_paths = {f"frames/{frame['id']}.rgba16f" for frame in frames}
    if (set(paired) != expected or len(ids) != len(frames) or len(frames) != len(expected)
            or ids != set(witness_by_id) or len(witnesses) != len(witness_by_id)
            or set(files) != image_paths | {"frames.json", "witness.json"}
            or not all(isinstance(k, str) and k.isascii() and k.isalnum() for k in ids)):
        raise ValueError("complete, unique paired blocks and frame references are required")
    samples, refs, sequences = {}, set(), []
    for key, frame in sorted(paired.items(), key=lambda item: item[1]["sequence"]):
        ref, time = bind_frame(frame, witness_by_id[frame["id"]], setup)
        sequence = frame["sequence"]
        if ref in refs or sequences and (sequence <= sequences[-1][0] or time < sequences[-1][1]):
            raise ValueError("stale frame or nonmonotone independent witness")
        refs.add(ref)
        sequences.append((sequence, time))
        name = f"frames/{frame['id']}.rgba16f"
        samples[key] = pixel(checked(root, name, files[name]))
    return samples, refs, sequences, digest(payload)


def transmission(samples):
    ratios = []
    for block in range(PLAN["blocks_per_length"]):
        clear = samples[block, "clear_on"] - samples[block, "clear_off"]
        fog = samples[block, "fog_on"] - samples[block, "fog_off"]
        if clear < PLAN["minimum_clear_contrast"] or fog < 0:
            raise ValueError("source-subtracted clear or fog sample is unqualified")
        ratios.append(fog / clear)
    if max(ratios) - min(ratios) > PLAN["max_repeat_span_T"]:
        raise ValueError("native repeatability exceeds the prospective limit")
    return ratios


def predict(short_t, short_m, long_m):
    extinction = -math.log(short_t) / short_m
    value = transfer(1.0, [Layer(long_m, extinction, 0, 0, 0)], 0).transmission
    return extinction, value


def reference(setup_root, reference_root):
    setup, seal, geometry, systematic = load_setup(setup_root)
    samples, refs, sequence, manifest = bundle(reference_root, "reference", setup, seal)
    rates = transmission(samples)
    low, high = PLAN["reference_transmission_interval"]
    if any(not low <= t <= high for t in rates):
        raise ValueError("reference outside the prospective useful attenuation range")
    short, long = geometry["reference_m"], geometry["holdout_m"]
    beta, point = predict(fmean(rates), short, long)
    bounds = [predict(t, short, long)[1] for t in (min(rates) - systematic, max(rates) + systematic)]
    lock = {"setup_sha256": seal, "reference_manifest_sha256": manifest, "plan_sha256": digest(PLAN_PATH.read_bytes()),
            "adapter_sha256": digest(Path(__file__).read_bytes()),
            "m02_sha256": digest((M02 / "rgb_model.py").read_bytes()), "reference_T": rates,
            "effective_extinction_m_inv": beta, "predicted_holdout_T": point, "prediction_envelope_T": bounds}
    return lock, refs, sequence, setup, systematic


def judge(predicted, observed):
    lo, hi = observed[0] - predicted[1], observed[1] - predicted[0]
    limit = PLAN["tolerance_T"]
    verdict = ("PASS" if lo >= -limit and hi <= limit else
               "FAIL" if lo > limit or hi < -limit else "NOT YET TESTABLE")
    return verdict, [lo, hi]


def compare(setup_root, reference_root, holdout, lock_path):
    lock, reference_ids, seq, setup, systematic = reference(setup_root, reference_root)
    if json.loads(lock_path.read_text()) != lock:
        raise ValueError("prediction lock does not reproduce the reference-only fit")
    samples, test_ids, sequence, manifest = bundle(holdout, "holdout", setup, lock["setup_sha256"])
    if reference_ids & test_ids or seq[-1][0] >= sequence[0][0] or seq[-1][1] > sequence[0][1]:
        raise ValueError("holdout overlaps reference frames or precedes the reference witness")
    seen = transmission(samples)
    obs = [min(seen) - systematic, max(seen) + systematic]
    verdict, residual = judge(lock["prediction_envelope_T"], obs)
    return lock | {"holdout_manifest_sha256": manifest, "prediction_lock_sha256": digest(lock_path.read_bytes()),
                   "observed_holdout_T": seen, "observed_envelope_T": obs, "residual_envelope_T": residual,
                   "verdict": verdict}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("lock", "compare"))
    parser.add_argument("setup", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("lock", type=Path)
    parser.add_argument("--holdout", type=Path)
    args = parser.parse_args()
    if args.mode == "compare" and args.holdout is None:
        parser.error("compare requires a sealed holdout")
    try:
        if args.mode == "lock":
            record, *_ = reference(args.setup, args.reference)
            with args.lock.open("x") as out:
                json.dump(record, out, indent=2, sort_keys=True)
                out.write("\n")
            print(json.dumps({"status": "REFERENCE LOCKED", "file": str(args.lock)}))
            return 0
        result = compare(args.setup, args.reference, args.holdout, args.lock)
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as error:
        result = {"verdict": "NOT YET TESTABLE", "reason": str(error)}
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
    return {"PASS": 0, "FAIL": 1, "NOT YET TESTABLE": 2}[result["verdict"]]


if __name__ == "__main__":
    sys.exit(main())
