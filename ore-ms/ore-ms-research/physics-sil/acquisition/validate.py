"""Offline admission checks for T02 native RGB acquisition evidence."""

import argparse
import json
import math
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from compare import PLAN, PLAN_PATH, bundle, checked, digest, hashed, load_setup, natural, number, pixel


SCHEMA = "t02-static-radiometry-v1"
ORIGIN = "native_isaac_rtx"
PRODUCTS = {"color": ("HdrColor", "rgba16f"), "depth": ("distance_to_image_plane", "f32le"),
            "instances": ("instance_id_segmentation", "u32le")}
IDENTITIES = {"stage_sha256": "stage.usda", "runtime_sha256": "runtime-identity.json",
              "acquisition_sha256": "acquisition-source.json", "witness_sha256": "witness-source.json"}
CONTROLS = {"clear_off": (0., False), "clear_low": (.5, False), "clear_high": (1., False),
            "fog_off": (0., False), "fog_low": (.5, False), "fog_high": (1., False),
            "fog_blocked_high": (1., True), "clear_high_repeat": (1., False)}
BOUNDS = ("linearity", "source_leakage", "drift", "geometry_and_format")


def manifest(root, role):
    raw = (root / "manifest.json").read_bytes()
    record = json.loads(raw)
    if record.get("schema") != SCHEMA or record.get("origin") != ORIGIN or record.get("role") != role:
        raise ValueError("bundle is outside the native T02 acquisition contract")
    if record.get("t01_plan_sha256") != digest(PLAN_PATH.read_bytes()):
        raise ValueError("frozen T01 plan mismatch")
    if not all(isinstance(record.get(key), str) and record[key] for key in ("session", "render_product")):
        raise ValueError("missing native session or render product")
    if (not all(hashed(record.get(key)) for key in IDENTITIES)
            or record["acquisition_sha256"] == record["witness_sha256"]):
        raise ValueError("capture and independent witness identities are required")
    files = record["files"]
    if not all(hashed(value) for value in files.values()):
        raise ValueError("invalid evidence file digest")
    for key, name in IDENTITIES.items():
        if files.get(name) != record[key]:
            raise ValueError(f"unbound provenance file: {name}")
        checked(root, name, files[name])
    return record, digest(raw)


def load(root, files, name):
    return json.loads(checked(root, name, files[name]))


def profile(record):
    expected = {"source": "native_rtx", "format": PLAN["format"], "shape_hwc": PLAN["shape_hwc"],
                "signal_unit": PLAN["signal_unit"], "stage_meters_per_unit": 1,
                "camera_kind": "pinhole", "exposure_mode": "fixed", "color_transform": "scene-linear-identity",
                "tone_mapping": False, "display_transfer": False, "auto_exposure": False,
                "denoise": False, "temporal_filter": False, "native_render_scale": 1,
                "timeline": "paused", "control_recipe": "engineering", "science_recipe": "science"}
    if any(k not in record or type(record[k]) is not type(value) or record[k] != value for k, value in expected.items()):
        raise ValueError("unqualified color transform, renderer processing or camera mode")
    for k in ("exposure_scale", "gain", "qualified_linear_ceiling"):
        if number(record[k]) <= 0:
            raise ValueError("invalid exposure, gain or calibrated ceiling")
    ray = record["principal_point_rc"]
    if (not isinstance(ray, list) or len(ray) != 2 or any(number(x) != v for x, v in zip(ray, PLAN["pixel_rc"]))
            or not isinstance(record.get("camera_prim"), str) or not record["camera_prim"].startswith("/")):
        raise ValueError("principal point and camera do not define the locked center ray")
    if not all(number(record[k]) == 30 for k in ("fx_px", "fy_px")):
        raise ValueError("focal length differs from the 30-pixel fixture")
    paths = (record["emitter_prim"], record["shutter_prim"])
    if len(set(paths)) != 2 or not all(isinstance(p, str) and p.startswith("/") for p in paths):
        raise ValueError("emitter and shutter must be distinct, fixed prim paths")
    presets = record["presets"]
    if set(presets) != {"clear", "engineering", "science"} or presets["clear"] != {"enabled": False}:
        raise ValueError("invalid native clear and attenuation preset roster")
    for label, distance in (("engineering", 8), ("science", 12.5)):
        expected_medium = {"enabled": True, "measurement_distance_m": distance,
                           "transmittance_rgb": [.5, .5, .5], "density_multiplier": 1}
        if presets[label] != expected_medium or presets[label].get("enabled") is not True:
            raise ValueError("engineering and science presets must use the distinct locked native readbacks")
    return record


def native_ref(value):
    if not isinstance(value, list) or len(value) != 2 or not all(map(natural, value)):
        raise ValueError("invalid native writer reference")
    return tuple(value)


def expected_state(role, state):
    level, blocked = CONTROLS[state] if role == "preflight" else (float(state.endswith("_on")), False)
    medium = "clear" if state.startswith("clear_") else "engineering" if role == "preflight" else "science"
    return medium, level, blocked


def bind_frame(frame, witness, record, rig):
    files = record["files"]
    for key in ("id", "distance_m", "block", "state"):
        if frame[key] != witness[key]:
            raise ValueError("missing or mismatched independent state witness")
    if (witness.get("witness_sha256") != record["witness_sha256"]
            or witness.get("profile_sha256") != files["profile.json"]):
        raise ValueError("state witness or readback has wrong provenance")
    medium, source, blocked = expected_state(record["role"], frame["state"])
    state = witness["effective"]
    required = {"recipe": medium, "source_level": source, "shutter_closed": blocked,
                "camera_prim": rig["camera_prim"], "exposure_scale": rig["exposure_scale"], "gain": rig["gain"],
                "single_scattering_albedo": [0, 0, 0], "density_noise": False, "density_animation": False,
                "medium_readback": rig["presets"][medium]}
    if any(k not in state or type(state[k]) is not type(value) or state[k] != value for k, value in required.items()):
        raise ValueError("effective renderer state differs from the declared acquisition slot")
    times = [witness[k] for k in ("native_before_hex", "resolved_native_time_hex", "native_after_hex")]
    if not all(isinstance(value, str) for value in times) or any(value != times[0] for value in times):
        raise ValueError("native time changed during the static frame bracket")
    seconds = float.fromhex(times[0])
    if not 0 <= seconds < math.inf or seconds.hex() != times[0]:
        raise ValueError("noncanonical native time witness")
    before, after = (witness[k] for k in ("physics_steps_before", "physics_steps_after"))
    events = tuple(witness[k] for k in ("commit_ordinal", "reset_ordinal", "completed_ordinal"))
    if not natural(before) or not natural(after) or before != after or not all(map(natural, events)) or not events[0] < events[1] < events[2]:
        raise ValueError("invalid static commit, reset, render ordering or changed physics counter")
    if witness.get("native_resolution_verified") is not True or witness.get("accumulation_reset_verified") is not True:
        raise ValueError("native writer resolution or accumulation reset was not witnessed")
    ref = native_ref(witness["packet_reference"])
    if ref == native_ref(witness["precommit_watermark"]):
        raise ValueError("stale native writer reference")
    if set(frame["packets"]) != set(PRODUCTS):
        raise ValueError("color, depth and instance evidence are all required")
    for label, info in frame["packets"].items():
        if (info["annotator"] != PRODUCTS[label][0] or info["render_product"] != record["render_product"]
                or native_ref(info["packet_reference"]) != ref or info["resolved_native_time_hex"] != times[0]):
            raise ValueError("native color/depth/instance frames are not exactly associated")
    return ref, times[0], before, events, blocked


def payloads(root, frame, witness, files, rig, blocked):
    raw = {kind: checked(root, name, files[name]) for kind, (_, suffix) in PRODUCTS.items()
           for name in [f"frames/{frame['id']}.{suffix}"]}
    height, width = PLAN["shape_hwc"][:2]
    row, col = PLAN["pixel_rc"]
    offset = 4 * (row * width + col)
    if len(raw["depth"]) != 4 * height * width or len(raw["instances"]) != 4 * height * width:
        raise ValueError("invalid native depth or instance buffer size")
    depth = struct.unpack_from("<f", raw["depth"], offset)[0]
    instance = struct.unpack_from("<I", raw["instances"], offset)[0]
    distance = number(witness["survey_m"])
    tol = PLAN["survey_tolerance_m"]
    prim = rig["shutter_prim"] if blocked else rig["emitter_prim"]
    if (abs(distance - frame["distance_m"]) > tol or not math.isfinite(depth) or abs(depth - distance) > tol
            or instance == 0 or witness["id_to_prim"].get(str(instance)) != prim):
        raise ValueError("invalid geometry, survey or center-pixel instance identity")
    signal = pixel(raw["color"])
    if signal >= rig["qualified_linear_ceiling"]:
        raise ValueError("center sample exceeds the independently qualified linear range")
    return signal, digest(raw["color"])


def acquisition_order(role):
    short, long = PLAN["reference_m"], PLAN["holdout_m"]
    if role == "preflight":
        return [(d, 0, state) for d in (short, long) for state in CONTROLS]
    clear, fog = PLAN["states"][:2], PLAN["states"][2:]
    return [(PLAN[f"{role}_m"], block, state) for block in range(PLAN["blocks_per_length"])
            for state in (fog + clear if block % 2 else clear + fog)]


def read(root, role):
    record, seal = manifest(root, role)
    files = record["files"]
    rig = profile(load(root, files, "profile.json"))
    frames, witnesses = (load(root, files, name) for name in ("frames.json", "witness.json"))
    witness_by_id = {row["id"]: row for row in witnesses}
    ids = {frame["id"] for frame in frames}
    keys = {(frame["distance_m"], frame["block"], frame["state"]) for frame in frames}
    fixed = {*IDENTITIES.values(), "profile.json", "frames.json", "witness.json"}
    expected = fixed | {f"frames/{key}.{suffix}" for key in ids for _, suffix in PRODUCTS.values()}
    order_expected = acquisition_order(role)
    if (set(files) != expected or keys != set(order_expected) or len(frames) != len(keys) or len(ids) != len(frames)
            or ids != set(witness_by_id) or len(witnesses) != len(ids)
            or not all(isinstance(key, str) and key.isascii() and key.isalnum() for key in ids)
            or not all(natural(frame["block"]) and type(frame["distance_m"]) in (float, int) for frame in frames)):
        raise ValueError("incomplete, ambiguous or unexpected T02 frame roster")
    samples, linked, refs = {}, {}, set()
    epoch = steps = last = None
    in_order = sorted(frames, key=lambda row: witness_by_id[row["id"]]["commit_ordinal"])
    if [(row["distance_m"], row["block"], row["state"]) for row in in_order] != order_expected:
        raise ValueError("native commits differ from the locked acquisition order")
    for frame in in_order:
        key = frame["id"]
        witness = witness_by_id[key]
        ref, time, counter, order, blocked = bind_frame(frame, witness, record, rig)
        if ref in refs or last is not None and (order[0] <= last or time != epoch or counter != steps):
            raise ValueError("native reference reused, static epoch changed or brackets overlap")
        epoch, steps, last = time, counter, order[2]
        refs.add(ref)
        signal, rgb_sha = payloads(root, frame, witness, files, rig, blocked)
        samples[frame["distance_m"], frame["block"], frame["state"]] = signal
        linked[key] = {"packet_reference": list(ref), "native_time_hex": time, "sequence": last, "rgb_sha256": rgb_sha,
                       "block": frame["block"], "state": frame["state"], "survey_m": witness["survey_m"],
                       "commit_ordinal": order[0]}
    return record, seal, samples, linked, refs, epoch, steps, last


def format_floor(clear_on, clear_off, fog_on, fog_off):
    def half_ulp(value):
        exponent = max(-24, math.frexp(value)[1] - 11) if value else -24
        return math.ldexp(.5, exponent)

    clear = clear_on - clear_off
    u_clear = half_ulp(clear_on) + half_ulp(clear_off)
    u_fog = half_ulp(fog_on) + half_ulp(fog_off)
    if clear <= u_clear:
        raise ValueError("half-float resolution cannot support clear subtraction")
    return (u_fog + abs((fog_on - fog_off) / clear) * u_clear) / (clear - u_clear)


def attenuation_controls(samples):
    """Measure engineering attenuation from the observed color signal alone."""
    stats = {}
    for distance in (PLAN["reference_m"], PLAN["holdout_m"]):
        values = {state: samples[distance, 0, state] for state in CONTROLS}
        clear = values["clear_high"] - values["clear_off"]
        fog = values["fog_high"] - values["fog_off"]
        c_lo, f_lo = (values[f"{medium}_low"] - values[f"{medium}_off"] for medium in ("clear", "fog"))
        repeat = values["clear_high_repeat"] - values["clear_off"]
        if min(clear, repeat) < PLAN["minimum_clear_contrast"] or c_lo <= 0 or f_lo < 0:
            raise ValueError("independent dark-subtracted reference has insufficient signal")
        ratio = fog / clear
        if not 0.10 <= ratio <= 0.95:
            raise ValueError("raw engineering absorption is unobserved or outside the checkable range")
        # Sum the two source-doubling residuals, normalized by clear contrast.
        linearity = (abs(2 * c_lo - clear) + abs(2 * f_lo - fog)) / clear
        leakage = abs(values["fog_blocked_high"] - values["fog_off"]) / clear
        drift = abs(repeat - clear) / min(clear, repeat)
        stats[str(distance)] = {"engineering_T": ratio, "clear_contrast": clear,
            "linearity": linearity, "source_leakage": leakage, "drift": drift,
            "geometry_and_format": format_floor(*(values[state] for state in ("clear_high", "clear_off", "fog_high", "fog_off")))}
    floors = {name: max(item[name] for item in stats.values()) for name in BOUNDS}
    if math.fsum(floors.values()) >= PLAN["max_systematic_bound_T"]:
        raise ValueError("engineering radiometry floors exhaust the frozen uncertainty budget")
    return stats, floors


def preflight(root):
    record, seal, samples, _, refs, time, steps, last = read(root, "preflight")
    stats, floors = attenuation_controls(samples)
    return {"status": "ENGINEERING EVIDENCE ADMITTED", "manifest_sha256": seal, "observations": stats,
            "bound_floors_T": floors, "native_time_hex": time, "physics_steps": steps,
            "last_completed_ordinal": last, "references": sorted(refs)}


def admit(role, engineering, native, setup_root, t01):
    pre_record, pre_seal, control, _, pre_refs, time, steps, prior_event = read(engineering, "preflight")
    record, seal, science, linked, refs, scene_time, scene_steps, _ = read(native, role)
    stats, floors = attenuation_controls(control)
    setup, setup_seal, geometry, _ = load_setup(setup_root)
    if (any(record[k] != pre_record[k] for k in (*IDENTITIES, "session", "render_product"))
            or record["files"]["profile.json"] != pre_record["files"]["profile.json"]
            or any(record[k] != setup[k] for k in (*IDENTITIES, "session", "render_product"))
            or setup["attenuation_state"] != "science"):
        raise ValueError("engineering and science capture do not share the locked native pipeline")
    if refs & pre_refs or time != scene_time or steps != scene_steps or min(r["commit_ordinal"] for r in linked.values()) <= prior_event:
        raise ValueError("science captures overlap preflight or leave its paused native epoch")
    if any(row["survey_m"] != geometry[f"{role}_m"] for row in linked.values()):
        raise ValueError("T01 path length differs from the T02 independent geometry witness")
    radiometry = load(setup_root, setup["receipts"], "radiometry-witness.json")
    if radiometry.get("t02_preflight_manifest_sha256") != pre_seal:
        raise ValueError("T01 uncertainty witness is not bound to the admitted engineering evidence")
    d = PLAN[f"{role}_m"]
    contrast = [science[d, block, "clear_on"] - science[d, block, "clear_off"]
                for block in range(PLAN["blocks_per_length"])]
    if min(contrast) < PLAN["minimum_clear_contrast"]:
        raise ValueError("science bundle lacks its dark-subtracted clear reference")
    floors["drift"] = max(floors["drift"], (max(contrast) - min(contrast)) / min(contrast))
    format_bounds = [format_floor(*(science[d, block, state] for state in ("clear_on", "clear_off", "fog_on", "fog_off")))
                     for block in range(PLAN["blocks_per_length"])]
    floors["geometry_and_format"] = max(floors["geometry_and_format"], *format_bounds)
    if any(radiometry["transmission_bounds"][k] < v for k, v in floors.items()):
        raise ValueError("T01 systematic bound understates measured engineering controls")
    _, _, _, t01_seal = bundle(t01, role, setup, setup_seal)
    t01_record = json.loads((t01 / "manifest.json").read_text())
    old_files = t01_record["files"]
    frames = load(t01, old_files, "frames.json")
    if set(linked) != {row["id"] for row in frames}:
        raise ValueError("T01 export has a different frame roster")
    for row in frames:
        item = linked[row["id"]]
        keys = ("packet_reference", "native_time_hex", "sequence", "block", "state")
        if any(row[k] != item[k] for k in keys) or old_files[f"frames/{row['id']}.rgba16f"] != item["rgb_sha256"]:
            raise ValueError("T01 export is not the witnessed native radiometry")
    return {"status": "ACQUISITION EVIDENCE ADMITTED", "role": role, "t02_manifest_sha256": seal,
            "t01_manifest_sha256": t01_seal, "engineering_manifest_sha256": pre_seal, "engineering_observations": stats}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("role", choices=("preflight", "reference", "holdout"))
    cli.add_argument("engineering", type=Path)
    cli.add_argument("--native", type=Path)
    cli.add_argument("--setup", type=Path)
    cli.add_argument("--t01", type=Path)
    args = cli.parse_args()
    if args.role != "preflight" and not all((args.native, args.setup, args.t01)):
        cli.error("science admission requires --native, --setup and --t01")
    try:
        result = preflight(args.engineering) if args.role == "preflight" else admit(
            args.role, args.engineering, args.native, args.setup, args.t01)
    except (ValueError, OSError, KeyError, TypeError, OverflowError) as error:
        print(json.dumps({"status": "BLOCKED", "reason": str(error)}, sort_keys=True))
        return 2
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
