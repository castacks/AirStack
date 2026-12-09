"""Verify frozen USD truth against the sealed native writer evidence."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

SENSORS = {"rgb": ("uint8", (25, 33, 4)),
           "distance_to_image_plane": ("float32", (25, 33)),
           "instance_id_segmentation": ("uint32", (25, 33))}
CONDITIONS = ("present", "absent")
DEPTH_TOLERANCE_M = 0.001


def require(value, detail):
    if not value:
        raise ValueError(detail)


def read(path):
    return json.loads(path.read_bytes())


def verify_receipt(scene, step, packet, previous):
    product = scene["product"]
    key = "rp_" + product.rsplit("/", 1)[-1]
    writer = packet["writer"]
    ref = writer["reference"]
    require(writer["node"].startswith("/") and writer["render_products"] == [product],
            "writer product mismatch")
    require(writer["packet_product_keys"] == [key] and list(packet["metadata"]) == [key],
            "writer metadata mismatch")
    meta = packet["metadata"][key]
    require(meta["camera"] == scene["camera"] and list(map(int, meta["resolution"])) == scene["resolution"],
            "camera or raster mismatch")
    require(packet["dispatcher"] == {"products": [product], "reference": ref},
            "dispatcher mismatch")
    require(isinstance(ref, list) and len(ref) == 2 and ref[0] > previous and ref[1] > 0,
            "non-increasing native reference")
    require(set(packet["sensors"]) == set(SENSORS), "missing or unexpected native sensor")
    require(all(item["reference"] == ref for item in packet["sensors"].values()),
            "sensor reference disagreement")
    matches = [event for event in step["events"] if event["render_product"] == product
               and event["numerator"] == ref[0] and event["status"] == 0
               and event["progression"] == 1 and event["product_handle"] > 0]
    require(len(matches) == 1, "missing or duplicate matched native render completion")
    event = matches[0]
    require(step["begin_ns"] <= event["ns"] <= packet["arrival_ns"] <= step["end_ns"],
            "completion or writer arrival outside bracket")
    return ref, event["product_handle"]


def load_sensor(folder, item, name):
    path = folder / item["path"]
    require(path.parent == folder and path.is_file(), "unexpected sensor file")
    saved = path.read_bytes()
    require(sha256(saved).hexdigest() == item["sha256"], "sensor digest")
    array = np.load(path, allow_pickle=False)
    dtype, shape = SENSORS[name]
    require(array.dtype.name == item["dtype"] == dtype and array.shape == shape == tuple(item["shape"]),
            "native array schema")
    return array


def verify_condition(root, case, truth):
    folder = root / case
    scene = read(folder / "scene.json")
    steps = read(folder / "steps.json")
    require(scene["condition"] == case and scene["root_layer"] == truth["root_layer"]
            and scene["layers"] == truth["layers"] and scene["camera"] == truth["camera"]["prim"]
            and scene["resolution"] == truth["camera"]["resolution"], "scene/camera digest mismatch")
    require(len(steps) == 5 and [step["index"] for step in steps] == list(range(5)), "step roster")
    reference_paths = np.asarray(truth["first_hit_paths"])
    expected_depth = np.asarray(truth["axial_depth_m"])
    target_path = truth["target_path"]
    expected_mask = reference_paths == target_path
    expected_pixels = sorted((x, y) for y, x in np.argwhere(expected_mask))
    require(expected_pixels == sorted(map(tuple, truth["target_pixels_xy"])), "truth support inconsistency")
    previous = -1
    handles, references, frames = set(), [], []
    errors = []
    digests = {name: set() for name in SENSORS}
    for step in steps:
        require(not step["errors"] and len(step["packets"]) == 1, "writer completeness")
        packet, = step["packets"]
        ref, handle = verify_receipt(scene, step, packet, previous)
        previous = ref[0]
        handles.add(handle)
        references.append(ref)
        arrays = {name: load_sensor(folder, item, name) for name, item in packet["sensors"].items()}
        for name in arrays:
            digests[name].add(packet["sensors"][name]["sha256"])
        ids = arrays["instance_id_segmentation"]
        labels = packet["sensors"]["instance_id_segmentation"]["labels"]
        require(isinstance(labels, dict) and set(labels.values()) == set(np.unique(reference_paths)),
                "unexpected renderer object identities")
        observed_paths = np.full(ids.shape, "", dtype=reference_paths.dtype)
        for identifier, path in labels.items():
            observed_paths[ids == int(identifier)] = path
        require(np.array_equal(observed_paths, reference_paths), "per-pixel geometry/instance mismatch")
        depth = arrays["distance_to_image_plane"]
        require(np.isfinite(depth).all(), "missing or non-finite depth")
        error = float(np.max(np.abs(depth - expected_depth)))
        require(error <= DEPTH_TOLERANCE_M, "axial depth mismatch")
        errors.append(error)
        rgb = arrays["rgb"]
        cx, cy = (int(truth["camera"][key]) for key in ("cx", "cy"))
        frames.append(rgb[cy, cx, :3].tolist())
    require(len(handles) == 1 and len(digests["distance_to_image_plane"]) == 1
            and len(digests["instance_id_segmentation"]) == 1, "static geometry replay differs")
    require(len(set(map(tuple, frames))) == 1, "center RGB is unstable")
    return {
        "condition": case, "target_present": truth["target_present"],
        "target_pixels": len(expected_pixels), "target_centroid_xy": truth["target_centroid_xy"],
        "target_center_world_m": truth["target_center_world_m"],
        "reference_times": references, "frames_verified": len(steps),
        "native_product_handle": next(iter(handles)),
        "depth_max_error_m": max(errors), "distinct_array_hash_counts": {name: len(values) for name, values in digests.items()},
        "center_rgb": frames[0], "instance_geometry_agreement_per_frame": int(reference_paths.size),
        "isaac_version": scene["isaac_version"], "usd_version": scene["usd_version"],
    }


def refusals(root):
    scene = {case: read(root / case / "scene.json") for case in CONDITIONS}
    steps = read(root / "present/steps.json")
    other_scene = scene["absent"]
    first, second = steps[:2]
    packet, = first["packets"]
    controls = {}
    for name, scene_arg, step_arg, previous in (
        ("cross_scene_product", other_scene, first, -1),
        ("stale_packet", scene["present"], second, packet["writer"]["reference"][0]),
        ("wrong_render_bracket", scene["present"], second, -1),
    ):
        try:
            verify_receipt(scene_arg, step_arg, packet, previous)
        except ValueError as error:
            controls[name] = str(error)
        else:
            raise ValueError(f"bad receipt accepted: {name}")
    return controls


def main(root, refusal):
    truth = json.load(sys.stdin)
    yes, no = (truth[key] for key in CONDITIONS)
    require(yes["camera"] == no["camera"] and yes["target_present"] and no["explicit_absence"]
            and not no["target_present"] and no["target_path"] not in no["geometry"], "truth conditions")
    require({key: value for key, value in yes["geometry"].items() if key != yes["target_path"]}
            == no["geometry"], "non-target geometry changed")
    result = {case: verify_condition(root, case, truth[case]) for case in CONDITIONS}
    require(result["present"]["center_rgb"] != result["absent"]["center_rgb"], "no RGB condition signal")
    require(result["present"]["native_product_handle"] != result["absent"]["native_product_handle"],
            "products share a native handle")
    require(refusal["status"] == "REFUSED" and not refusal["a01_executed"] and not refusal["t54_executed"]
            and {"lwir_unqualified", "rgb_lwir_registration_unqualified"} <= set(refusal["reasons"]),
            "M10 admission should refuse")
    require(set(refusal["native_outputs"]) == set(CONDITIONS), "admission condition roster")
    for name, channels in refusal["native_outputs"].items():
        require(name in CONDITIONS and set(channels) == set(SENSORS), "admission sensor roster")
    print(json.dumps({"result": "SCENE VALIDATION PASS — SENSOR GAP", "conditions": result,
                      "provenance_negative_controls": refusals(root), "m10": refusal},
                     indent=2, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("refusal", type=Path)
    args = parser.parse_args()
    main(args.capture, read(args.refusal))
