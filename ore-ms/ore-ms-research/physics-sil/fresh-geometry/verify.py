"""Offline admission and full-frame scoring for one native geometry acquisition."""

import argparse
from fractions import Fraction
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
FIXTURE = RESEARCH / "static-isaac-receipt" / "fixture.json"
M04 = RESEARCH / "m04"
SLOTS = (("near-before", 5), ("science", 15), ("near-after", 5))
WIDTH, HEIGHT = 33, 25
TARGET = "/World/ReceiptTarget"
K = [[20, 0, 16.5], [0, 20, 12.5], [0, 0, 1]]
POSE = [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 1, 1]]
STAGE_SHA256 = "6d39e9e9ebe418d84c57ff1d5faa4b009e087362e491255de78da21d19bb4670"
FIXTURE_SHA256 = "156257ded54d3cef83626eb3178ec9fb032843ffc0cb24f4a708e95a5e16506e"
M04_SHA256 = "3f6409437d1e51ece1aa7882a3c704b6a64a47ac5d3d37a333b1b1673e33e9fc"
RANGE_LIMIT_M = .001


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def write(path, value):
    path.write_text(json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + "\n")


def reference(value):
    require(isinstance(value, list) and len(value) == 2
            and all(type(x) is int for x in value)
            and value[0] >= 0 and value[1] > 0, "invalid native reference")
    return Fraction(*value)


def check_survey(survey, distance):
    require(survey["meters_per_unit"] == 1 and survey["up_axis"] == "Z"
            and survey["renderable_prims"] == [TARGET] and survey["intrinsics_native"] == K
            and survey["camera"] == "/World/ReceiptCamera"
            and survey["camera_product"] == survey["camera"]
            and survey["projection"] == "perspective" and survey["clipping_m"] == [.1, 16],
            "wrong stage or camera calibration")
    require(survey["vertices_m"] == [[-2, distance, -1], [2, distance, -1],
                                     [2, distance, 3], [-2, distance, 3]],
            "wrong surveyed target")
    pose = survey["camera_local_to_world_usd"]
    require(len(pose) == 4 and all(len(row) == 4 for row in pose) and
            all(math.isfinite(a) and abs(a-b) <= 64*math.ulp(10.)
                for row, expected in zip(pose, POSE) for a,b in zip(row, expected)), "wrong camera pose")


def decode(folder, labels, hashes):
    depth = (folder / "depth.f32le").read_bytes()
    ids = (folder / "instances.u32le").read_bytes()
    require(len(depth) == len(ids) == WIDTH * HEIGHT * 4, "incorrect native buffer size")
    require(sha256(depth).hexdigest() == hashes["depth.f32le"] and
            sha256(ids).hexdigest() == hashes["instances.u32le"], "native buffer digest mismatch")
    instances = struct.unpack(f"<{WIDTH*HEIGHT}I", ids)
    depth_values = struct.unpack(f"<{WIDTH*HEIGHT}f", depth)
    names = [labels.get(str(i), "BACKGROUND" if i == 0 and z in (0, math.inf) else None)
             for i, z in zip(instances, depth_values, strict=True)]
    return depth_values, names


def admit(folder, distance, previous, product_handle, previous_end):
    frame = load(folder / "frame.json")
    before, after = (load(folder / f"survey-{when}.json") for when in ("before", "after"))
    for survey in (before, after):
        check_survey(survey, distance)
    require(before == after, "geometry changed during frame capture")
    ref = frame["depth_reference"]
    current = reference(ref)
    require(current > previous and ref == frame["instance_reference"] == frame["dispatcher_reference"],
            "stale or conflicting native frame references")
    begin, end = frame["step_begin_ns"], frame["step_end_ns"]
    require(all(type(t) is int for t in (begin, end, *frame["writer_arrival_ns"]))
            and previous_end <= begin < end and len(frame["writer_arrival_ns"]) == 2
            and all(begin <= t <= end for t in frame["writer_arrival_ns"]),
            "writer outside completed step")
    events = frame["new_frame_events"]
    matching = [event for event in events if event["numerator"] == ref[0]]
    require(len(matching) == 1, "missing or ambiguous completed native frame")
    event = matching[0]
    require(type(event["ns"]) is int and begin <= event["ns"] <= end and
            event["status"] == 0 and event["progression"] == 1 and
            type(event["product_handle"]) is int and event["product_handle"] > 0 and
            (product_handle is None or event["product_handle"] == product_handle),
            "wrong native completion event or render product")
    require(isinstance(frame["timeline_s"], (float, int)) and math.isfinite(frame["timeline_s"])
            and frame["timeline_s"] >= 0 and frame["render_product"] == before["render_product"],
            "missing time or product provenance")
    depth, names = decode(folder, frame["id_to_labels"], frame["buffer_sha256"])
    center, guard = 12 * WIDTH + 16, 12 * WIDTH + 21
    # Distinguish the committed states with margins far wider than the science tolerance.
    background = ("BACKGROUND", "UNLABELLED")
    require(names[center] == TARGET and abs(depth[center] - distance) < 1.0 and
            ((names[guard] == TARGET and abs(depth[guard] - 5) < 1.0) if distance == 5
             else names[guard] in background and depth[guard] in (0, math.inf)), "rendered geometry witness disagrees with surveyed state")
    return current, event["product_handle"], end, depth, names


def score(depth, names):
    require(digest(M04 / "geometry.py") == M04_SHA256, "frozen M04 source changed")
    sys.path.insert(0, str(M04))
    from geometry import Camera, Rectangle, hits

    camera = Camera(WIDTH, HEIGHT, 20, 20, 16, 12,
                    (0, 0, 0), ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
    target = Rectangle(TARGET, (0, 0, 15), (2, 2), "opaque", target=True)
    residuals, mask_errors, unexpected, bad_depth = [], [], [], []
    expected_hits = 0
    for index, (z, label) in enumerate(zip(depth, names, strict=True)):
        v, u = divmod(index, WIDTH)
        _, first, model_range = hits(camera, camera.ray(u, v), [(target, target.center)])
        fx, fy = (u-16)/20, (v-12)/20
        inside = 15*abs(u-16) < 40 and 15*abs(v-12) < 40
        norm = math.sqrt(1 + fx*fx + fy*fy)
        require((first is not None) == inside and
                (not inside or math.isclose(model_range, 15*norm, rel_tol=0, abs_tol=1e-10)),
                "independent reference disagrees with frozen M04")
        if (label == TARGET) != inside:
            mask_errors.append([u, v])
        if label not in (TARGET, "BACKGROUND", "UNLABELLED"):
            unexpected.append([u, v])
        if inside:
            expected_hits += 1
            if label != TARGET or not math.isfinite(z) or not 0 < z <= 16:
                bad_depth.append([u, v])
            else:
                observed_range = z * norm
                bits = struct.unpack("<I", struct.pack("<f", z))[0]
                ulp = struct.unpack("<f", struct.pack("<I", bits+1))[0] - z
                residuals.append(dict(pixel=[u, v], abs_error_m=abs(observed_range-model_range),
                                      binary32_ulp_m=ulp*norm))
    require(expected_hits == 25 and len(depth) == WIDTH * HEIGHT, "wrong reference population")
    maximum = max((item["abs_error_m"] for item in residuals), default=None)
    passed = not (mask_errors or unexpected or bad_depth) and maximum <= RANGE_LIMIT_M
    return dict(verdict="PASS" if passed else "FAIL", total_pixels=len(depth), expected_hits=expected_hits,
                valid_target_depths=len(residuals), max_slant_error_m=maximum, limit_m=RANGE_LIMIT_M,
                mask_disagreements=mask_errors, unexpected_pixels=unexpected, invalid_depth_pixels=bad_depth,
                residuals=residuals)


def verify(root, *, allow_test=False):
    run = load(root / "run.json")
    require(run["source"] == ("offline-test" if allow_test else "isaac-native")
            and run["approval"] and run["run_id"] and run["stage_sha256"] == STAGE_SHA256
            and digest(root / "stage.usda") == STAGE_SHA256
            and digest(FIXTURE) == FIXTURE_SHA256, "capture source, authorization or stage is unverified")
    warmups = load(root / "warmup.json")
    require(len(warmups) == 2 and
            all(type(row[key]) is int for row in warmups for key in ("begin_ns", "end_ns")) and
            warmups[0]["begin_ns"] < warmups[0]["end_ns"] <= warmups[1]["begin_ns"] < warmups[1]["end_ns"],
            "missing or unordered startup brackets")
    refs = [reference(row[key]) for row in warmups for key in ("depth_reference", "instance_reference")
            if row[key] is not None]
    previous, handle, previous_end = reference(run["warmup_watermark"]), None, warmups[-1]["end_ns"]
    require(refs and previous == max(refs), "startup watermark disagrees with native records")
    for name, distance in SLOTS:
        previous, handle, previous_end, depth, names = admit(root / name, distance, previous, handle,
                                                             previous_end)
        if name == "science":
            result = score(depth, names)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.capture), indent=2, sort_keys=True))
