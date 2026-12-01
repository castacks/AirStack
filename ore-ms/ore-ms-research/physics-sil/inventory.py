"""Read authentic retained simulator evidence without converting it into radiometry."""

import argparse
import hashlib
import json
from pathlib import Path
import struct

HERE = Path(__file__).resolve().parent
NOMINAL = HERE.parent / "isaac-readiness/nominal-perception/evidence/stationary-2026-11-26.json"
PINNED = {
    NOMINAL.name: "a6c15b1ef4c274487e61f2a6c4eb049ac8d6de4ee37a514bc4f3f04c662f0d93",
    "writer-review.json": "dc0f48a15ecb18f8eed28b56408206fb8e533f79491c378ce8f195a8f8e008d3",
    "cadence-failure-recheck.json": "b835554d7411e829296eeb215a434cbac2777408984dc34a301f35b98e77ccc4",
}


def pinned(path, sha):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f"retained evidence hash mismatch: {path.name}")
    return data


def inventory(r4):
    nominal = json.loads(pinned(NOMINAL, PINNED[NOMINAL.name]))
    writer = json.loads(pinned(r4 / "writer-review.json", PINNED["writer-review.json"]))
    cadence = json.loads(pinned(r4 / "cadence-failure-recheck.json", PINNED["cadence-failure-recheck.json"]))
    native = writer["packets"]["packets"]
    depth, instance = native["depth"], native["instances"]
    if (writer["result"] != "PASS" or depth["reference"] != instance["reference"]
            or depth["resolved_native_time_s"] != instance["resolved_native_time_s"]
            or depth["resolved_native_time_s"] != writer["witnessed_native_time_s"]
            or depth["shape"] != [25, 33] or instance["shape"] != [25, 33]
            or depth["dtype"] != "<f4" or instance["dtype"] != "<u4"):
        raise ValueError("retained writer identity does not match the scoped receipt")
    first, second = (row["observed_stamp_ns"] for row in cadence["endpoints"])
    if second - first != cadence["observed_interval_ns"]:
        raise ValueError("retained cadence interval is inconsistent")
    center = 4 * (12 * 33 + 16)
    samples = {}
    for name, fmt, key in (("writer-depth.raw", "<f", "center_depth_m"),
                           ("writer-instances.raw", "<I", "center_instance_id")):
        raw = pinned(r4 / "writer" / name, writer["acquisition_sha256"][name])
        if len(raw) != 25 * 33 * 4:
            raise ValueError("incorrect retained writer payload size")
        samples[key] = struct.unpack_from(fmt, raw, center)[0]
    return {"verdict": "NOT YET TESTABLE", "qualified_physics_bundles": 0,
            "nominal_rgb_counts": {side: nominal["streams"][side]["messages"] for side in ("left_rgb", "right_rgb")},
            "native_geometry": samples | {"writer_reference": depth["reference"],
                "witnessed_native_time_s": writer["witnessed_native_time_s"], "ros_stamp_ns": writer["ros_stamp_ns"],
                "observed_modalities": ["distance_to_image_plane", "instance_id"]},
            "retained_r4_cadence": {"delta_ns": second - first, "required_ns": cadence["required_interval_ns"],
                                    "verdict": "FAIL"},
            "missing": "independently witnessed linear native clear/fog source-on/off frames at 5 m and 10 m",
            "pinned_inputs": PINNED | {k: writer["acquisition_sha256"][k] for k in ("writer-depth.raw", "writer-instances.raw")}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("r4", type=Path, help="sealed R4 writer and cadence evidence directory")
    print(json.dumps(inventory(parser.parse_args().r4), indent=2, sort_keys=True))
