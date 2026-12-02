"""Independently decode the retained T04 packets and exercise association negatives."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import struct

LAYOUT = {"hdr": ("<f2", "e", 4), "ldr": ("|u1", "B", 4),
          "depth": ("<f4", "f", 1), "instances": ("<u4", "I", 1)}


def check_join(row, previous):
    packets = row["packets"]
    if set(packets) != set(LAYOUT) or any(len(entries) != 1 for entries in packets.values()):
        return "missing or multiple packets"
    received = [entries[0] for entries in packets.values()]
    ref = received[0]["reference"]
    if (len(ref) != 2 or any(type(n) is not int for n in ref) or ref[0] < 0 or ref[1] <= 0
            or any(item["reference"] != ref or item["writer_ref"] != ref for item in received)):
        return "missing or mismatched native reference"
    before = row["committed"]
    after = row["completed"]
    if ref in previous or ref == before["dispatcher_reference"]:
        return "stale native reference"
    if ref != after["dispatcher_reference"]:
        return "dispatcher reference mismatch"
    if any(item["resolved_hex"] != before["native_hex"] for item in received):
        return "resolver time mismatch"
    if (any(before[key] != after[key] for key in ("native_hex", "physics_manager_count", "physics_events_seen"))
            or not before["paused"] or not after["paused"]):
        return "native physics or timeline changed"
    if not before["ns"] < row["reset_begin_ns"] <= row["reset_return_ns"] < after["ns"]:
        return "out-of-order reset call"
    if any(not row["reset_return_ns"] < item["received_ns"] < after["ns"] for item in received):
        return "writer receipt outside bracket"
    return "joined"


def decode(root, item, kind, width, height):
    dtype, code, channels = LAYOUT[kind]
    shape = [height, width, channels]
    valid_shapes = [shape, shape[:2]] if channels == 1 else [shape]
    if item.get("dtype") != dtype or item.get("shape") not in valid_shapes:
        raise ValueError(f"{kind}: expected native dtype/shape, got {item}")
    raw = (root / item["file"]).read_bytes()
    return struct.unpack(f"<{width * height * channels}{code}", raw)


def point(pixels, x, y, width, channels):
    start = (y * width + x) * channels
    return pixels[start:start + channels]


def analyze(root, log_text):
    design = json.loads((root / "design.json").read_text())
    width, height = design["size"]
    drives = design["drives"]
    coords = [width // 2 + 10 * (i - 4) for i in range(len(drives))]
    rows = {}
    base_hdr = None
    previous = []
    first_valid = None
    lookup_misses = set(re.findall(r"No adjacent samples found for interpolation at time (\d+/\d+)", log_text))
    for slot, _, _ in design["slots"]:
        source = root / f"{slot}.json"
        if not source.is_file():
            rows[slot] = {"join": "slot missing"}
            continue
        row = json.loads(source.read_text())
        status = check_join(row, previous)
        first = row["packets"]["hdr"]
        if len(first) == 1:
            previous.append(first[0]["reference"])
        if status == "joined" and first_valid is None:
            first_valid = row
        report = {"join": status, "hdr_references": [p["reference"] for p in first],
                  "dispatcher_before": row["committed"]["dispatcher_reference"],
                  "dispatcher_after": row["completed"]["dispatcher_reference"],
                  "native_times": [row[key]["native_hex"] for key in ("committed", "completed")],
                  "physics_counts": [row[key]["physics_manager_count"] for key in ("committed", "completed")],
                  "render_event_keys": sorted({key for event in row["events"]
                                              if event["event"] == "render" for key in event["payload"]})}
        if status == "joined":
            numerator, denominator = first[0]["reference"]
            bracket = [event for event in row["events"]
                       if event["event"] == "render" and event["type"] == 0
                       and row["reset_return_ns"] < event["ns"] < row["completed"]["ns"]]
            report["completion_events_with_matching_swh_numerator"] = [
                {key: event["payload"].get(key) for key in ("swh_frame_number", "product_path_handle",
                                                          "render_status", "progression")}
                for event in bracket if event["payload"].get("swh_frame_number") == str(numerator)
            ]
            report["resolver_missing_adjacent_samples"] = f"{numerator}/{denominator}" in lookup_misses
        report["settings_changes_during_capture"] = {
            key: [value, row["completed"]["settings_store"][key]]
            for key, value in row["committed"]["settings_store"].items()
            if value != row["completed"]["settings_store"][key]
        }
        report["usd_aa_after"] = row["completed"].get("usd_aa")
        report["usd_stage_edits"] = [event["paths"] for event in row["events"]
                                     if event["event"] == "usd_change"]
        buffers = {}
        report["payload_sha256"] = {}
        for kind, entries in row["packets"].items():
            if len(entries) == 1 and "file" in entries[0]:
                try:
                    buffers[kind] = decode(root, entries[0], kind, width, height)
                    report["payload_sha256"][kind] = sha256((root / entries[0]["file"]).read_bytes()).hexdigest()
                except ValueError as error:
                    report[f"{kind}_format_error"] = str(error)
        if "hdr" in buffers:
            hdr = buffers["hdr"]
            if slot == "base":
                base_hdr = hdr
            if base_hdr is not None:
                report["hdr_components_changed_from_base"] = sum(a != b for a, b in zip(base_hdr, hdr, strict=True))
            centers = [point(hdr, x, height // 2, width, 4) for x in coords]
            report["hdr_patch_rgba"] = [[value if math.isfinite(value) else str(value) for value in values]
                                        for values in centers]
            report["hdr_nonfinite"] = sum(not math.isfinite(v) for v in hdr)
        if "ldr" in buffers:
            report["ldr_patch_rgb"] = [point(buffers["ldr"], x, height // 2, width, 4)[:3] for x in coords]
        if "depth" in buffers and "instances" in buffers:
            middle = (height // 2) * width + width // 2
            label_id = buffers["instances"][middle]
            labels = row["packets"]["instances"][0]["labels"]
            if isinstance(labels, str):
                labels = json.loads(labels)
            depth = buffers["depth"][middle]
            report["geometry"] = {"depth": depth if math.isfinite(depth) else str(depth),
                                  "instance_id": label_id, "label": (labels or {}).get(str(label_id))}
        rows[slot] = report

    negatives = {}
    if first_valid is not None:
        ref = first_valid["packets"]["hdr"][0]["reference"]
        negatives["replayed_reference"] = check_join(first_valid, [ref])
        for name, group, field, value in (
            ("mismatched_depth", "depth", "reference", [ref[0] + 1, ref[1]]),
            ("incorrect_native_time", "hdr", "resolved_hex", "-0x1p+0"),
            ("reset_after_receipt", "hdr", "received_ns", first_valid["reset_begin_ns"]),
        ):
            mutated = deepcopy(first_valid)
            mutated["packets"][group][0][field] = value
            negatives[name] = check_join(mutated, [])
        if any(result == "joined" for result in negatives.values()):
            raise ValueError("a deliberately invalid association was admitted")
    result = {"slots": rows, "negative_controls": negatives}
    if "geometry" in rows["repeat"] and "geometry" in rows["foreground"]:
        expected_foreground = {"depth": 1.0, "label": "/Probe/Foreground"}
        result["foreground_rendered_as_expected"] = all(
            rows["foreground"]["geometry"][key] == value for key, value in expected_foreground.items()
        )
    if all("hdr_patch_rgba" in rows[slot] for slot in ("base", "exposure", "tone", "repeat")):
        green = {slot: [patch[1] for patch in rows[slot]["hdr_patch_rgba"]]
                 for slot in ("base", "exposure", "tone", "repeat")}
        if all(isinstance(v, float) for levels in green.values() for v in levels):
            gain = green["base"][drives.index(1)]
            if gain > 0 and all(v > 0 for v in green["base"][1:]):
                result["clear_response"] = {
                    "base_gain_at_drive_one": gain,
                    "base_max_fractional_departure_from_gain": max(
                        abs(value / (gain * drive) - 1)
                        for value, drive in zip(green["base"][1:], drives[1:], strict=True)
                    ),
                    "hdr_exposure_ratios": [a / b for a, b in zip(green["exposure"][1:], green["base"][1:], strict=True)],
                    "hdr_patch_samples_repeat_equal": green["base"] == green["repeat"],
                    "hdr_patch_samples_tone_equal": green["base"] == green["tone"],
                }
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("kit_log", type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.raw, args.kit_log.read_text()), indent=2, allow_nan=False))
