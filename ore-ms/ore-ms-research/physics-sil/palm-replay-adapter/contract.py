"""T36 fixture decoding and the replay packet contract."""
from hashlib import sha256
import json
import os
from pathlib import Path
import struct
from time import CLOCK_MONOTONIC, clock_gettime_ns

FIXTURE_SHA = "d4aec544057d67dd83425fcdf53fbc94678cd85aa2ce3d5dd010fe8d4fe70a5c"
ROOT = "/World/PALMReplay"
FIELDS = ("s_yz", "u_yz", "v_yz", "w_yz")
# Packet name, USD type. Each attribute is required at exactly one time code.
HEADER = {
    "ordinal": "Int", "member": "String", "etag": "String",
    "parent_index": "Int", "native_frame": "Int", "time_s": "Double",
}
FIELD = {
    "ordinal": "Int", "time_s": "Double", "name": "String", "unit": "String", "axes": "StringArray",
    "indices": "Int3Array", "points": "Double3Array", "values": "FloatArray",
    "archive_span": "String", "archive_sha256": "String",
}
IDENTITY = [[float(i == j) for j in range(4)] for i in range(4)]


class Rejected(ValueError):
    """A composed snapshot failed a named admission gate."""


def encode(value):
    return (json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False) + "\n").encode()


def read_fixture(path):
    raw = path.read_bytes()
    if sha256(raw).hexdigest() != FIXTURE_SHA:
        raise ValueError("T36 fixture hash mismatch")
    return json.loads(raw)


def reference(fixture, ordinal):
    header = {
        "ordinal": ordinal, "member": fixture["member"], "etag": fixture["object_etag"],
        "parent_index": fixture["parent_index_1_based"][ordinal],
        "native_frame": fixture["native_frame_index_0_based"][ordinal],
        "time_s": fixture["time_s_binary64"][ordinal],
    }
    fields = {}
    for name in FIELDS:
        source = fixture["variables"][name]
        revision = source["revisions"][ordinal]
        fields[name] = {
            "ordinal": ordinal, "time_s": header["time_s"], "name": name, "unit": source["units"],
            "axes": source["native_axes_tzyx"],
            "indices": [[source["z_index"], y, x] for x in source["x_indices"] for y in source["y_indices"]],
            "points": [[x, y, source["z_m"]] for x in source["x_m"] for y in source["y_m"]],
            "words": revision["node_words_hex"],
            "node_sha256": revision["nodes_le_binary32_sha256"],
            "archive_span": revision["archive_range_inclusive_bytes"],
            "archive_sha256": revision["archive_range_sha256"],
        }
    return {"header": header, "fields": fields}


def words_to_bytes(words):
    return b"".join(struct.pack("<I", int(word, 16)) for word in words)


def clock_epoch():
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    namespace = os.readlink("/proc/self/ns/time")
    return sha256(f"{boot}/{namespace}".encode()).hexdigest()


def now():
    return clock_gettime_ns(CLOCK_MONOTONIC)
