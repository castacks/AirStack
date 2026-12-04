"""Pin three retained PALM revisions without opening an archive or a simulator."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

EVIDENCE = Path(__file__).resolve().parent.parent / "atmospheric-flow-evidence/evidence.json"
EVIDENCE_SHA256 = "99344f5b8e352177bf6df083c1fe21aac5cd72be3ca3b00347fa2e1ad62290dc"
PACKET_SHA256 = "5af3b2907046e01de4d69bd53e30ab4becdbfb182414c7f5dae5a06e178f2de2"
VARIABLES = ("s_yz", "u_yz", "v_yz", "w_yz")
X = [2, 37]
Y = [2, 4, 6]
REVISIONS = (0, 4, 8)


def digest(payload):
    return sha256(payload).hexdigest()


def inspect(packet):
    evidence_bytes = EVIDENCE.read_bytes()
    if digest(evidence_bytes) != EVIDENCE_SHA256 or digest(packet.read_bytes()) != PACKET_SHA256:
        raise ValueError("T33 evidence or retained packet differs from its pin")
    source = json.loads(evidence_bytes)
    slots = [source["sample_frame_indices"].index(frame) for frame in REVISIONS]
    fields = {}
    with np.load(packet, allow_pickle=False) as arrays:
        times = arrays["time_s"]
        if times.dtype.str != "<f8" or not np.array_equal(times, source["sample_native_times_s"]):
            raise ValueError("retained native time mismatch")
        if not np.all(np.diff(times) > 0):
            raise ValueError("retained native times must be increasing")
        for name in VARIABLES:
            identity = source["variables"][name]
            field = arrays[name]
            if field.dtype.str != "<f4" or list(field.shape) != identity["sample_shape"]:
                raise ValueError(f"wrong payload type or shape for {name}")
            if not np.isfinite(field).all() or digest(field.tobytes()) != identity["scalar_or_component_bytes_sha256"]:
                raise ValueError(f"retained payload mismatch for {name}")
            fields[name] = {
                "native_axes_tzyx": identity["axes"],
                "units": identity["variable_units"],
                "z_index": identity["z_index"],
                "x_indices": X,
                "y_indices": [identity["y_indices_inclusive"][0] + i for i in Y],
                "x_m": [identity["x_m"][i] for i in X],
                "y_m": [identity["y_m"][i] for i in Y],
                "z_m": identity["z_m"],
                "revisions": [],
            }
            for slot in slots:
                start = identity["sample_offsets_bytes"][slot]
                strip = field[slot].tobytes()
                span = f"{start}-{start + len(strip) - 1}"
                strip_sha256 = digest(strip)
                if source["archive_range_sha256"][span] != strip_sha256:
                    raise ValueError(f"original byte-range mismatch for {name} at {span}")
                selected = field[slot][np.ix_(Y, X)].T.copy()
                fields[name]["revisions"].append({
                    "archive_range_inclusive_bytes": span,
                    "archive_range_sha256": strip_sha256,
                    "nodes_le_binary32_sha256": digest(selected.tobytes()),
                    "node_words_hex": [f"{word:08x}" for word in selected.view("<u4").ravel()],
                })
    return {
        "member": source["member"],
        "object_etag": source["object_etag"],
        "object_bytes": source["object_bytes"],
        "publisher_manifest_sha256": source["manifest_sha256"],
        "t33_evidence_sha256": EVIDENCE_SHA256,
        "retained_npz_sha256": PACKET_SHA256,
        "native_frame_index_0_based": list(REVISIONS),
        "parent_index_1_based": [index + 1 for index in REVISIONS],
        "time_s_binary64": times[slots].tolist(),
        "node_order": "increasing y at near x, then increasing y at far x",
        "variables": fields,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("packet", type=Path)
    json.dump(inspect(parser.parse_args().packet), sys.stdout, indent=2, allow_nan=False)
    print()
