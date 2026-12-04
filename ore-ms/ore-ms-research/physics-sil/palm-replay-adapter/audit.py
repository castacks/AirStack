"""Independently verify a run transcript against the T36 reference without USD."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import struct

from contract import read_fixture

FAULTS = {"stale": "revision_order", "mixed": "payload", "swapped": "payload",
          "misaligned": "coordinates", "missing": "field_roster"}


def require(condition, description):
    if not condition:
        raise ValueError(description)


def audit(trace, reference, live=False, approval=None):
    expected_mode = "live_kit" if live else "offline_usd_mock_ticks"
    require(trace["mode"] == expected_mode and trace["approval"] == approval and trace["completed"], "wrong run mode")
    rows = trace["attempts"]
    require([r["case"] for r in rows] == ["revision_0", "revision_1", "revision_2", *FAULTS], "wrong attempt roster")
    previous = -1
    for row in rows:
        require(row["update_before"] >= previous and row["update_after"] == row["update_before"] + 1,
                "invalid app tick sequence")
        require(row["attached_ns"] <= row["post_update_ns"] <= row["update_return_ns"] <= row["read_ns"],
                "invalid update observation order")
        previous = row["update_after"]
    receipt_hashes = []
    labels = reference["variables"]
    for ordinal, row in enumerate(rows[:3]):
        obs, receipt = row["observation"], row["receipt"]
        wire = bytes.fromhex(receipt["payload_hex"])
        decoded = json.loads(wire)
        require(receipt["payload_sha256"] == sha256(wire).hexdigest(), "receipt byte hash")
        require(receipt["observed_fields"] == decoded["fields"] and receipt["observed_header"] == decoded["header"],
                "receipt contents differ from accepted bytes")
        require(receipt["epoch_sha256"] == trace["epoch_sha256"] and receipt["ordinal"] == ordinal
                and receipt["issue_sealed"] == (ordinal < 2)
                and receipt["premature_target_access_denied"] == (ordinal == 0), "receipt epoch or issue barrier")
        require(row["release_ns"] <= row["attached_ns"] and row["read_ns"] <= row["send_ns"]
                <= receipt["arrival_ns"] <= receipt["sealed_ns"] <= row["acknowledged_ns"],
                "receipt clock order")
        if ordinal:
            require(rows[ordinal - 1]["acknowledged_ns"] <= row["release_ns"], "premature release")
        for header in (obs["header"], receipt["observed_header"]):
            require(header == obs["header"] and header["ordinal"] == ordinal and obs["time_code"] == ordinal
                    and header["parent_index"] == reference["parent_index_1_based"][ordinal]
                    and header["native_frame"] == reference["native_frame_index_0_based"][ordinal]
                    and header["member"] == reference["member"] and header["etag"] == reference["object_etag"]
                    and struct.pack("<d", header["time_s"]) == struct.pack("<d", reference["time_s_binary64"][ordinal]),
                    "revision identity")
        require(set(obs["fields"]) == set(receipt["observed_fields"]) == set(labels), "field roster")
        for name, source in labels.items():
            ref = source["revisions"][ordinal]
            expected_indices = [[source["z_index"], y, x] for x in source["x_indices"] for y in source["y_indices"]]
            expected_xyz = [[x, y, source["z_m"]] for x in source["x_m"] for y in source["y_m"]]
            for field in (obs["fields"][name], receipt["observed_fields"][name]):
                require(field["ordinal"] == ordinal and field["name"] == name and field["unit"] == source["units"]
                        and field["axes"] == source["native_axes_tzyx"] and field["indices"] == expected_indices
                        and field["archive_sha256"] == ref["archive_range_sha256"]
                        and field["archive_span"] == ref["archive_range_inclusive_bytes"]
                        and struct.pack("<d", field["time_s"]) == struct.pack("<d", obs["header"]["time_s"]),
                        "field identity")
                words = field["words"]
                native = b"".join(int(word, 16).to_bytes(4, "little") for word in words)
                require(words == ref["node_words_hex"]
                        and sha256(native).hexdigest() == field["node_sha256"] == ref["nodes_le_binary32_sha256"],
                        "node bits or hash")
                require(field["points"] == expected_xyz and len(field["world_points"]) == 6
                        and all(len(got) == 3 and all(math.isclose(a, b, rel_tol=0, abs_tol=1e-9)
                                                    for a, b in zip(got, want))
                                for got, want in zip(field["world_points"], expected_xyz)), "world coordinates")
            matrix = obs["fields"][name]["matrix"]
            require(len(matrix) == 4 and all(len(matrix[i]) == 4 and all(
                math.isclose(matrix[i][j], float(i == j), rel_tol=0, abs_tol=1e-12) for j in range(4)
            ) for i in range(4)), "PALM-to-stage matrix")
        receipt_hashes.append(receipt["payload_sha256"])
    for row in rows[3:]:
        require(row["rejection"] == FAULTS[row["case"]] and "receipt" not in row, "fault reached consumer")
    return {"mode": expected_mode, "accepted_revisions": 3, "accepted_forecast_issues": 2, "node_words": 72,
            "verified_consumer_payload_sha256": receipt_hashes, "field_rejections": FAULTS,
            "premature_target_access_denied": True, "update_brackets": 8}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--live-approval")
    args = parser.parse_args()
    summary = audit(json.loads(args.trace.read_bytes()), read_fixture(args.fixture),
                    live=bool(args.live_approval), approval=args.live_approval)
    print(json.dumps(summary, indent=2, sort_keys=True))
