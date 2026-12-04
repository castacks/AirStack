"""Compare independent resolved observations to the pinned current revision."""
from hashlib import sha256
import math
import struct

from contract import FIELDS, IDENTITY, Rejected, encode, reference, words_to_bytes


def close_rows(actual, expected, atol):
    return len(actual) == len(expected) and all(
        len(row) == len(target) and all(math.isfinite(v) and abs(v - ref) <= atol for v, ref in zip(row, target))
        for row, target in zip(actual, expected)
    )


def approve(observation, fixture, expected_ordinal, attached_layer):
    ref = reference(fixture, expected_ordinal)
    if observation["layer"] != attached_layer:
        raise Rejected("attachment_identity")
    observed = observation["header"]
    if observed["ordinal"] != expected_ordinal or observation["time_code"] != expected_ordinal:
        raise Rejected("revision_order")
    if observed != ref["header"] or struct.pack("<d", observed["time_s"]) != struct.pack("<d", ref["header"]["time_s"]):
        raise Rejected("source_identity")
    if set(observation["fields"]) != set(FIELDS):
        raise Rejected("field_roster")
    packet = {"schema": "ore-ms-t37-palm-issue-v1", "header": observed, "fields": {}}
    for name in FIELDS:
        field = observation["fields"][name]
        target = ref["fields"][name]
        if (any(field[k] != target[k] for k in ("ordinal", "name", "unit", "axes", "indices",
                                                "archive_span", "archive_sha256"))
                or struct.pack("<d", field["time_s"]) != struct.pack("<d", target["time_s"])):
            raise Rejected("field_identity")
        if (not close_rows(field["matrix"], IDENTITY, 1e-12)
                or not close_rows(field["world_points"], target["points"], 1e-9)
                or field["points"] != target["points"]):
            raise Rejected("coordinates")
        if (field["words"] != target["words"] or field["node_sha256"] != target["node_sha256"]
                or sha256(words_to_bytes(field["words"])).hexdigest() != target["node_sha256"]):
            raise Rejected("payload")
        packet["fields"][name] = {k: field[k] for k in target}
        packet["fields"][name]["world_points"] = field["world_points"]
    return encode(packet)
