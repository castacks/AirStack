"""Trace frozen A01 and run bounded counterfactuals on copies of the WP07 inputs."""

import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from audit import sha256, table, unique, verified_manifest
from run import METADATA, M10, PLAN, baseline, model


def deployment():
    return json.loads((M10 / "experiment/evidence/deployment.json").read_text())


def qualification(proposal, rule):
    score = proposal[3]
    index = min(int(score * model.P["bins"]), model.P["bins"] - 1) if proposal[0] != "" else None
    calibrated = rule["mapping"][index] if index is not None else None
    status, x, y, probability, reason = model.qualified(proposal, rule)
    return {"bin": index, "bin_probability": calibrated, "cutoff": rule["cutoff"],
            "status": status, "issue_x": x, "issue_y": y, "probability": probability, "reason": reason}


def evaluate(pair, state):
    proposal = model.propose(pair, state["model"])["A01"]
    status = qualification(proposal, state["qualification"]["A01"])
    result = dict(zip(("proposal_x", "proposal_y", "support", "raw_score", "route", "warning", "rgb_weight"),
                      proposal, strict=True))
    for label, candidate, fitted in zip(("rgb", "lwir"), pair, state["model"]["models"], strict=True):
        fields = ("x", "y", "support", "score", "valid", "rail")
        result.update({f"{label}_{key}": getattr(candidate, key) if candidate else None for key in fields})
        # The zero used by propose for a missing modality is a sentinel, not a measured probability.
        logit = float(candidate.features() @ fitted["coefficients"]) if candidate else None
        result[f"{label}_logit"] = logit
        result[f"{label}_reliability"] = float(model.sigmoid(logit)) if logit is not None else None
    result.update(status)
    return proposal, result


def rectangle(shape, x, y, width):
    row, col = np.ogrid[:shape[0], :shape[1]]
    return (abs(col - x) < width / 2) & (abs(row - y) < width / 2)


def other_footprint(frame, truth):
    """Replace only the rectangle support, holding contrast, centroid and all jitter fixed."""
    original_size = int(truth["size_px"])
    new_size, = set(PLAN["target_sizes_px"]) - {original_size}
    x, y = float(truth["rendered_x"]), float(truth["rendered_y"])
    delta = rectangle(frame.shape, x, y, new_size).astype(np.int32) - rectangle(frame.shape, x, y, original_size)
    scale = np.array([int(truth["rgb_contrast_codes"])] * 3 + [int(truth["lwir_rendered_contrast_codes"])])
    changed = frame.astype(np.int32) + delta[..., None] * scale
    if not np.all((changed > 0) & (changed < 4095)):
        raise ValueError("footprint manipulation produced a detector rail")
    return changed.astype(np.uint16), new_size


def write_csv(path, rows, fields=None):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields if fields is not None else list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def alternate_pairs(observation, truths):
    codes = np.load(observation / "codes.npy", mmap_mode="r", allow_pickle=False)
    masks = np.load(observation / "masks.npy", mmap_mode="r", allow_pickle=False)
    frames = table(observation / "frames.csv")
    frozen_candidates = table(observation / "candidates.csv")
    if not (len(codes) == len(masks) == len(frames) == len(truths)):
        raise ValueError("incomplete observation bound")
    with TemporaryDirectory() as scratch:
        path = Path(scratch)
        (path / "masks.npy").symlink_to((observation / "masks.npy").resolve())
        # Opaque ID renaming is the negative control; pixels and metadata are unchanged.
        renamed = {row["id"]: str(20_000 + i) for i, row in enumerate(reversed(frames))}
        write_csv(path / "frames.csv", [row | {"id": renamed[row["id"]]} for row in frames], model.OBS)
        write_csv(path / "candidates.csv", [row | {"id": renamed[row["id"]]} for row in frozen_candidates], model.FROZEN)
        control = {key: (eligible, pair) for key, eligible, pair in model.features(path)}

        # The candidate extractor and feature parser used here are both frozen.
        write_csv(path / "frames.csv", frames, model.OBS)
        alternatives, sizes = [], {}
        for i, row in enumerate(frames):
            key = row["id"]
            if i != int(key) or {name: row[name] for name in model.OBS[2:]} != METADATA:
                raise ValueError("unexpected frame order or current-evidence metadata")
            frame, sizes[key] = other_footprint(codes[i], truths[key])
            predictions = baseline.predict_frame(METADATA, frame, masks[i])
            alternatives.extend(dict(zip(model.FROZEN, (key, *p), strict=True)) for p in predictions[:2])
        write_csv(path / "candidates.csv", alternatives, model.FROZEN)
        treatment = {key: (eligible, pair) for key, eligible, pair in model.features(path)}
    return renamed, control, treatment, sizes


def gate_with_score(original, donor, rule):
    if original[0] == "" or donor[0] == "":
        raise ValueError("score-only comparison requires both proposals")
    return qualification((*original[:3], donor[3], *original[4:]), rule)


def compare_sealed(trace, sealed):
    for field, recorded in sealed.items():
        value = trace[field]
        if str(value) != recorded:
            raise ValueError(f"sealed decision mismatch at frame {sealed['id']} field {field}")


def compare_bundle(source):
    verified_manifest(source)
    for line in (HERE.parent / "EVIDENCE_SHA256SUMS.txt").read_text().splitlines():
        digest, relative = line.split(maxsplit=1)
        if sha256(source / relative) != digest:
            raise ValueError(f"retained WP07 evidence hash mismatch: {relative}")


def run(source, output):
    compare_bundle(source)
    output.mkdir()
    state = deployment()
    rule = state["qualification"]["A01"]
    obs = source / "observations"
    labels = unique(table(source / "reference.csv"), lambda row: row["id"])
    sealed = unique([r for r in table(source / "fusion_decisions.csv") if r["arm"] == "A01"], lambda row: row["id"])
    original = {key: (eligible, pair) for key, eligible, pair in model.features(obs)}
    if set(original) != set(sealed) or set(original) != set(labels):
        raise ValueError("original population boundary mismatch")
    indexed = unique(labels.values(), lambda row: (row["scene"], row["divisor"], row["control"]))
    renamed, control, treatment, sizes = alternate_pairs(obs, labels)
    archives, counterfactuals = [], []
    for key, (eligible, pair) in original.items():
        proposal, values = evaluate(pair, state)
        values.update(id=key, arm="A01", eligible_rgb=eligible[0], eligible_lwir=eligible[1])
        compare_sealed(values, sealed[key])
        if control[renamed[key]] != (eligible, pair) or evaluate(control[renamed[key]][1], state) != evaluate(pair, state):
            raise ValueError("opaque ID negative control changed inputs or decisions")
        label = labels[key]
        archives.append(label | values)

        which, changed_pair = treatment[key]
        if which != eligible:
            raise ValueError("footprint change unexpectedly changed modality eligibility")
        altered, footprint = evaluate(changed_pair, state)
        only_score = gate_with_score(proposal, altered, rule)
        reset_score = gate_with_score(altered, proposal, rule)
        row = {"id": key, "opaque_id_control": renamed[key], "other_size_px": sizes[key],
               **{f"footprint_{name}": value for name, value in footprint.items()},
               **{f"score_only_{name}": value for name, value in only_score.items()},
               **{f"footprint_reset_score_{name}": value for name, value in reset_score.items()}}

        # Keep the measured clear candidate geometry/support/masks and replace only its score.
        clear_key = indexed[label["scene"], "1", label["control"]]["id"]
        clear_pair = original[clear_key][1]
        if clear_pair[1] is not None and pair[1] is not None:
            _, modified = evaluate((clear_pair[0], replace(clear_pair[1], score=pair[1].score)), state)
        else:
            modified = dict.fromkeys(("lwir_reliability", "rgb_weight", "raw_score", "bin", "status"))
        row.update({f"lwir_score_only_{name}": modified[name] for name in
                    ("lwir_reliability", "rgb_weight", "raw_score", "bin", "status")})

        # Force a conflict only where both observed candidates exist; no synthetic likelihood is supplied.
        conflict_fields = ("route", "warning", "raw_score", "bin", "status", "reason", "probability",
                           "proposal_x", "proposal_y")
        row["conflict_injected_lwir_x"] = None
        if all(candidate is not None for candidate in pair):
            lw = pair[1]
            shifted = replace(lw, x=lw.x + 6 if lw.x + 6 < model.P["width"] else lw.x - 6)
            if model.pair_type(pair[0], shifted) != "conflict":
                raise ValueError("offset intervention did not create a candidate conflict")
            _, conflict = evaluate((pair[0], shifted), state)
            row["conflict_injected_lwir_x"] = shifted.x
        else:
            conflict = dict.fromkeys(conflict_fields)
        row.update({f"conflict_{name}": conflict[name] for name in conflict_fields})
        marker_only = qualification((*proposal[:5], 1 - proposal[5], proposal[6]), rule)
        if marker_only["status"] != values["status"] or marker_only["probability"] != values["probability"]:
            raise ValueError("marker-only negative control changed qualification")
        row["warning_marker_only_status"] = marker_only["status"]
        counterfactuals.append(row)
    write_csv(output / "decision_trace.csv", archives)
    write_csv(output / "counterfactuals.csv", counterfactuals)
    manifest = {"numpy": np.__version__, "python": sys.version.split()[0],
                "design_sha256": sha256(HERE / "DESIGN.md"), "trace_code_sha256": sha256(Path(__file__)),
                "review_manifest_sha256": sha256(HERE.parent / "EVIDENCE_SHA256SUMS.txt"),
                "source_manifest_sha256": sha256(source / "manifest.json"),
                "source_decisions_sha256": sha256(source / "fusion_decisions.csv"),
                "source_reference_sha256": sha256(source / "reference.csv"),
                "outputs": {name: sha256(output / name) for name in ("decision_trace.csv", "counterfactuals.csv")}}
    (output / "trace_manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    options = parser.parse_args()
    run(options.source, options.output)
