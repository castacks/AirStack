"""Record one decision per fixed candidate through the frozen M10 issue entry point."""

import csv
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
EXPERIMENT = HERE.parent / "experiment"
sys.path.insert(0, str(EXPERIMENT))
import model


def record(output):
    fixture = json.loads((HERE / "fixtures/candidates.json").read_bytes())
    assert fixture["decision_ms"] == model.P["decision_ms"]
    candidates = fixture["candidates"]
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as temporary:
        source = Path(temporary)
        with (source / "frames.csv").open("w", newline="") as frames:
            frame_writer = csv.writer(frames, lineterminator="\n")
            frame_writer.writerow(model.OBS)
            for candidate in candidates:
                frame_writer.writerow((candidate["id"], "holdout", fixture["decision_ms"],
                                       fixture["decision_ms"], 1, 10, 1))
        with (source / "candidates.csv").open("w", newline="") as proposals:
            proposal_writer = csv.writer(proposals, lineterminator="\n")
            proposal_writer.writerow(model.FROZEN)
            for candidate in candidates:
                for arm, sensor in (("B01", "rgb"), ("B02", "lwir")):
                    values = candidate[sensor] or ("", "", "", "")
                    proposal_writer.writerow((candidate["id"], arm, 1, 1, *values, "contract_fixture"))
        model.np.save(source / "masks.npy", model.np.ones(
            (len(candidates), model.P["height"], model.P["width"], 4), dtype=model.np.uint8))
        decisions = source / "decisions.csv"
        model.issue(source, EXPERIMENT / "evidence/deployment.json", decisions)
        header, *rows = decisions.read_bytes().splitlines(keepends=True)
        for row in rows:
            identifier, arm, _ = row.split(b",", 2)
            if arm == b"A01":
                (output / f"{identifier.decode()}.csv").write_bytes(header + row)


if __name__ == "__main__":
    record(Path(sys.argv[1]))
