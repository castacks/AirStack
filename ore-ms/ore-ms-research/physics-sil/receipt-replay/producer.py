"""Replay the existing analytic issue and the joint M08 +2 s row in separate processes."""

import argparse
import json
from pathlib import Path
import sys

RESEARCH = Path(__file__).resolve().parents[2]


def issue(folder):
    sys.path.insert(0, str(RESEARCH / "offline-geometry-m08"))
    import adapter

    fixture, length, inverse = adapter.load_fixture(folder / "public-issue-fixture.json")
    if len(fixture["issues"]) != 1:
        raise ValueError("expected one preregistered issue")
    adapter.write_rows(folder / "schedule.csv", adapter.SCHEDULE, adapter.schedule_rows(fixture, length))
    adapter.write_rows(folder / "issues.csv", adapter.contract.FEATURES,
                       adapter.issue_rows(fixture["issues"], length, inverse))


def forecast(source, folder):
    sys.path.insert(0, str(RESEARCH / "m08"))
    from contract import FEATURES, FORECASTS, IDS, output, rows
    from dynamics import targets
    from predict import forecast as frozen_forecast

    row, = rows(source, FEATURES)
    result = next(value for value in frozen_forecast(row, "joint") if value[0] == 2)
    with (folder / "forecast.csv").open("w", newline="") as handle:
        output(handle, FORECASTS).writerow((*(row[key] for key in IDS), "joint", *result))
    draws = json.loads(result[-1]) if result[-1] else []
    projections = [targets(burden)[1:] for burden in draws]
    (folder / "projections.json").write_text(json.dumps({
        "RGB": {"band_nm": 550, "samples": [rgb for rgb, _ in projections]},
        "LWIR": {"band_nm": 11000, "samples": [lwir for _, lwir in projections]},
    }, sort_keys=True) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--forecast-from", type=Path)
    args = parser.parse_args()
    if args.forecast_from is None:
        issue(args.folder)
    else:
        forecast(args.forecast_from, args.folder)


if __name__ == "__main__":
    main()
