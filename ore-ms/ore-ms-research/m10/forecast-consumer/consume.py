"""Apply the optional T54 test-only gate to one frozen A01 decision."""

import argparse
import csv
import importlib.util
import io
from pathlib import Path

T08_PATH = Path(__file__).resolve().parents[2] / "physics-sil/predictive-interface/contract.py"
spec = importlib.util.spec_from_file_location("ore_ms_t08", T08_PATH)
t08 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(t08)

FIELDS = ("id", "arm", "status", "x", "y", "p_correct", "reason")
IDENTITY_FIELDS = ("candidate_id", "clock_id", "decision_ns", "observation", "path", "association")
BINDING_SCHEMA = "m11-sil-t54.binding.v1"
TEST_RULE = "t54-test-only-half-below-half"


def candidate_identity(receipt):
    """Bind the actual decision observation and candidate independently of forecast arrival."""
    return t08.sha256(t08.encode({field: receipt[field] for field in IDENTITY_FIELDS}))


def passthrough(baseline, reason):
    return baseline, {"action": "passed_through", "reason": reason, "forecast_sha256": None}


def consume(baseline, *, enabled=False, binding=None, policy=None, receipt=None,
            forecast=None, admission=None):
    """Consume exact serialized inputs. The binding and T08 policy are trusted inputs."""
    if not enabled:
        return passthrough(baseline, "disabled")
    if forecast is None:
        return passthrough(baseline, "missing_forecast")
    if any(value is None for value in (binding, policy, receipt)):
        return passthrough(baseline, "missing_binding_or_receipt")

    try:
        trusted = t08.read_json(binding)
        t08.obj(trusted, "schema baseline_sha256 policy_sha256 candidate_identity_sha256")
        t08.require(trusted["schema"] == BINDING_SCHEMA and
                    trusted["baseline_sha256"] == t08.sha256(baseline) and
                    trusted["policy_sha256"] == t08.sha256(policy), "baseline_or_policy_binding")
        parsed_receipt = t08.read_json(receipt)
        status, reason = t08.evaluate(t08.read_json(policy), parsed_receipt, forecast)
        if status != "ADMITTED":
            return passthrough(baseline, reason)

        forecast_sha = t08.sha256(forecast)
        if admission is not None:
            expected = {"status": status, "reason": reason, "context": "eligible",
                        "forecast_sha256": forecast_sha}
            t08.require(t08.read_json(admission) == expected, "admission_result_mismatch")
        t08.require(trusted["candidate_identity_sha256"] == candidate_identity(parsed_receipt),
                    "candidate_binding")
        header, row = csv.reader(io.StringIO(baseline.decode("utf-8"), newline=""), strict=True)
        t08.require(tuple(header) == FIELDS and len(row) == len(FIELDS), "baseline_schema")
        identifier, arm, state, x, y, _, _ = row
        t08.require(arm == "A01" and identifier == parsed_receipt["candidate_id"], "baseline_candidate")
        if state != "issue" or not x or not y:
            return passthrough(baseline, "no_issued_candidate")
        samples = t08.read_json(forecast)["distribution"]["samples"]
    except t08.Invalid as error:
        return passthrough(baseline, str(error))
    except (ValueError, csv.Error, RecursionError):
        return passthrough(baseline, "malformed_input")

    # Authored software test rule. It does not map transmission to task reliability.
    withhold = sum(sample < 0.5 for sample in samples) >= 64
    audit = {"action": "withheld" if withhold else "retained", "reason": TEST_RULE,
             "forecast_sha256": forecast_sha}
    if not withhold:
        return baseline, audit
    output = io.StringIO(newline="")
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(FIELDS)
    writer.writerow((identifier, arm, "abstain", "", "", "", "t54_test_forecast_withheld"))
    return output.getvalue().encode("utf-8"), audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("audit", type=Path)
    parser.add_argument("--enable-test-gate", action="store_true")
    for name in ("binding", "policy", "receipt", "forecast", "admission"):
        parser.add_argument(f"--{name}", type=Path)
    args = parser.parse_args()
    input_paths = (args.baseline, args.binding, args.policy, args.receipt, args.forecast, args.admission)
    inputs = {path.resolve() for path in input_paths if path is not None}
    outputs = {args.output.resolve(), args.audit.resolve()}
    if len(outputs) != 2 or inputs & outputs:
        parser.error("decision output and audit must be distinct from each other and the inputs")
    baseline = args.baseline.read_bytes()
    if args.enable_test_gate:
        try:
            context = {name: getattr(args, name).read_bytes()
                       for name in ("binding", "policy", "receipt", "forecast", "admission")
                       if getattr(args, name) is not None}
        except OSError:
            decision, audit = passthrough(baseline, "unreadable_context")
        else:
            decision, audit = consume(baseline, enabled=True, **context)
    else:
        decision, audit = consume(baseline)
    args.output.write_bytes(decision)
    args.audit.write_bytes(t08.encode(audit) + b"\n")


if __name__ == "__main__":
    main()
