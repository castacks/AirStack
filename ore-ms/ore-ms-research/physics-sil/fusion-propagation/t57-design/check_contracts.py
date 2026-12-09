"""Compare the T57 design field map with frozen source declarations without running inference."""

import ast
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[2]


def require_equal(actual, expected, name):
    if actual != expected:
        raise ValueError(f"{name}: expected {expected!r}, found {actual!r}")


def source(path):
    return ast.parse((RESEARCH / path).read_text())


def config(path):
    return json.loads((RESEARCH / path).read_bytes())


def declaration(tree, name):
    return next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == name)


def constant(tree, name):
    assignment = next(node for node in tree.body if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == name
                              for target in node.targets))
    if isinstance(assignment.value, ast.Tuple):
        items = []
        for item in assignment.value.elts:
            if isinstance(item, ast.Starred):
                items.extend(constant(tree, item.value.id))
            else:
                items.append(ast.literal_eval(item))
        return items
    return ast.literal_eval(assignment.value)


def shapes(tree, function):
    """Extract the literal field strings passed to T08 schema guards."""
    return {node.args[1].value for node in ast.walk(declaration(tree, function))
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
            and node.func.id in {"envelope", "obj"} and isinstance(node.args[1], ast.Constant)}


def main():
    design = json.loads((HERE / "contract-map.json").read_bytes())
    m08, t08, m10, t54 = (design["interfaces"][name] for name in ("m08", "t08", "m10", "t54"))
    rows = source("m08/contract.py")
    for field, name in (("issue_csv", "FEATURES"), ("forecast_csv", "FORECASTS")):
        require_equal(constant(rows, name), m08[field], field)
    forecast = config("m08/config.json")
    for field, name in (("length_m", "length_m"), ("samples", "marginal_size"),
                        ("min_ess", "ess_min"), ("bank_size", "bank_size")):
        require_equal(forecast[name], m08[field], f"M08 {field}")
    if m08["horizon_s"] not in forecast["horizons_s"] or "joint" not in forecast["cases"]["matched"]["methods"]:
        raise ValueError("M08 configured joint horizon")

    receipt = source("physics-sil/predictive-interface/contract.py")
    for field, name in (("schema", "SCHEMA"), ("horizon_ns", "HORIZON_NS"),
                        ("bands_nm", "BAND_NM"), ("scope", "SCOPE")):
        require_equal(constant(receipt, name), t08[field], f"T08 {field}")
    for field, name in (("samples", "SAMPLES"), ("min_ess", "MIN_ESS"), ("bank_size", "BANK_SIZE")):
        require_equal(constant(receipt, name), m08[field], f"M08/T08 {field}")
    require_equal(m08["horizon_s"] * 1_000_000_000, t08["horizon_ns"], "forecast horizon")
    for fn, keys in {
        "check_policy": ("policy", "sensor_frames", "path_digests"),
        "check_observation": ("observation",),
        "check_decision": ("decision", "arrival", "path", "association"),
        "check_issue": ("issue", "issue_input"),
        "check_forecast": ("forecast",),
        "check_distribution": ("distribution",),
    }.items():
        require_equal(shapes(receipt, fn), {t08[key] for key in keys}, fn)
    admission_fields = set(t08["admission"].split())
    outputs = [set(key.value for key in node.keys if isinstance(key, ast.Constant))
               for node in ast.walk(declaration(receipt, "main")) if isinstance(node, ast.Dict)]
    require_equal(outputs, [admission_fields], "T08 CLI admission output")
    expected_admission = {t08["sensor_frames"], t08["path_digests"]}
    require_equal(expected_admission, {" ".join(t08["bands_nm"])}, "two spectral roles")

    frontend = source("m10/preflight/baseline.py")
    fusion = source("m10/experiment/model.py")
    for tree, name, field in ((frontend, "OBS", "frames_csv"), (frontend, "PRED", "candidates_csv"),
                              (fusion, "OBS", "frames_csv"), (fusion, "FROZEN", "candidates_csv"),
                              (fusion, "DECISION", "decision_csv")):
        require_equal(constant(tree, name), m10[field], f"M10 {name}")
    pf1 = config("m10/preflight/config.json")
    protocol = config("m10/experiment/protocol.json")
    require_equal(pf1["grid"], [protocol["width"], protocol["height"]], "PF1/M10 grid")
    dtype_fields = {node.attr for node in ast.walk(declaration(frontend, "run"))
                    if isinstance(node, ast.Attribute)}
    for key in ("codes_npy", "masks_npy"):
        require_equal(m10[key]["shape"], ["N", protocol["height"], protocol["width"], 4], key)
        if m10[key]["dtype"] not in dtype_fields:
            raise ValueError(f"PF1 {key} dtype")
    require_equal(pf1["frontends"]["max_age_ms"], m10["max_age_ms"], "PF1 age limit")
    require_equal(pf1["decision_ms"], m10["decision_ms"], "PF1 decision time")
    require_equal(protocol["decision_ms"], m10["decision_ms"], "A01 decision time")
    age_checks = [node for node in ast.walk(declaration(fusion, "features"))
                  if isinstance(node, ast.Compare) and len(node.comparators) == 2
                  and isinstance(node.comparators[0], ast.Name) and node.comparators[0].id == "age"]
    age_check, = age_checks
    require_equal(ast.literal_eval(age_check.left), 0, "A01 minimum age")
    require_equal(ast.literal_eval(age_check.comparators[1]), m10["max_age_ms"], "A01 maximum age")

    adapter = source("m10/forecast-consumer/consume.py")
    for field, name in (("schema", "BINDING_SCHEMA"), ("candidate_identity", "IDENTITY_FIELDS"),
                        ("test_only_rule", "TEST_RULE")):
        require_equal(constant(adapter, name), t54[field], f"T54 {field}")
    require_equal(constant(adapter, "FIELDS"), m10["decision_csv"], "A01/T54 decision row")
    call_fields = [node.args[-1].value for node in ast.walk(declaration(adapter, "consume"))
                   if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                   and node.func.attr == "obj" and isinstance(node.args[-1], ast.Constant)]
    require_equal(call_fields, [t54["binding"]], "T54 binding")
    args = declaration(adapter, "consume").args
    defaults = dict(zip((arg.arg for arg in args.kwonlyargs), args.kw_defaults, strict=True))
    require_equal(ast.literal_eval(defaults["enabled"]), t54["default_enabled"], "T54 opt-in")
    require_equal(t54["production_task_rule_qualified"], False, "test rule scope")

    records = design["capture_records"]
    for record, keys in {
        "roster_slot": "episode_id slot_id reset_id id clock_id disposition",
        "exposure_witness": "id reset_id band optical_frame start end delivered payload_sha256 calibration_sha256",
        "path_witness": "path_id band world_frame origin_m end_m transform_sha256 nominal_path_sha256 registered",
        "issue_product": "issue_id reset_id cutoff issue_exposure_ids issue_feature_bytes_sha256 source_forecast_row_sha256",
        "forecast_delivery": "issue_id path_id band emitted received forecast_bytes_sha256",
        "candidate_join": "id reset_id band exposure_id path_id frontend_row_sha256 bound decision",
        "decision_seal": "id baseline_csv_sha256 c0_csv_sha256 c1_csv_sha256 t08_admission_sha256 t54_binding_sha256",
        "scorer_only_reference": "id slot_id episode_id reset_id reference_start reference_end class centroid_xy_px",
    }.items():
        missing = set(keys.split()) - records[record].keys()
        require_equal(missing, set(), record)
    print("PASS: M08, T08, PF1/A01 and T54 declarations match the design map")
    print("PASS: capture-side identity and provenance fields cover the four interfaces")
    print("Static checks only; no observations, labels, receipts or decisions produced.")


if __name__ == "__main__":
    main()
