"""Non-native byte probes and authentic retained-evidence refusal checks for T02."""

from copy import deepcopy
import json
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import validate as t02


TEST_ORIGIN = "synthetic_unit_test"
TIME = (.5000000074505806).hex()
PIXEL = 12 * 33 + 16
WITNESS = {"commit_ordinal": 1, "reset_ordinal": 2, "completed_ordinal": 3, "physics_steps_before": 5,
           "physics_steps_after": 5, "native_before_hex": TIME, "native_after_hex": TIME,
           "resolved_native_time_hex": TIME, "native_resolution_verified": True, "accumulation_reset_verified": True}


def rig():
    preset = {"enabled": True, "transmittance_rgb": [.5, .5, .5], "density_multiplier": 1}
    return {"source": "native_rtx", "format": t02.PLAN["format"], "shape_hwc": t02.PLAN["shape_hwc"],
            "signal_unit": t02.PLAN["signal_unit"], "stage_meters_per_unit": 1, "camera_kind": "pinhole",
            "exposure_mode": "fixed", "color_transform": "scene-linear-identity", "tone_mapping": False,
            "display_transfer": False, "auto_exposure": False, "denoise": False, "temporal_filter": False,
            "native_render_scale": 1, "timeline": "paused", "control_recipe": "engineering", "science_recipe": "science",
            "exposure_scale": 1., "gain": 1., "qualified_linear_ceiling": .9, "fx_px": 30, "fy_px": 30,
            "principal_point_rc": [12, 16], "camera_prim": "/World/Camera", "emitter_prim": "/World/Emitter",
            "shutter_prim": "/World/Shutter", "presets": {"clear": {"enabled": False},
               "engineering": preset | {"measurement_distance_m": 8}, "science": preset | {"measurement_distance_m": 12.5}}}


def controls():
    # Representable binary fractions and unequal dark signals test the subtraction, not a native run.
    output = {}
    for d, fog in ((5., .375), (10., .25)):
        values = {"clear_off": .0625, "clear_low": .3125, "clear_high": .5625, "clear_high_repeat": .5625,
                  "fog_off": .125, "fog_low": .125 + fog / 2, "fog_high": .125 + fog, "fog_blocked_high": .125}
        output.update({(d, 0, state): value for state, value in values.items()})
    return output


def write(root, path, data):
    file = root / path
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_bytes(data if isinstance(data, bytes) else json.dumps(data).encode())
    return t02.digest(file.read_bytes())


def encode(size, index, fmt, value):
    payload = bytearray(size)
    struct.pack_into(fmt, payload, index, value)
    return bytes(payload)


def fixture(root, role="preflight", begin=0):
    record = {"schema": t02.SCHEMA, "origin": TEST_ORIGIN, "role": role, "session": "unit-test-only",
              "render_product": "unit-test-product", "t01_plan_sha256": t02.digest(t02.PLAN_PATH.read_bytes())}
    files = {}
    for key, filename in t02.IDENTITIES.items():
        files[filename] = record[key] = write(root, filename, f"NON-NATIVE TEST:{filename}".encode())
    camera = rig()
    files["profile.json"] = write(root, "profile.json", camera)
    frames, witnesses = [], []
    for i, (distance, block, state) in enumerate(t02.acquisition_order(role), begin):
        key = f"test{i}"
        ref = [100 + i, 30]
        identity = {"id": key, "distance_m": distance, "block": block, "state": state}
        packets = {kind: {"annotator": name, "render_product": record["render_product"], "packet_reference": ref[:],
                          "resolved_native_time_hex": TIME} for kind, (name, _) in t02.PRODUCTS.items()}
        frames.append(identity | {"packets": packets})
        medium, level, blocked = t02.expected_state(role, state)
        effective = {"recipe": medium, "source_level": level, "shutter_closed": blocked, "camera_prim": camera["camera_prim"],
                     "exposure_scale": 1., "gain": 1., "single_scattering_albedo": [0, 0, 0], "density_noise": False,
                     "density_animation": False, "medium_readback": camera["presets"][medium]}
        witnesses.append(identity | WITNESS | {"witness_sha256": record["witness_sha256"], "profile_sha256": files["profile.json"],
            "effective": effective, "commit_ordinal": i * 4 + 1, "reset_ordinal": i * 4 + 2, "completed_ordinal": i * 4 + 3,
            "packet_reference": ref, "precommit_watermark": [99 + i, 30], "survey_m": distance,
            "id_to_prim": {"7": camera["shutter_prim"] if blocked else camera["emitter_prim"]}})
        vals = (controls()[distance, 0, state] if role == "preflight" else {
            "clear_off": .0625, "clear_on": .5625, "fog_off": .125, "fog_on": .5}[state])
        for suffix, raw in (("rgba16f", encode(6600, (4 * PIXEL + 1) * 2, "<e", vals)),
                            ("f32le", encode(3300, PIXEL * 4, "<f", distance)), ("u32le", encode(3300, PIXEL * 4, "<I", 7))):
            name = f"frames/{key}.{suffix}"
            files[name] = write(root, name, raw)
    record["files"] = files
    for name, rows in (("frames.json", frames), ("witness.json", witnesses)):
        files[name] = write(root, name, rows)
    write(root, "manifest.json", record)
    return record, frames, witnesses


class NativeContractTests(unittest.TestCase):
    def test_profile_rejects_transforms_and_preset_alias(self):
        self.assertEqual(t02.profile(rig())["principal_point_rc"], [12, 16])
        for item in ({"color_transform": "display-sRGB"}, {"tone_mapping": True}, {"auto_exposure": True},
                     {"exposure_mode": "auto"}, {"gain": 0.}, {"temporal_filter": True}, {"native_render_scale": .5},
                     {"principal_point_rc": [12, 17]}):
            with self.subTest(item=item), self.assertRaises(ValueError):
                t02.profile(rig() | item)
        camera = rig()
        camera["presets"]["engineering"] = camera["presets"]["science"]
        with self.assertRaisesRegex(ValueError, "distinct locked"):
            t02.profile(camera)

    def test_observed_attenuation_not_setpoint_and_uncertainty_floors(self):
        values = controls()
        measured, floors = t02.attenuation_controls(values)
        self.assertEqual([row["engineering_T"] for row in measured.values()], [.75, .50])
        self.assertTrue(all(floors[key] == 0 for key in t02.BOUNDS[:3]))
        self.assertGreater(floors["geometry_and_format"], 0)
        d = 5.
        for controls_change, pattern in (({(d, 0, "fog_high"): .625, (d, 0, "fog_low"): .375}, "unobserved"),
                ({(d, 0, "clear_low"): .30}, "exhaust"), ({(d, 0, "fog_blocked_high"): .13}, "exhaust"),
                ({(d, 0, "clear_high_repeat"): .57}, "exhaust"), ({(d, 0, "clear_high"): .07}, "insufficient")):
            with self.subTest(change=controls_change), self.assertRaisesRegex(ValueError, pattern):
                t02.attenuation_controls(values | controls_change)

    def test_authentic_origin_guard_and_full_non_native_fixture(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            fixture(root)
            with self.assertRaisesRegex(ValueError, "outside the native"):
                t02.preflight(root)
            with patch.object(t02, "ORIGIN", TEST_ORIGIN):
                report = t02.preflight(root)
            self.assertEqual(report["native_time_hex"], TIME)
            self.assertEqual(len(report["references"]), 16)
            self.assertEqual(report["observations"]["10.0"]["engineering_T"], .5)

    def test_equal_time_is_insufficient_when_native_identity_differs(self):
        with TemporaryDirectory() as folder:
            record, frames, witnesses = fixture(Path(folder))
        frame, witness = frames[0], witnesses[0]
        self.assertEqual(t02.bind_frame(frame, witness, record, rig())[1], TIME)
        for modality in t02.PRODUCTS:
            wrong_frame = deepcopy(frame)
            wrong_frame["packets"][modality]["packet_reference"] = [0, 30]
            with self.subTest(modality=modality), self.assertRaisesRegex(ValueError, "not exactly associated"):
                t02.bind_frame(wrong_frame, witness, record, rig())
        for change, pattern in (({"native_after_hex": .5.hex()}, "native time changed"),
                ({"precommit_watermark": witness["packet_reference"]}, "stale"), ({"physics_steps_after": 6}, "physics counter"),
                ({"reset_ordinal": witness["commit_ordinal"]}, "ordering"), ({"accumulation_reset_verified": False}, "not witnessed"),
                ({"effective": witness["effective"] | {"gain": 2.}}, "effective renderer state"),
                ({"effective": witness["effective"] | {"medium_readback": {}}}, "effective renderer state")):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, pattern):
                t02.bind_frame(frame, witness | change, record, rig())

    def test_missing_witness_or_provenance_fails_closed(self):
        with TemporaryDirectory() as folder, patch.object(t02, "ORIGIN", TEST_ORIGIN):
            root = Path(folder)
            record, _, witnesses = fixture(root)
            record["files"]["witness.json"] = write(root, "witness.json", witnesses[:-1])
            write(root, "manifest.json", record)
            with self.assertRaisesRegex(ValueError, "frame roster"):
                t02.preflight(root)
            del record["files"]["witness-source.json"]
            write(root, "manifest.json", record)
            with self.assertRaisesRegex(ValueError, "unbound provenance"):
                t02.preflight(root)

    def test_drift_control_cannot_precede_source_doubling(self):
        with TemporaryDirectory() as folder, patch.object(t02, "ORIGIN", TEST_ORIGIN):
            root = Path(folder)
            record, _, witnesses = fixture(root)
            for key in ("commit_ordinal", "reset_ordinal", "completed_ordinal"):
                witnesses[0][key], witnesses[7][key] = witnesses[7][key], witnesses[0][key]
            record["files"]["witness.json"] = write(root, "witness.json", witnesses)
            write(root, "manifest.json", record)
            with self.assertRaisesRegex(ValueError, "locked acquisition order"):
                t02.preflight(root)

    def test_depth_instance_and_saturation_fail_even_with_matching_hashes(self):
        for suffix, raw, pattern in (("f32le", encode(3300, PIXEL * 4, "<f", 5.1), "invalid geometry"),
                                     ("u32le", encode(3300, PIXEL * 4, "<I", 8), "instance identity"),
                                     ("rgba16f", encode(6600, (4 * PIXEL + 1) * 2, "<e", 1.0), "qualified linear range")):
            with self.subTest(suffix=suffix), TemporaryDirectory() as folder, patch.object(t02, "ORIGIN", TEST_ORIGIN):
                root = Path(folder)
                record, _, _ = fixture(root)
                name = f"frames/test0.{suffix}"
                record["files"][name] = write(root, name, raw)
                write(root, "manifest.json", record)
                with self.assertRaisesRegex(ValueError, pattern):
                    t02.preflight(root)

    def test_bound_t01_export_and_independent_survey(self):
        with TemporaryDirectory() as folder, patch.object(t02, "ORIGIN", TEST_ORIGIN):
            root = Path(folder)
            engineering, science, old, setup = (root / name for name in ("engineering", "science", "t01", "setup"))
            fixture(engineering)
            source, frames, witnesses = fixture(science, role="reference", begin=16)
            _, pre_seal = t02.manifest(engineering, "preflight")
            files = {"radiometry-witness.json": write(setup, "radiometry-witness.json", {
                "t02_preflight_manifest_sha256": pre_seal,
                "transmission_bounds": {key: .002 if key == "geometry_and_format" else 0. for key in t02.BOUNDS}})}
            unit_setup = {key: source[key] for key in (*t02.IDENTITIES, "session", "render_product", "origin")}
            unit_setup.update(receipts=files, attenuation_state="science")
            exports, audits = [], []
            manifest = {key: source[key] for key in ("session", "render_product", "origin", "role")}
            manifest.update(setup_sha256="test-setup-identity", files={})
            for frame, witness in zip(frames, witnesses, strict=True):
                raw = {key: frame[key] for key in ("id", "block", "state")}
                raw.update(packet_reference=witness["packet_reference"], native_time_hex=TIME,
                           sequence=witness["completed_ordinal"], attenuation_state=witness["effective"]["recipe"])
                exports.append(raw)
                audits.append(raw | {"witness_sha256": source["witness_sha256"],
                                     "committed_state_verified": True, "fresh_render_verified": True})
                path = f"frames/{raw['id']}.rgba16f"
                manifest["files"][path] = write(old, path, (science / path).read_bytes())
            manifest["files"]["frames.json"] = write(old, "frames.json", exports)
            manifest["files"]["witness.json"] = write(old, "witness.json", audits)
            write(old, "manifest.json", manifest)
            with patch.object(t02, "load_setup", return_value=(unit_setup, "test-setup-identity", {"reference_m": 5.}, 0.)):
                self.assertEqual(t02.admit("reference", engineering, science, setup, old)["status"],
                                 "ACQUISITION EVIDENCE ADMITTED")
                path = f"frames/{exports[0]['id']}.rgba16f"
                manifest["files"][path] = write(old, path, encode(6600, (4 * PIXEL + 1) * 2, "<e", .2))
                write(old, "manifest.json", manifest)
                with self.assertRaisesRegex(ValueError, "not the witnessed native radiometry"):
                    t02.admit("reference", engineering, science, setup, old)
            with patch.object(t02, "load_setup", return_value=(unit_setup, "test-setup-identity", {"reference_m": 5.0005}, 0.)):
                with self.assertRaisesRegex(ValueError, "independent geometry witness"):
                    t02.admit("reference", engineering, science, setup, old)


@unittest.skipUnless("T02_R4" in os.environ, "specify the retained R4 directory")
class RecordedEvidenceTests(unittest.TestCase):
    def test_r4_writer_bundle_cannot_substitute_native_radiometry(self):
        path = Path(os.environ["T02_R4"])
        writer = json.loads((path / "writer-review.json").read_text())
        cadence = json.loads((path / "cadence-failure-recheck.json").read_text())
        self.assertEqual(set(writer["packets"]["packets"]), {"depth", "instances"})
        self.assertEqual(cadence["observed_interval_ns"], 100000001)
        with self.assertRaises(FileNotFoundError):
            t02.preflight(path / "writer")
