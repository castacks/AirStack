"""Deterministic CPU checks with artificial evidence and the frozen receipt."""
from copy import deepcopy
import struct
import unittest

import clock_geometry_r4 as audit
import test_verify


class IntegrationTest(unittest.TestCase):
    def setUp(self):
        base = test_verify.ReceiptTest()
        base.setUp()
        self.addCleanup(base.doCleanups)
        self.root = base.folder
        self.lock = base.lock_path
        self.lock_sha = base.write()
        self.fixture = base.fixture
        self.brackets, self.events, self.callbacks = [], [], []
        for tick in range(10, 31):
            start = tick * 100
            old, new = (tick - 1) / 10, tick / 10
            first_callback = len(self.callbacks)
            if tick > 10:
                self.callbacks.append(self.callbacks[-1])
            current = self.wire(tick * 100_000_000)
            self.callbacks.extend([current, current])
            snapshots = [
                self.snapshot(tick - 1, old, start, False),
                self.snapshot(tick - 1, old, start + 10, True),
                self.snapshot(tick, new, start + 20, True, graph_tick=tick - 1),
                self.snapshot(tick, new, start + 30, False),
                self.snapshot(tick, new, start + 40, False),
            ]
            self.brackets.append(dict(zip(audit.BOUNDARIES, snapshots, strict=True)) | {
                "tick": tick, "callback_start": first_callback, "callback_end": len(self.callbacks),
                "render_settings": {
                    "delta_time": 0, "rt_subframes": 1, "pause_timeline": True, "wait_for_render": True,
                },
            })
            self.events.append({"sequence": tick, "valid": True, "dt_s": .1, "monotonic_ns": start + 15})
        for name, distance, tick in (("control-5", 5, 1), ("control-15", 15, 2),
                                     ("issue", 10, 10), ("target", 10, 30)):
            folder = self.root / name
            folder.mkdir()
            ref = [tick + 100, 30]
            self.write(f"{name}/frame.json", {
                "frame_association": {"source": "replicator_writer_reference_time",
                                      "depth_reference": ref, "instance_reference": ref,
                                      "rendering_time_s": tick / 10},
                "width": 33, "height": 25, "rendering_time_s": tick / 10,
                "intrinsics_native": [[20, 0, 16.5], [0, 20, 12.5]],
                "camera_prim": self.fixture["camera_prim"], "render_product": "/Render/Test",
                "depth_annotator": "distance_to_image_plane",
                "camera_local_to_world_usd": [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 1, 1]],
                "id_to_labels": {"1": self.fixture["target_prim"]},
            })
            self.write(f"{name}/survey.json", {
                "simulation_clock_ns": tick * 100_000_000, "renderable_prims": [self.fixture["target_prim"]],
                "vertices_m": [[-2, distance, -1], [2, distance, -1], [2, distance, 3], [-2, distance, 3]],
            })
            (folder / "depth.f32le").write_bytes(struct.pack("<f", distance) * (33 * 25))
            (folder / "instances.u32le").write_bytes(struct.pack("<I", 1) * (33 * 25))
            if name in ("issue", "target"):
                self.brackets[tick - 10]["frame"] = {
                    "previous_reference": [tick + 99, 30], "reference": ref,
                    "resolved_sim_time_s": tick / 10, "render_product": "/Render/Test",
                }
                published = base.receipt[name]["tf"]
                self.write(f"{name}/tf.json", {
                    **published, **published["pose"], "published": published,
                    "requested_stamp_ns": published["stamp_ns"],
                })

    @staticmethod
    def wire(stamp):
        sec, ns = divmod(stamp, audit.NS)
        return {"sec": sec, "nanosec": ns}

    @staticmethod
    def snapshot(count, time, host_time, playing, graph_tick=None):
        if graph_tick is None:
            graph_tick = count
        return {
            "native_count": count, "world_count": count, "manager_count": count, "invalid_count": 0,
            "monotonic_ns": host_time, "playing": playing, "native_time_s": time, "native_monotonic_s": time,
            "clock": {"graph": {"exists": True, "enabled": True,
                                "counts": dict.fromkeys(("Tick", "Time", "Publish"), graph_tick),
                                "ports": dict.fromkeys(("Time.outputs:simulationTime",
                                                        "Publish.inputs:timeStamp"), time)},
                      "dds": {"publishers": [{"type": "rosgraph_msgs/msg/Clock",
                                              "gid": [1], "compatibility": "OK"}]}},
        }

    def write(self, name, content):
        (self.root / name).write_bytes(audit.receipt.canonical(content))

    def seal(self):
        for name, content in (("brackets.json", self.brackets), ("physics-post-steps.json", self.events),
                              ("clock-raw.json", self.callbacks)):
            self.write(name, content)
        self.write("manifest.json", {name: {"path": name, "sha256": audit.receipt.digest((self.root / name).read_bytes())}
                                     for name in audit.EVIDENCE})
        return audit.receipt.digest((self.root / "manifest.json").read_bytes())

    def verify(self, pin=None):
        return audit.verify_bundle(self.root / "manifest.json", pin or self.seal(),
                                   self.lock, self.lock_sha, synthetic=True)

    def test_association_and_adapter_binding_with_duplicate_and_prior_callbacks(self):
        result = self.verify()
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(result["issue_binding"]["issue_ns"], 1_000_000_000)
        self.assertEqual(result["issue_binding"]["geometry"]["source_m"], [10, 0, 0])
        self.assertEqual(result["target_ns"], 3_000_000_000)

    def test_stale_only_and_backward_callbacks(self):
        first, last = (self.brackets[1][key] for key in ("callback_start", "callback_end"))
        original = self.callbacks[first:last]
        self.callbacks[first:last] = [self.wire(1_000_000_000)] * 3
        with self.assertRaisesRegex(ValueError, "NO_MATCHING_CLOCK_CALLBACK"):
            self.verify()
        self.callbacks[first:last] = original[::-1]
        with self.assertRaisesRegex(ValueError, "INVALID_CLOCK_DATA"):
            self.verify()

    def test_missing_or_contradictory_event(self):
        event = self.events.pop()
        with self.assertRaisesRegex(ValueError, "incomplete physics"):
            self.verify()
        self.events.append(event | {"sequence": 29})
        with self.assertRaisesRegex(ValueError, "does not match the explicit step"):
            self.verify()

    def test_different_instance_reference(self):
        name = "issue/frame.json"
        frame = audit.receipt.read_json(self.root / name)
        frame["frame_association"]["instance_reference"] = [999, 30]
        self.write(name, frame)
        with self.assertRaisesRegex(ValueError, "fresh render reference"):
            self.verify()

    def test_fresh_pair_from_wrong_native_time(self):
        self.brackets[0]["frame"]["resolved_sim_time_s"] = 1.1
        with self.assertRaisesRegex(ValueError, "different simulation time"):
            self.verify()

    def test_bridge_must_publish_truncated_native_timestamp(self):
        self.callbacks[:2] = [self.wire(1_000_000_001)] * 2
        with self.assertRaisesRegex(ValueError, "UNEXPECTED_CLOCK_TIMESTAMP"):
            self.verify()

    def test_missing_or_incorrect_tf(self):
        name = "issue/tf.json"
        original = audit.receipt.read_json(self.root / name)
        for key in ("requested_stamp_ns", "stamp_ns", "origin_m"):
            with self.subTest(field=key):
                tf = deepcopy(original)
                if key == "requested_stamp_ns":
                    del tf[key]
                    error = KeyError
                elif key == "stamp_ns":
                    tf[key] += 1
                    error = ValueError
                else:
                    tf[key][0] = 1
                    error = ValueError
                self.write(name, tf)
                with self.assertRaises(error):
                    self.verify()

    def test_unexpected_step_during_render_or_poll(self):
        for boundary in ("after_render", "after_poll"):
            snapshot = self.brackets[0][boundary]
            snapshot["native_count"] += 1
            with self.assertRaisesRegex(ValueError, "PHYSICS_COUNTER_DISAGREEMENT"):
                self.verify()
            snapshot["native_count"] -= 1

    def test_nonexact_endpoints_with_valid_clock_mapping(self):
        self.change_epoch(-1, 3.000000002)
        with self.assertRaisesRegex(ValueError, "not exactly two seconds"):
            self.verify()

    def test_exact_endpoints_do_not_excuse_bad_intermediate_cadence(self):
        self.change_epoch(1, 1.100000002)
        with self.assertRaisesRegex(ValueError, "frozen cadence"):
            self.verify()

    def change_epoch(self, index, native_time):
        bracket = self.brackets[index]
        snapshots = [bracket[key] for key in ("after_step", "after_render", "after_poll")]
        end = bracket["callback_end"]
        sample = self.wire(int(native_time * audit.NS))
        self.callbacks[end - 2:end] = [sample, sample]
        if index >= 0 and index + 1 < len(self.brackets):
            following = self.brackets[index + 1]
            snapshots.extend(following[key] for key in ("before_resume", "before_step"))
            self.callbacks[end] = sample
        for row in snapshots:
            row["native_time_s"] = row["native_monotonic_s"] = native_time
        for row in snapshots[1:3]:
            row["clock"]["graph"]["ports"] = dict.fromkeys(row["clock"]["graph"]["ports"], native_time)

    def test_missing_or_corrupt_evidence(self):
        pin = self.seal()
        path = self.root / "issue/depth.f32le"
        path.write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            self.verify(pin)
        path.unlink()
        with self.assertRaisesRegex(ValueError, "must exist inside bundle"):
            self.verify(pin)
