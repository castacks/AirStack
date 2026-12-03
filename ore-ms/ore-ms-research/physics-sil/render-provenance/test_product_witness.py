"""Offline tests against the staged candidate and frozen T13 synthetic fixtures."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import product_witness
import test_t13
from verify import SLOTS, load, verify, write


TARGET = "/Render/Product"
DISTRACTOR = "/Render/Other"


class ProductCaptureTests(test_t13.CaptureTest):
    def setUp(self):
        super().setUp()
        for name, _ in SLOTS:
            for moment in ("before", "after"):
                path = self.root / name / f"survey-{moment}.json"
                survey = load(path)
                survey["render_products"] = [TARGET, DISTRACTOR]
                write(path, survey)
            path = self.root / name / "frame.json"
            frame = load(path)
            frame["dispatcher_products"] = [DISTRACTOR, TARGET]
            frame["writer_products"] = [
                {"node": f"/Render/Graph/{sensor}", "render_products": [TARGET],
                 "packet_product_keys": ["rp_Product"], "reference": frame["depth_reference"]}
                for sensor in ("Depth", "Instances")
            ]
            event = frame["new_frame_events"][0]
            event["render_product"] = TARGET
            # The other product completes the same frame number in the same step.
            frame["new_frame_events"].insert(0, dict(event, render_product=DISTRACTOR, product_handle=456))
            write(path, frame)

    def edit_frame(self, update):
        path = self.root / "science/frame.json"
        frame = load(path)
        update(frame)
        write(path, frame)

    def test_only_other_product_completed(self):
        self.edit_frame(lambda frame: frame["new_frame_events"].pop())
        with self.assertRaisesRegex(ValueError, "missing or ambiguous completed native frame"):
            verify(self.root, allow_test=True)

    def test_unresolved_event_for_same_frame(self):
        self.edit_frame(lambda frame: frame["new_frame_events"][0].update(render_product=None))
        with self.assertRaisesRegex(ValueError, "unresolved completion event product"):
            verify(self.root, allow_test=True)

    def test_stale_event_time(self):
        self.edit_frame(lambda frame: frame["new_frame_events"][1].update(ns=frame["step_begin_ns"] - 1))
        with self.assertRaisesRegex(ValueError, "wrong native completion event"):
            verify(self.root, allow_test=True)

    def test_wrong_frame_reference(self):
        self.edit_frame(lambda frame: frame.update(instance_reference=[41, 30]))
        with self.assertRaisesRegex(ValueError, "stale or conflicting native frame references"):
            verify(self.root, allow_test=True)

    def test_wrong_writer_product_with_matching_references(self):
        self.edit_frame(lambda frame: frame["writer_products"][1].update(render_products=[DISTRACTOR]))
        with self.assertRaisesRegex(ValueError, "writer attachment or packet metadata"):
            verify(self.root, allow_test=True)

    def test_wrong_writer_packet_key_with_matching_references(self):
        self.edit_frame(lambda frame: frame["writer_products"][0].update(packet_product_keys=["rp_Other"]))
        with self.assertRaisesRegex(ValueError, "writer attachment or packet metadata"):
            verify(self.root, allow_test=True)

    def test_wrong_writer_header_reference(self):
        self.edit_frame(lambda frame: frame["writer_products"][1].update(reference=[41, 30]))
        with self.assertRaisesRegex(ValueError, "writer reference disagrees"):
            verify(self.root, allow_test=True)

    def test_dispatcher_missing_expected_product(self):
        self.edit_frame(lambda frame: frame.update(dispatcher_products=[DISTRACTOR]))
        with self.assertRaisesRegex(ValueError, "dispatcher does not witness"):
            verify(self.root, allow_test=True)

    def test_two_completions_for_same_product_fail(self):
        self.edit_frame(lambda frame: frame["new_frame_events"].append(frame["new_frame_events"][1]))
        with self.assertRaisesRegex(ValueError, "missing or ambiguous completed native frame"):
            verify(self.root, allow_test=True)


class InterfaceTests(unittest.TestCase):
    def test_same_leaf_name_is_ambiguous(self):
        with self.assertRaisesRegex(ValueError, "render product name is ambiguous"):
            product_witness.require_product([TARGET, "/Other/Product"], TARGET)

    def test_expected_product_must_exist(self):
        with self.assertRaisesRegex(ValueError, "expected USD render product is missing"):
            product_witness.require_product([DISTRACTOR], TARGET)

    def test_native_decoder_uses_both_event_arguments(self):
        payload = dict(product_path_handle=123, results=908, swh_frame_number=12, render_status=0, progression=1)
        parser = Mock(return_value=(TARGET,))
        record = product_witness.completion_record(payload, 18, parser)
        parser.assert_called_once_with(123, 908)
        self.assertEqual(record, dict(ns=18, numerator=12, product_handle=123, status=0,
                                      progression=1, render_product=TARGET))
        payload["results"] = 0
        rejected = product_witness.completion_record(payload, 19, parser)
        self.assertIsNone(rejected["render_product"])
        self.assertIn("missing its product handle or result", rejected["decode_error"])
        parser.assert_called_once()

    def test_read_actual_graph_binding_and_packet_header(self):
        attr = Mock()
        attr.get.return_value = [TARGET]
        node = Mock()
        node.get_prim_path.return_value = "/Render/Graph/Depth"
        node.get_attribute.return_value = attr
        writer = SimpleNamespace(get_node=lambda: node, packet={"rp_Product": {}, "reference_time": (12, 30)})
        self.assertEqual(product_witness.writer_receipt(writer), {
            "node": "/Render/Graph/Depth", "render_products": [TARGET],
            "packet_product_keys": ["rp_Product"], "reference": [12, 30],
        })
        node.get_attribute.assert_called_once_with("inputs:renderProducts")


if __name__ == "__main__":
    unittest.main()
