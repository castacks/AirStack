from copy import deepcopy
import unittest

from audit import CAMERA, NAMES, SENSORS, SIZE, STAGE_SHA256, audit_products, negative_controls


class AssociationTest(unittest.TestCase):
    def setUp(self):
        self.paths = [f"/Render/{name}" for name in NAMES]
        self.config = dict(stage_sha256=STAGE_SHA256, camera=CAMERA, resolution=SIZE,
                           render_products=self.paths,
                           products=[dict(path=path, name=name, valid=True, is_render_product=True,
                                          camera=CAMERA, resolution=SIZE) for path, name in zip(self.paths, NAMES)])
        self.scene = dict(root_layer_equal=True, geometry_before={}, geometry_after={},
                          stage_sha256=STAGE_SHA256, steps=2)
        self.steps = [self.step(10, 20, 7447), self.step(20, 40, 7448)]

    def step(self, begin, end, number):
        events, packets = [], []
        for index, product in enumerate(self.paths):
            handle = index + 1
            events.append(dict(decoded=dict(render_product=product, product_handle=handle, numerator=number,
                                             ns=begin + 1, status=0, progression=1),
                               raw=dict(product_path_handle=handle, swh_frame_number=number, results=1,
                                        render_status=0, progression=1)))
            key = "rp_" + NAMES[index]
            for sensor in SENSORS:
                packets.append(dict(intended_product=product, sensor=sensor, arrival_ns=begin + 2,
                                    payload=dict(status="valid", reference=[number, 30]),
                                    metadata={key: dict(camera=CAMERA, resolution=SIZE)},
                                    receipt=dict(node=f"/Graph/{NAMES[index]}_{sensor}", render_products=[product],
                                                 packet_product_keys=[key], reference=[number, 30])))
        return dict(begin_ns=begin, end_ns=end, events=events, packets=packets, callback_errors=[],
                    dispatcher=[dict(ns=end, paths=self.paths, reference=[number, 30])])

    def test_shared_reference_is_admitted_only_with_distinct_product_witnesses(self):
        result = audit_products(self.config, self.steps, self.scene)
        self.assertEqual([row["product_handle"] for row in result.values()], [1, 2])
        controls = negative_controls(self.config, self.steps, self.scene)
        self.assertEqual(len(controls), 6)
        self.assertTrue(all(case["rejected"] for case in controls.values()))

    def test_missing_dispatcher_identity_cannot_be_inferred_from_packets(self):
        self.steps[1]["dispatcher"][0]["paths"] = self.paths[:1]
        with self.assertRaisesRegex(ValueError, "dispatcher did not witness the product"):
            audit_products(self.config, self.steps, self.scene)

    def test_geometry_edit_invalidates_qualification(self):
        self.scene["geometry_after"] = {"changed": True}
        with self.assertRaisesRegex(ValueError, "frozen static scene changed"):
            audit_products(self.config, self.steps, self.scene)

    def test_earlier_completion_in_same_step_can_establish_watermark(self):
        earlier = self.steps[0]["events"].pop()
        later = self.steps[1]["events"][1]
        earlier["decoded"]["ns"] = later["decoded"]["ns"]
        later["decoded"]["ns"] += 1
        self.steps[1]["events"].append(earlier)
        qualification = audit_products(self.config, self.steps, self.scene)
        self.assertEqual(qualification[self.paths[1]]["previous_native_numerator"], 7447)
        self.steps[1]["events"].pop()
        with self.assertRaisesRegex(ValueError, "missing watermark or stale frame reference"):
            audit_products(self.config, self.steps, self.scene)

    def test_higher_earlier_reference_is_stale(self):
        earlier = deepcopy(self.steps[0]["events"][0])
        earlier["decoded"]["numerator"] = earlier["raw"]["swh_frame_number"] = 7449
        self.steps[0]["events"].append(earlier)
        with self.assertRaisesRegex(ValueError, "missing watermark or stale frame reference"):
            audit_products(self.config, self.steps, self.scene)


if __name__ == "__main__":
    unittest.main()
