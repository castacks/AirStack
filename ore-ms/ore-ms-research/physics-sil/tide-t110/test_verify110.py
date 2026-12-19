"""Numerical clock reconstruction and retained geometry smoke tests."""
from unittest import TestCase

from verify110 import conversion, retained_wire


class ClockTests(TestCase):
    def test_native_single_step_bias_is_cumulative(self):
        receipt = conversion(.10000000149011612,13)
        self.assertEqual(receipt["binary32_bits"],"3dcccccd")
        self.assertAlmostEqual(receipt["per_step_bias_ns"],1.4901161193847656)
        self.assertEqual(set(receipt["predicted_intervals_ns"]),{100000001,100000002})
        self.assertAlmostEqual(receipt["predicted_20_step_native_bias_ns"],29.802322387695312)
        self.assertEqual(receipt["predicted_horizon_ns"],2000000030)

    def test_retained_raw_ros_delivery(self):
        evidence = retained_wire()
        self.assertEqual(evidence["historical_direct_ros_callbacks_verified"],12)
        self.assertEqual(evidence["historical_r4_tick_11_ns"]-evidence["historical_r4_tick_10_ns"],100000001)
