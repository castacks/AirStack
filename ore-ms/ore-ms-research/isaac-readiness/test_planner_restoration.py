import unittest

from check_planner_restoration import summarize


class PlannerRestorationTests(unittest.TestCase):
    def setUp(self):
        self.process = [(45, 1000)] * 3
        self.streams = {
            "foreground": [(100, 2), (200, 7), (300, 11)],
            "background": [(100, 1), (200, 7), (300, 11)],
        }
        self.interfaces = {"navigate": True, "camera_info": True}

    def passed(self):
        return summarize(self.process, self.streams, self.interfaces, 12)["passed"]

    def test_stable_functioning_planner(self):
        self.assertTrue(self.passed())

    def test_process_disappeared_or_reused_pid(self):
        for identity in (None, (45, 1001)):
            with self.subTest(identity=identity):
                self.process[1] = identity
                self.assertFalse(self.passed())

    def test_short_observation(self):
        self.assertFalse(summarize(self.process, self.streams, self.interfaces, 1)["passed"])

    def test_single_process_sample_and_empty_stream_inventory(self):
        self.assertFalse(summarize(self.process[:1], self.streams, self.interfaces, 12)["passed"])
        self.assertFalse(summarize(self.process, {}, self.interfaces, 12)["passed"])

    def test_missing_interfaces(self):
        self.interfaces["navigate"] = False
        self.assertFalse(self.passed())

    def test_missing_duplicate_or_stale_output(self):
        for messages in ([], [(100, 2), (100, 7), (300, 11)], [(100, 1), (200, 4), (300, 8)]):
            with self.subTest(messages=messages):
                self.streams["background"] = messages
                self.assertFalse(self.passed())
