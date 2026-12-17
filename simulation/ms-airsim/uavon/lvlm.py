"""Run the upstream InternVL3 node with a per-process GPU and pinned model."""

import rclpy
from internvl3 import LVLMNode


class PinnedLVLM(LVLMNode):
    def split_model(self, name):
        self.model_path = "/models/internvl"
        return {"": 0}


rclpy.init(args=[])
node = PinnedLVLM()
node.last_call = node.get_clock().now() - node.interval
rclpy.spin(node)
