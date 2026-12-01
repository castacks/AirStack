"""Check the shell readiness predicate with offline ROS graph fixtures."""

from pathlib import Path
import subprocess

import pytest

pytestmark = pytest.mark.unit

READY = Path(__file__).resolve().parents[2] / ".airstack/modules/ready.sh"
STATE = "/robot_1/robot_state_publisher"
TRAJECTORY = "/robot_1/trajectory_controller/trajectory_control_node"
MAVROS = "/robot_1/interface/mavros"


@pytest.mark.parametrize(
    ("nodes", "expected"),
    [
        ([STATE, TRAJECTORY, f"{MAVROS}/mavros"], 0),
        ([STATE, TRAJECTORY, MAVROS], 0),
        ([STATE, TRAJECTORY], 1),
        ([STATE, TRAJECTORY, "/robot_2/interface/mavros"], 1),
        ([STATE, TRAJECTORY, f"{MAVROS}_router", f"{MAVROS}/mavros_extra"], 1),
        ([TRAJECTORY, MAVROS], 1),
        ([STATE, MAVROS], 1),
        ([], 1),
    ],
)
def test_ready_nodes(nodes, expected):
    result = subprocess.run(
        [
            "bash", "-c",
            'source "$1"; _ready_ros2_exec() { cat; }; _gate_nodes_ok 1 robot_1 robot',
            "bash", str(READY),
        ],
        input="\n".join(nodes),
        text=True,
        capture_output=True,
        timeout=5,
    )
    assert result.returncode == expected, result.stderr
