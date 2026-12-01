"""Verify the interface launch arguments using ROS launch without starting nodes."""

import runpy
from pathlib import Path

import pytest

launch = pytest.importorskip("launch")
pytest.importorskip("launch_ros")

pytestmark = pytest.mark.unit

LAUNCH_FILE = (
    Path(__file__).resolve().parents[2]
    / "robot/ros_ws/src/interface/interface_bringup/launch/interface.launch.py"
)


@pytest.mark.parametrize(
    ("version", "namespace"),
    [("2.14.0", "mavros"), ("2.15.0", ""), ("2.15.1", ""), ("2.16.0", "")],
)
def test_mavros_namespace(monkeypatch, tmp_path, version, namespace):
    interface = runpy.run_path(str(LAUNCH_FILE))
    (tmp_path / "package.xml").write_text(f"<package><version>{version}</version></package>")
    monkeypatch.setattr(interface["FindPackageShare"], "perform", lambda self, context: str(tmp_path))
    monkeypatch.setenv("SIM_TYPE", "isaacsim")
    monkeypatch.setenv("FCU_URL", "udp://:14541@172.31.0.200:14581")
    monkeypatch.setenv("TGT_SYSTEM", "2")

    actions = interface["launch_setup"](launch.LaunchContext())
    (include,) = [
        action for action in actions[0].get_sub_entities()
        if isinstance(action, interface["IncludeLaunchDescription"])
    ]
    assert dict(include.launch_arguments) == {
        "fcu_url": "udp://:14541@172.31.0.200:14581",
        "tgt_system": "2",
        "namespace": namespace,
    }


def test_simple_sim_does_not_resolve_mavros(monkeypatch):
    interface = runpy.run_path(str(LAUNCH_FILE))
    monkeypatch.setenv("SIM_TYPE", "simple")

    def unexpected_lookup(self, context):
        pytest.fail("Simple sim must not look up the MAVROS package")

    monkeypatch.setattr(interface["FindPackageShare"], "perform", unexpected_lookup)
    actions = interface["launch_setup"](launch.LaunchContext())
    assert all(isinstance(action, interface["Node"]) for action in actions)
