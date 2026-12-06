"""Generate distinct Stage C and sealed Stage D in a fresh launch directory."""
import argparse
import hashlib
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "F00-SIL-M02-R74"))
from prepare import generate as generate_r74

PATH = "/root/AirStack/stacks/full_default/launch"
CONTROLLER = "$(find-pkg-share trajectory_controller)/launch/trajectory_controller.launch.xml"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def generate(candidate: Path, destination: Path):
    with tempfile.TemporaryDirectory() as directory:
        r74 = Path(directory) / "r74"
        generate_r74(candidate, r74)
        sealed = (r74 / "f00_m04b.launch.xml").read_bytes()
        launch = ET.fromstring(sealed)
        args = {item.get("name"): item.get("value") for item in launch.findall("./include/arg")}
        if args != {"interface_defer_until_mavros_ready": "true",
                    "interface_startup_dependency_timeout_s": "180.0"}:
            raise ValueError("M04A wrapper arguments differ")
        if len([node for node in ET.parse(r74 / "stack.launch.xml").findall("include")
                if node.get("file") == CONTROLLER]) != 1:
            raise ValueError("R74 trajectory dependency differs")

        source = (r74 / "interface_r74.launch.py").read_text()
        if source.count("actions.extend(Interlock(dependency_gate, robot_interface_node).actions())") != 1:
            raise ValueError("R74 gate callback changed")
        source = source.replace("from interlock import Interlock", "from stage_interlock import StageInterlock")
        source = source.replace("actions.extend(Interlock(", "actions.extend(StageInterlock(")
        original_bound = "        if not math.isfinite(timeout) or timeout <= 0:"
        if source.count(original_bound) != 1:
            raise ValueError("R74 gate dependency budget guard differs")
        source = source.replace(original_bound, "        if timeout != 180.0:")
        source = source.replace(
            "explicit finite positive interface startup dependency budget required",
            "R81 requires the sealed M04A dependency budget",
        )
        start = source.index("    # --- Position setpoints")
        end = source.index("    # --- Odometry conversion", start)
        source = source[:start] + source[end:]
        compile(source, "interface_r81.launch.py", "exec")

        entry = ET.Element("launch")
        interface = ET.SubElement(entry, "include", file=f"{PATH}/interface_r81.launch.py")
        for name, value in args.items():
            ET.SubElement(interface, "arg", name=name, value=value)
        ET.SubElement(entry, "include", file=CONTROLLER)
        ET.indent(entry)
        files = {
            "f00_m04b.launch.xml": ET.tostring(entry) + b"\n",
            "m04a_release.launch.xml": sealed,
            "interface_r81.launch.py": source.encode(),
            "stack.launch.xml": f'<launch><include file="{PATH}/gate_ticket.launch.py" /></launch>\n'.encode(),
            "gate_ticket.launch.py": (
                "from launch import LaunchDescription\n"
                "from launch.actions import OpaqueFunction\n"
                "from stage_interlock import take_gate\n\n"
                "def generate_launch_description():\n"
                "    return LaunchDescription([OpaqueFunction(function=take_gate)])\n"
            ).encode(),
        }
        preflight = (r74 / "candidate_r74.sh").read_text()
        for name in ("f00_m04b.launch.xml", "stack.launch.xml", "interface_r74.launch.py"):
            line = f"{sha((r74 / name).read_bytes())}  $launch/{name}\n"
            if preflight.count(line) != 1:
                raise ValueError(f"R74 preflight identity record differs for {name}")
            preflight = preflight.replace(line, "")
        checks = "".join(f"{sha(data)}  $launch/{name}\n" for name, data in files.items())
        preflight = preflight.replace("\nSUMS\n", f"\n{checks}SUMS\n", 1)
        files["candidate_r81.sh"] = preflight.encode()
        destination.mkdir()
        for name, data in files.items():
            (destination / name).write_bytes(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    generate(args.candidate, args.destination)
