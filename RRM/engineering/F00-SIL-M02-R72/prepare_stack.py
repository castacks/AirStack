"""Derive the R72 single-domain stack from the retained R70 launch directory."""
import argparse
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET


INPUTS = {
    "stack.launch.xml": "5e32c0437b9225a40b84df2b479b4d4528993384efbbe195be12a66e8aa6aeef",
    "f00_m04b.launch.xml": "3fa1070b37d7fb684142457ad5429b6953418a76a3015350845945e7b7176efe",
}
REMOVE = {
    "$(find-pkg-share drone_safety_monitor)/launch/drone_safety_monitor.launch.xml",
    "$(find-pkg-share autonomy_bringup)/launch/interpolate_dds_router.launch.py",
    "$(find-pkg-share coordination_bringup)/launch/gossip.launch.xml",
}


def prepare(source: Path, output: Path) -> None:
    files = {name: (source / name).read_bytes() for name in INPUTS}
    for name, digest in INPUTS.items():
        if hashlib.sha256(files[name]).hexdigest() != digest:
            raise ValueError(f"R70 launch identity mismatch: {name}")
    stack = ET.fromstring(files["stack.launch.xml"])
    removed = [
        include for include in stack.findall("include")
        if include.get("file") in REMOVE
    ]
    if len(removed) != len(REMOVE) or {el.get("file") for el in removed} != REMOVE:
        raise ValueError("R70 topology did not resolve to the three reviewed includes")
    for include in removed:
        stack.remove(include)
    ET.indent(stack)
    output.mkdir()  # Refuse an existing destination, including the retained R70 tree.
    (output / "stack.launch.xml").write_bytes(ET.tostring(stack) + b"\n")
    (output / "f00_m04b.launch.xml").write_bytes(files["f00_m04b.launch.xml"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="R70 full_default/launch directory")
    parser.add_argument("output", type=Path, help="new R72 launch directory")
    args = parser.parse_args()
    prepare(args.source, args.output)
