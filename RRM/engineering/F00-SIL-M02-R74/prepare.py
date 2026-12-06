"""Generate an R74 launch directory without modifying the retained candidate."""
import argparse
import hashlib
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
R72 = HERE.parent / "F00-SIL-M02-R72"
sys.path.insert(0, str(R72))
from prepare_stack import prepare


INTERFACE_SHA = "d981e3e6f917c5be7a578081feca3f3da4a4e697ed3162ec262a7b815520f5fc"
R72_STACK_SHA = "7efd4ac0a88ae9e19b5e8caa0841056adde0c1896aa28a5797f9f1e72de2f031"
INCLUDE = "$(find-pkg-share interface_bringup)/launch/interface.launch.py"
TARGET = "/root/AirStack/stacks/full_default/launch/interface_r74.launch.py"


def generate(candidate: Path, output: Path):
    interface = (candidate / "m04a/install/interface_bringup/share/interface_bringup/launch/interface.launch.py").read_bytes()
    if hashlib.sha256(interface).hexdigest() != INTERFACE_SHA:
        raise ValueError("sealed M04A interface launch identity mismatch")
    source = interface.decode()
    start = source.index("        handled = False")
    end = source.index("    # --- Position setpoints", start)
    source = source[:start] + (
        "        from interlock import Interlock\n"
        "        actions.extend(Interlock(dependency_gate, robot_interface_node).actions())\n"
        "    else:\n"
        '        raise ValueError("R74 requires M04A deferral")\n\n'
    ) + source[end:]
    compile(source, TARGET, "exec")
    prepare(candidate / "m04a/stacks/full_default/launch", output)
    stack = output / "stack.launch.xml"
    text = stack.read_text()
    if text.count(INCLUDE) != 1 or hashlib.sha256(stack.read_bytes()).hexdigest() != R72_STACK_SHA:
        raise ValueError("unexpected R72 interface include")
    stack.write_text(text.replace(INCLUDE, TARGET))
    derived = (output / "interface_r74.launch.py")
    derived.write_text(source)
    preflight = (R72 / "candidate.sh").read_text()
    preflight = preflight.replace(R72_STACK_SHA, hashlib.sha256(stack.read_bytes()).hexdigest())
    preflight = preflight.replace("\nSUMS\n", (
        f"\n{hashlib.sha256(derived.read_bytes()).hexdigest()}  $launch/interface_r74.launch.py\nSUMS\n"
    ), 1)
    (output / "candidate_r74.sh").write_text(preflight)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    generate(args.candidate, args.output)
