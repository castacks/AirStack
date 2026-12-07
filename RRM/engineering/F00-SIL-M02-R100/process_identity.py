"""Classify actual executable and interpreter targets for the EXP-002 observer."""
from pathlib import PurePosixPath
import re


_PROHIBITED = re.compile(
    r"(?:px4|mavros(?:_node)?|ros2(?:cli)?|roslaunch|component_container\w*"
    r"|robot_interface_node|robot_state_publisher|trajectory_controller(?:_node)?"
    r"|\w*native_guard(?:_node)?)(?:\.py)?",
    re.IGNORECASE,
)
_PYTHON = re.compile(r"python(?:[0-9]+(?:\.[0-9]+)*)?")


def prohibited_process(executable, argv):
    """Use argv[0] and the Python target, never an arbitrary argument."""
    executable_name = PurePosixPath(executable.removesuffix(" (deleted)")).name
    argv_name = PurePosixPath(argv[0]).name if argv else ""
    if any(_PROHIBITED.fullmatch(name) for name in (executable_name, argv_name)):
        return True
    if not (_PYTHON.fullmatch(executable_name) or _PYTHON.fullmatch(argv_name)):
        return False
    args = iter(argv[1:])
    for argument in args:
        if argument in ("-c", "-"):
            return False
        if argument == "-m":
            return bool(_PROHIBITED.fullmatch(next(args, "")))
        if argument in ("-W", "-X"):
            next(args, None)
        elif not argument.startswith("-"):
            return bool(_PROHIBITED.fullmatch(PurePosixPath(argument).name))
    return False
