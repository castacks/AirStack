"""Initial-process prefix adapter for future PD release ONLY; never run live in R43.

Uses the unmodified R37 planner and SDK verifier. Has no signal, Docker, ROS
service, background thread or retry path. Private snapshots must never be committed.
"""
import argparse
import base64
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import socket
import time

PROTECTED_WORKFLOW = "731047909eaa4a4c97f9d98b432c4248"
PROTECTED_DAEMON = "f833df17-2661-4dae-bbea-38b6be1550d0"
PROTECTED_ROBOT = "94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de"
HELPER_SHA = "918a878f36edf02e9ce148e6b469efe2d6caac97a574abab45746ea41c0ab3c9"
FILTER = r"^(mavros_node|robot_interface_node)$"


def validate_binding(binding, hostname):
    # This operator record is a required gate, not proof of authorization/isolation.
    if binding.get("pd_release") is not True or binding.get("isolated_preflight") is not True:
        raise ValueError("UNRELEASED_OR_UNVERIFIED")
    for key in ("workflow_uuid", "daemon_id", "robot_id", "robot_hostname"):
        if not binding.get(key):
            raise ValueError("UNBOUND_TARGET")
    if binding["workflow_uuid"] == PROTECTED_WORKFLOW or binding["daemon_id"] == PROTECTED_DAEMON:
        raise ValueError("PROTECTED_R40")
    if binding["robot_id"] == PROTECTED_ROBOT or hostname == PROTECTED_ROBOT[:12]:
        raise ValueError("PROTECTED_R40")
    if hostname != binding["robot_hostname"]:
        raise ValueError("WRONG_ROBOT")


def load_helper(prefix):
    path = prefix / "tools/component.py"
    if hashlib.sha256(path.read_bytes()).hexdigest() != HELPER_SHA:
        raise ValueError("UNREVIEWED_HELPER")
    spec = importlib.util.spec_from_file_location("r37_component", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_plan(helper, argv, environment, cwd, prefix, run, anchor, now):
    if not 0 <= now - anchor < 8_000_000_000:
        raise ValueError("CAPTURE_WINDOW_NOT_CURRENT")
    roles = {v: k for k, v in helper.ALLOWED.items()}
    if not argv or argv[0] not in roles:
        raise ValueError("UNEXPECTED_EXECUTABLE")
    snapshot = {"role": roles[argv[0]], "argv": list(argv),
                "environment": dict(environment), "cwd": cwd}
    return snapshot, helper.plan(snapshot, prefix, run, anchor)


def ensure_no_instance(executable):
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            argv = (proc / 'cmdline').read_bytes().split(b'\0')
        except (FileNotFoundError, ProcessLookupError):
            continue
        if argv and argv[0].decode(errors='replace') == executable:
            raise ValueError('CONFLICTING_INSTANCE')


def parameter_snapshot(argv):
    names = [argv[i + 1] for i, arg in enumerate(argv[:-1]) if arg == '--params-file']
    names += [arg.split('=', 1)[1] for arg in argv if arg.startswith('--params-file=')]
    if len(names) > 8:
        raise ValueError('PARAMETER_SNAPSHOT_LIMIT')
    result = {}
    for name in names:
        with Path(name).open('rb') as stream:
            data = stream.read(1_048_577)
        if len(data) > 1_048_576:
            raise ValueError('PARAMETER_SNAPSHOT_LIMIT')
        result[name] = {'sha256': hashlib.sha256(data).hexdigest(),
                        'base64': base64.b64encode(data).decode()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binding", type=Path, required=True)
    parser.add_argument("--prefix", type=Path, required=True)
    parser.add_argument("--private", type=Path, required=True)
    parser.add_argument("--run", required=True)
    parser.add_argument("--anchor", type=int, required=True)
    parser.add_argument("argv", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    binding = json.loads(args.binding.read_text())
    validate_binding(binding, socket.gethostname())
    prefix = args.prefix.resolve()
    helper = load_helper(prefix)
    helper.verify_package(prefix)
    argv = args.argv[1:] if args.argv[:1] == ["--"] else args.argv
    snapshot, plan = make_plan(helper, argv, os.environ, os.getcwd(), prefix,
                               args.run, args.anchor, time.monotonic_ns())
    # Original SDK/executable/plugin identity must match the recorded baseline.
    if helper.sha(argv[0]) != binding.get("original_executable_sha256", {}).get(snapshot["role"]):
        raise ValueError("ORIGINAL_EXECUTABLE_CHANGED")
    if helper.sha(helper.ORIGINAL_PLUGIN) != binding.get("original_plugin_sha256"):
        raise ValueError("ORIGINAL_PLUGIN_CHANGED")
    ensure_no_instance(argv[0])
    if not args.private.is_dir() or args.private.is_symlink() or args.private.stat().st_mode & 0o077:
        raise ValueError("PRIVATE_SNAPSHOT_DIRECTORY_REQUIRED")
    snapshot['executable_sha256'] = helper.sha(argv[0])
    snapshot['original_plugin_sha256'] = helper.sha(helper.ORIGINAL_PLUGIN)
    snapshot['params'] = parameter_snapshot(argv)
    helper.private_write(args.private / (snapshot["role"] + "-initial.json"), snapshot)
    # Atomic O_EXCL private snapshot prevents reuse of a role/run after failure.
    if not 0 <= time.monotonic_ns() - args.anchor < 8_000_000_000:
        raise ValueError("CAPTURE_WINDOW_EXPIRED_BEFORE_EXEC")
    os.execve(plan["argv"][0], plan["argv"], plan["environment"])


if __name__ == "__main__":
    main()
