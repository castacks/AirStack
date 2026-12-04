"""Accept one approved packet on stdin with no filesystem access."""
import ctypes
import errno
from hashlib import sha256
import json
import os
import platform
import sys
from time import CLOCK_MONOTONIC, clock_gettime_ns


def restrict_filesystem():
    # Linux x86-64 Landlock ABI 3 adds truncate. An empty ruleset denies all
    # handled operations. No file descriptors other than the pipes are passed.
    if platform.machine() != "x86_64":
        raise RuntimeError("the sealed consumer requires Linux x86-64")
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.syscall(444, 0, 0, 1) < 3:
        raise RuntimeError(f"Landlock ABI 3 required (errno {ctypes.get_errno()})")
    rights = ctypes.c_uint64((1 << 15) - 1)
    ruleset = libc.syscall(444, ctypes.byref(rights), ctypes.sizeof(rights), 0)
    if ruleset < 0:
        raise OSError(ctypes.get_errno(), "landlock_create_ruleset")
    try:
        if libc.prctl(38, 1, 0, 0, 0) or libc.syscall(446, ruleset, 0):
            raise OSError(ctypes.get_errno(), "landlock_restrict_self")
    finally:
        os.close(ruleset)


def main(protected_fixture):
    with open("/proc/sys/kernel/random/boot_id", encoding="ascii") as boot:
        epoch = sha256(f"{boot.read().strip()}/{os.readlink('/proc/self/ns/time')}".encode()).hexdigest()
    restrict_filesystem()
    packet = sys.stdin.buffer.read(65537)
    arrival = clock_gettime_ns(CLOCK_MONOTONIC)
    if not packet or len(packet) > 65536:
        raise ValueError("invalid consumer packet size")
    issue = json.loads(packet)
    if issue["schema"] != "ore-ms-t37-palm-issue-v1" or set(issue) != {"schema", "header", "fields"}:
        raise ValueError("invalid consumer packet contract")
    ordinal = issue["header"]["ordinal"]
    if ordinal not in (0, 1, 2) or set(issue["fields"]) != {"s_yz", "u_yz", "v_yz", "w_yz"}:
        raise ValueError("invalid issue input")
    denied = False
    if ordinal == 0:
        try:
            with open(protected_fixture, "rb"):
                raise RuntimeError("premature access to the reference file succeeded")
        except PermissionError as error:
            if error.errno not in (errno.EACCES, errno.EPERM):
                raise
            denied = True
    accepted = {
        "ordinal": ordinal,
        "issue_sealed": ordinal < 2,
        "observed_header": issue["header"],
        "observed_fields": issue["fields"],
        "payload_hex": packet.hex(),
        "payload_sha256": sha256(packet).hexdigest(),
        "epoch_sha256": epoch,
        "pid": os.getpid(),
        "arrival_ns": arrival,
        "sealed_ns": clock_gettime_ns(CLOCK_MONOTONIC),
        "premature_target_access_denied": denied,
    }
    print(json.dumps(accepted, sort_keys=True, allow_nan=False), flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
