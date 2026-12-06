"""Stage the pinned simulator's bin directory into an isolated, trial-local mount."""
import hashlib
import io
import os
from pathlib import Path
import subprocess
import tarfile
import tempfile

IMAGE = "sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf"
BIN = "/isaac-sim/PX4-Autopilot/build/px4_sitl_default/bin"
FILES = {
    "px4": "8382c08cd06e2917e11c3d9bf22f1cd037b3ef8592f7e8caa6355f3e7a41504f",
    "px4-alias.sh": "6d300e9c1d1574eb9ca1aaf76847cc415c44ad2c0ee7f6c23562d3f364c77f0b",
}
LINKS = "d4e583758864e7c928118f3d8925f94239a265988a36de822dd756b0213f401f"


def stage():
    archive = subprocess.check_output([
        "docker", "run", "--rm", "--pull=never", "--runtime=runc", "--network=none",
        "--read-only", "--user", "1234:1234", "--workdir", "/", "--cap-drop=ALL",
        "--security-opt=no-new-privileges", "--entrypoint", "/bin/tar",
        IMAGE, "-C", BIN, "-cf", "-", ".",
    ], timeout=45)
    files = {}
    links = {}
    with tarfile.open(fileobj=io.BytesIO(archive), mode="r:") as tree:
        for member in tree:
            if member.name == "." and member.isdir():
                continue
            name = member.name.removeprefix("./")
            if name != Path(name).name or name in files or name in links:
                raise ValueError(f"invalid or duplicate bin member: {name}")
            if name in FILES and member.isfile():
                with tree.extractfile(member) as stream:
                    files[name] = stream.read()
            elif name.startswith("px4-") and member.issym() and member.linkname == "px4":
                links[name] = member.linkname
            else:
                raise ValueError(f"unexpected bin member: {name}")
    if {name: hashlib.sha256(data).hexdigest() for name, data in files.items()} != FILES:
        raise ValueError("pinned executable or alias mismatch")
    link_inventory = "".join(f"{name}\t{links[name]}\n" for name in sorted(links))
    if len(links) != 88 or hashlib.sha256(link_inventory.encode()).hexdigest() != LINKS:
        raise ValueError("pinned PX4 command symlink inventory mismatch")

    root = Path(tempfile.mkdtemp(prefix="rrm-r79-px4-", dir="/root"))
    destination = root / "bin"
    destination.mkdir()
    for name, data in files.items():
        target = destination / name
        target.write_bytes(data)
        target.chmod(0o755 if name == "px4" else 0o644)
    alias = destination / "px4-alias.sh"
    os.chown(alias, 1234, 1234)
    for name, target in links.items():
        (destination / name).symlink_to(target)
    # Root-owned links/executable cannot be replaced by UID 1234. sed -i
    # can create a sibling temporary file and rename over the UID-owned alias.
    destination.chmod(0o1777)
    print(root)


if __name__ == "__main__":
    stage()
