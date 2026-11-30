"""Read-only R37 archive verifier. Does not extract, load, launch or stop anything."""
import hashlib
from pathlib import PurePosixPath
import tarfile

ARCHIVE_SHA256 = "151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5"


def verify(path):
    if hashlib.sha256(path.read_bytes()).hexdigest() != ARCHIVE_SHA256:
        raise ValueError("R37 archive digest mismatch")
    with tarfile.open(path, "r:gz") as archive:
        members = archive.getmembers()
        names = [m.name for m in members]
        if len(names) != len(set(names)):
            raise ValueError("Duplicate archive members")
        for member in members:
            name = PurePosixPath(member.name)
            if name.is_absolute() or ".." in name.parts or not member.isfile():
                raise ValueError("Unsafe archive member")
        checks = archive.extractfile("package/SHA256SUMS").read().decode()
        checked = []
        for line in checks.splitlines():
            if not line.strip():
                continue
            digest, name = line.split(maxsplit=1)
            name = name.lstrip("*")
            payload = archive.extractfile("package/" + name).read()
            if hashlib.sha256(payload).hexdigest() != digest:
                raise ValueError("Member digest mismatch: " + name)
            checked.append(name)
        files = set(names) - {"package/SHA256SUMS"}
        if files != {"package/" + name for name in checked}:
            raise ValueError("Uncovered or repeated checksum entry")
        return {"archive_sha256": ARCHIVE_SHA256, "verified_members": len(checked)}


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.archive), indent=2))
