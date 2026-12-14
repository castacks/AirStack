"""Measure large-object and batched scalar transport using only fixture outputs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import uuid


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def probe(root, project_remote):
    unique = "T75A-transport-probe-" + uuid.uuid4().hex
    remote = project_remote.rstrip("/") + "/" + unique
    with tempfile.TemporaryDirectory(dir=root.parent) as scratch:
        path = Path(scratch)
        outgoing, incoming = path / "out", path / "in"
        outgoing.mkdir()
        for file in sorted(root.glob("checkpoint*.pt")):
            os.link(file, outgoing / file.name)
        frames = sorted(root.glob("frame*.pt"))
        assert len(frames) >= 2
        for index in range(24):
            os.link(frames[index % len(frames)], outgoing / f"frame{index:04}.pt")
        files = {f.name: (f.stat().st_size, digest(f)) for f in outgoing.iterdir()}
        total = sum(size for size, _ in files.values())

        def copy(source, target):
            start = time.monotonic()
            subprocess.run(["rclone", "copy", str(source), str(target), "--transfers", "4",
                            "--checkers", "4", "--tpslimit", "8", "--retries", "1", "--immutable"],
                           check=True, timeout=900)
            return time.monotonic()-start

        upload = copy(outgoing, remote)
        readback = copy(remote, incoming)
        audit = time.monotonic()
        assert {f.name: (f.stat().st_size, digest(f)) for f in incoming.iterdir()} == files
        verification = time.monotonic()-audit
        # Remove only the objects created by this probe from its unique folder.
        for name in files:
            subprocess.run(["rclone", "deletefile", f"{remote}/{name}", "--retries", "1"],
                           check=True, timeout=30)
        subprocess.run(["rclone", "rmdir", remote, "--retries", "1"], check=True, timeout=30)
    return dict(bytes_each_way=total, objects=len(files), fixture_objects=files,
                upload_seconds=upload, readback_seconds=readback, sha256_verify_seconds=verification,
                upload_MBps=total/upload/1e6, verified_readback_MBps=total/(readback+verification)/1e6,
                verified_all_objects=True, probe_folder_removed=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("fixture", type=Path)
    p.add_argument("project_remote")
    p.add_argument("receipt", type=Path)
    args = p.parse_args()
    args.receipt.write_text(json.dumps(probe(args.fixture, args.project_remote), indent=2)+"\n")
