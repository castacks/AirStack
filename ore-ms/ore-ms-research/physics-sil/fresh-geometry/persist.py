"""Seal evidence and verify every durable export by downloading it and hashing it."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile, ZipInfo

from verify import digest, load, require, verify, write

BOX_ROOT = "ore_ms:ore-ms/ore-ms-research/m11-sil-t13"


def seal(source, bundle):
    manifest = {}
    with ZipFile(bundle, "x") as archive:
        for path in sorted(source.rglob("*")):
            require(not path.is_symlink(), "evidence contains a symbolic link")
            if path.is_file():
                name = path.relative_to(source).as_posix()
                require(name != "SHA256SUMS.txt", "evidence already contains a manifest")
                payload = path.read_bytes()
                archive.writestr(ZipInfo(name), payload)
                manifest[name] = sha256(payload).hexdigest()
        require(manifest, "empty evidence bundle")
        archive.writestr(ZipInfo("SHA256SUMS.txt"),
                         "".join(f"{value}  {name}\n" for name, value in manifest.items()))
    with ZipFile(bundle) as archive:
        require(all(sha256(archive.read(name)).hexdigest() == expected
                    for name, expected in manifest.items()), "local bundle readback differs")


def copy(origin, destination):
    result = subprocess.run(["rclone", "copyto", "--immutable", "--checksum", "--retries", "1",
                             "--contimeout", "10s", "--timeout", "30s", str(origin), str(destination)],
                            capture_output=True, timeout=100, check=False)
    require(result.returncode == 0, f"persistent transfer failed with exit {result.returncode}")


def publish(source, destination, run_id, receipt, status):
    require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", run_id), "invalid run identifier")
    require(not receipt.exists() and not receipt.resolve().is_relative_to(source.resolve()),
            "receipt must be fresh and outside the evidence tree")
    stem = f"{destination.rstrip('/')}/{run_id}"
    with tempfile.TemporaryDirectory(prefix="t13-export-") as temporary:
        scratch = Path(temporary)
        bundle = scratch / "capture.zip"
        seal(source, bundle)
        remote = f"{stem}.zip"
        copy(bundle, remote)
        recovered = scratch / "readback.zip"
        copy(remote, recovered)
        checksum = digest(bundle)
        require(digest(recovered) == checksum, "persistent archive readback mismatch")
        record = {"archive": remote, "sha256": checksum, "size_bytes": bundle.stat().st_size,
                  "status": status, "readback_verified": True}
        marker = scratch / "verified.json"
        write(marker, record)
        copy(marker, f"{stem}.verified.json")
        marker_readback = scratch / "verified-readback.json"
        copy(f"{stem}.verified.json", marker_readback)
        require(digest(marker_readback) == digest(marker), "persistent receipt readback mismatch")
        write(receipt, record)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("run_id")
    parser.add_argument("receipt", type=Path)
    parser.add_argument("--failed-capture", action="store_true")
    args = parser.parse_args()
    if args.failed_capture:
        status, destination = "failed_capture", f"{BOX_ROOT}/failed"
    else:
        worker = load(args.source / "capture" / "acquisition.json")
        host = load(args.source / "host-result.json")
        require(worker == {"status": "three_slots_admitted", "run_id": args.run_id}
                and host["exit_code"] == host["attached_exit_code"] == 0
                and host["exited"] and not host["oom_killed"] and host["restored"],
                "worker completion or host restoration is unverified")
        result = verify(args.source / "capture")
        write(args.source / "score.json", result)
        status, destination = result["verdict"], f"{BOX_ROOT}/capture"
    print(json.dumps(publish(args.source, destination, args.run_id, args.receipt, status), sort_keys=True))


if __name__ == "__main__":
    main()
