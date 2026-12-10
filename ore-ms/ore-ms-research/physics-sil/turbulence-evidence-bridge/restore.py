"""Restore only the exact T49 objects bound by the T64 lock."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import file_digest, sha256
import json
from pathlib import Path
import shutil
from urllib.request import urlopen

HERE = Path(__file__).resolve().parent
MANIFEST = HERE.parent / "public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json"
LOCK = json.loads((HERE / "protocol.json").read_text())


def verify(path, item):
    if path.stat().st_size != item["bytes"]:
        raise ValueError(f"incorrect object length {path.name}")
    with path.open("rb") as reader:
        if file_digest(reader, "sha256").hexdigest() != item["sha256"]:
            raise ValueError(f"incorrect object hash {path.name}")


def restore(dest, retained):
    data = MANIFEST.read_bytes()
    if sha256(data).hexdigest() != LOCK["tide_manifest_sha256"]:
        raise ValueError("T49 manifest identity changed")
    source = json.loads(data)["sources"]["tide"]
    items = source["source_metadata"] + source["acquired_cubes"]
    if [[i["seed"], i["frame_index"]] for i in source["acquired_cubes"]] != LOCK["roster_seed_frame"]:
        raise ValueError("wrong TIDE roster")
    dest.mkdir(parents=True, exist_ok=True)

    def copy(item):
        name = item["local_path"]
        target = dest / name
        if target.exists():
            verify(target, item)
            location = "already verified in T64 cache"
        else:
            temporary = dest / (name + ".partial")
            original = retained / name
            if original.is_file():
                verify(original, item)
                shutil.copyfile(original, temporary)
                location = "retained T49 original"
            else:
                with urlopen(item["source_url"], timeout=60) as reader, temporary.open("xb") as writer:
                    shutil.copyfileobj(reader, writer, length=1024 * 1024)
                location = "exact original version at T49 origin"
            verify(temporary, item)
            temporary.rename(target)
        return {**{k: item[k] for k in ("local_path", "bytes", "sha256", "source_url")},
                "restored_from": location}

    with ThreadPoolExecutor(max_workers=3) as pool:
        entries = list(pool.map(copy, items))
    (dest / "restoration.json").write_text(json.dumps(entries, indent=2) + "\n")
    print(f"Verified {len(entries)} T49 objects, {sum(i['bytes'] for i in entries):,} bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--retained", type=Path, default=Path("/root/ore-ms-artifacts/t49"))
    args = parser.parse_args()
    restore(args.destination, args.retained)
