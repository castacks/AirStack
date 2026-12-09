"""Install a packaged AirStack environment from the public Nucleus folder."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import ctypes
from hashlib import sha256
from importlib import import_module
import json
import math
import os
from shutil import which
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from urllib.parse import quote, unquote
from urllib.request import urlopen

NUCLEUS = "omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/airsim"
SDK_URL = ("https://d4i3qtqj3r0z5.cloudfront.net/"
           "omni_client_library.manylinux_2_35_x86_64@2.72.1.7z")
SDK_SHA256 = "f059d02862e0fd2f44e4548656d05030b09681520606124ceb9af74b627e81c8"
LAUNCHER = Path("AirStackScenes.sh")
BINARY = Path("AirStackScenes/Binaries/Linux/AirStackScenes")
PAKS = Path("AirStackScenes/Content/Paks")
MANIFEST = Path("Manifest_NonUFSFiles_Linux.txt")
REQUIRED = (LAUNCHER, BINARY, MANIFEST, PAKS / "global.ucas", PAKS / "global.utoc",
            *(PAKS / f"AirStackScenes-Linux.{ext}" for ext in ("pak", "ucas", "utoc")))


def load_client(cache):
    release = cache / "release"
    if not (release / "libomniclient.so").is_file():
        extractor = which("7z")
        if extractor is None:
            raise RuntimeError("7z is required to install the Omniverse client")
        cache.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=cache.parent) as directory:
            work = Path(directory)
            archive = work / "client.7z"
            digest = sha256()
            print("Downloading NVIDIA Omniverse Client Library", flush=True)
            with urlopen(SDK_URL, timeout=60) as response, archive.open("wb") as output:
                for block in iter(lambda: response.read(1024 * 1024), b""):
                    digest.update(block)
                    output.write(block)
            if digest.hexdigest() != SDK_SHA256:
                raise RuntimeError("NVIDIA client archive checksum mismatch")
            unpacked = work / "sdk"
            subprocess.run([extractor, "x", "-y", f"-o{unpacked}", str(archive), "release/*"],
                           check=True, stdout=subprocess.DEVNULL)
            try:
                unpacked.rename(cache)
            except OSError:
                if not (release / "libomniclient.so").is_file():
                    raise
    os.environ["OMNICLIENT_NO_BROWSER"] = "1"
    for library in ("libomniverse_connection.so", "libomniclient.so"):
        ctypes.CDLL(str(release / library), mode=ctypes.RTLD_GLOBAL)
    sys.path.insert(0, str(release / "bindings-python"))
    client = import_module("omni.client")
    client.set_log_level(client.LogLevel.WARNING)
    return client


def spawn_origin(package):
    metadata = json.loads((package / "raven-scene.json").read_text())
    x, y, z = metadata["spawn_xyz_m"]
    if not all(type(v) in (float, int) and math.isfinite(v) for v in (x, y, z)):
        raise ValueError("Invalid package spawn position")
    return f"{x},{-y},{-z}"


def installed(package):
    try:
        if not all((package / path).is_file() and (package / path).stat().st_size
                   for path in REQUIRED):
            return False
        files = [Path(line.split("\t", 1)[0]) for line in
                 (package / MANIFEST).read_text().splitlines() if line]
        if not files or not all(not path.is_absolute() and ".." not in path.parts
                                and (package / path).is_file() for path in files):
            return False
        spawn_origin(package)
        return True
    except (OSError, ValueError, KeyError, TypeError):
        return False


def walk(client, url, target):
    result, entries = client.list(url + "/")
    if result != client.Result.OK:
        raise RuntimeError(f"Could not list {url} ({result})")
    for entry in entries:
        name = unquote(entry.relative_path)
        if not name or name in (".", "..") or any(c in name for c in ("/", "\\", "\0")):
            raise RuntimeError(f"Invalid package entry {entry.relative_path!r}")
        if name == ".thumbs":
            continue
        child = f"{url}/{quote(name, safe='')}"
        if int(entry.flags) & int(client.ItemFlags.CAN_HAVE_CHILDREN):
            yield from walk(client, child, target / name)
        else:
            yield child, target / name, entry.size


def install(destination, cache):
    if installed(destination):
        for path in (LAUNCHER, BINARY):
            if not os.access(destination / path, os.X_OK):
                (destination / path).chmod(0o755)
        return
    if destination.exists() or destination.is_symlink():
        raise RuntimeError(f"Incomplete environment at {destination}; move it aside to download a fresh copy")
    client = load_client(cache)
    auth = client.register_authentication_callback(lambda _: ("guest", "guest"))
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent, prefix=".download-") as work:
        staging = Path(work) / "package"
        url = f"{NUCLEUS}/{quote(destination.name, safe='')}"
        transfers = list(walk(client, url, staging))
        paths = {path.relative_to(staging) for _, path, _ in transfers}
        if not set(REQUIRED).issubset(paths) or Path("raven-scene.json") not in paths:
            raise RuntimeError(f"{destination.name} is incomplete on Nucleus")
        print(f"Downloading {destination.name} from AirLab Nucleus", flush=True)

        def copy(task):
            source, path, size = task
            path.parent.mkdir(parents=True, exist_ok=True)
            for _ in range(2):
                result = client.copy_file(source, path.as_uri(), client.CopyBehavior.OVERWRITE)
                if result == client.Result.OK and path.is_file() and path.stat().st_size == size:
                    return
            raise RuntimeError(f"Could not download {source} ({result})")

        with ThreadPoolExecutor(max_workers=6) as workers:
            for _ in workers.map(copy, transfers):
                pass
        if not installed(staging):
            raise RuntimeError(f"{destination.name} is incomplete on Nucleus")
        for path in (LAUNCHER, BINARY):
            (staging / path).chmod(0o755)
        try:
            staging.rename(destination)
        except OSError:
            if not installed(destination):
                raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("--cache", type=Path)
    parser.add_argument("--origin", action="store_true")
    args = parser.parse_args()
    try:
        if args.origin:
            print(spawn_origin(args.package))
        else:
            if args.cache is None:
                parser.error("--cache is required when downloading a package")
            install(args.package.absolute(), args.cache)
    except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError,
            subprocess.CalledProcessError) as exc:
        parser.exit(1, f"Project AirSim: {exc}\n")


if __name__ == "__main__":
    main()
