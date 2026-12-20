"""Download selected members of NVIDIA sample ZIPs and verify their SHA-256 hashes."""

import argparse
import hashlib
import http.client
import io
import json
from pathlib import Path
import tempfile
import time
import urllib.request
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / "results" / "vendor"
ERRORS = (OSError, ValueError, KeyError, zipfile.BadZipFile, http.client.HTTPException, zlib.error)
# This suffix contains the central directory and ZIP64 records of each supported pack.
TAIL_BYTES = 2 * 1024 * 1024


def parser_for(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--out", type=Path, default=CACHE,
                        help="Vendor cache root. Missing or mismatched files will be replaced.")
    parser.add_argument("--verify-only", action="store_true", help="Verify the cache offline.")
    return parser


def catalog(name):
    return json.loads((HERE / name).read_text(encoding="utf-8"))


def _download(url, bounds, length):
    request = urllib.request.Request(url, headers={"Range": "bytes=" + bounds})
    for attempt in range(3):
        try:
            with urllib.request.urlopen(request, timeout=90) as response:
                if response.status != 206:
                    raise ValueError("The server did not honor the ZIP range. Supply a local ZIP.")
                header = response.headers.get("Content-Range", "")
                total = int(header.rsplit("/", 1)[-1])
                expected = f"{total - length}-{total - 1}" if bounds.startswith("-") else bounds
                if header != f"bytes {expected}/{total}":
                    raise ValueError("Unexpected ZIP range from server")
                blob = response.read(length + 1)
                if len(blob) != length:
                    raise OSError("Incomplete ZIP range")
                return total, blob
        except (OSError, http.client.HTTPException):
            if attempt == 2:
                raise
            time.sleep(2 ** attempt)


class _Window(io.BytesIO):
    """Expose a single ZIP range at its absolute offset to zipfile."""

    def reset(self, offset, data):
        self.offset = offset
        super().__init__(data)

    def tell(self):
        return self.offset + super().tell()

    def seek(self, offset, whence=io.SEEK_SET):
        if whence == io.SEEK_SET:
            offset -= self.offset
        return self.offset + super().seek(offset, whence)


def _verify(path, sha256):
    if not path.is_file():
        return False
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest() == sha256


def _install(item, blob):
    entry, path = item
    if hashlib.sha256(blob).hexdigest() != entry["sha256"]:
        raise ValueError(f"Unexpected content for {entry['member']}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as staging:
        tmp = Path(staging) / path.name
        tmp.write_bytes(blob)
        tmp.replace(path)


def _remote(url, pending):
    total, tail = _download(url, f"-{TAIL_BYTES}", TAIL_BYTES)

    def worker(items):
        # Each worker reuses its own ZIP directory. Load only the requested
        # local header and compressed payload before passing them to zipfile.
        window = _Window()
        window.reset(total - len(tail), tail)
        with zipfile.ZipFile(window) as source:
            headers = sorted(info.header_offset for info in source.infolist())
            ends = dict(zip(headers, headers[1:] + [total]))
            for item in items:
                info = source.getinfo(item[0]["member"])
                start = info.header_offset
                end = ends[start]
                _, payload = _download(url, f"{start}-{end - 1}", end - start)
                window.reset(start, payload)
                _install(item, source.read(info))

    jobs = min(3, len(pending))
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        list(pool.map(worker, [pending[i::jobs] for i in range(jobs)]))


def prepare(url, files, out, archive=None, verify_only=False):
    out = out.resolve()
    pending = []
    for entry in files:
        path = (out / entry["local"]).resolve()
        if not path.is_relative_to(out):
            raise ValueError(f"Invalid cache path {path}")
        if not _verify(path, entry["sha256"]):
            pending.append((entry, path))
    if verify_only and pending:
        raise ValueError(f"{len(pending)} missing or changed files, beginning with {pending[0][1]}")
    if pending:
        print(f"Installing {len(pending)} files from {archive or url}", flush=True)
        if archive:
            with zipfile.ZipFile(archive) as source:
                for item in pending:
                    _install(item, source.read(item[0]["member"]))
        else:
            _remote(url, pending)
