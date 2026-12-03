"""Preflight and acquire the frozen T28 held-out PALM subset."""
import io
import json
import re
import sys
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from hashlib import sha256
from pathlib import Path
from threading import Lock

import h5py
import numpy as np

T28 = Path(__file__).resolve().parent.parent / "passive-scalar-qualification"
sys.path.insert(0, str(T28))
from inspect_les import RangeReader

BUDGET = 8 * 1024**2
LOCAL_INDICES = np.arange(0, 500, 16)
Z_INDEX = 98
Y_SLICE = slice(239, 272)
X_INDICES = [2, 37]
NAMES = ("time", "zu", "y", "x_yz")
SHAPE = (500, 514, 512, 40)
MEMBER_PREFIX = "LES_POINT_SOURCES/higres_fnl_6mm/OUTPUT/183s_213s/higres_fnl_6mm_yz.6_"


class PayloadBudget:
    def __init__(self):
        self.reserved = 0
        self.lock = Lock()

    def reserve(self, size):
        with self.lock:
            if self.reserved + size > BUDGET:
                raise OSError("8 MiB archive payload budget exhausted")
            self.reserved += size


class MemberReader(RangeReader):
    def __init__(self, url, size, budget):
        super().__init__(url, size, BUDGET)
        self.total_budget = budget

    def read(self, size=-1):
        count = self.size - self.position if size < 0 else min(size, self.size - self.position)
        if count > 0 and (self.position, self.position + count - 1) not in self.cache:
            self.total_budget.reserve(count)
        return super().read(size)


class MetadataView(io.RawIOBase):
    """Batch nearby HDF5 metadata reads using small aligned ranges."""
    page_size = 8192

    def __init__(self, reader):
        self.reader = reader
        self.position = 0

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        origin = {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: self.reader.size}[whence]
        self.position = origin + offset
        return self.position

    def read(self, size=-1):
        end = self.reader.size if size < 0 else min(self.position + size, self.reader.size)
        parts = []
        while self.position < end:
            page = self.position // self.page_size * self.page_size
            self.reader.seek(page)
            raw = self.reader.read(self.page_size)
            stop = min(end, page + len(raw))
            parts.append(raw[self.position - page:stop - page])
            self.position = stop
        return b"".join(parts)

    def readinto(self, buffer):
        data = self.read(len(buffer))
        buffer[:len(data)] = data
        return len(data)

    def flush(self):
        pass


def preflight(reader, first, last):
    with h5py.File(MetadataView(reader), "r") as file:
        field = file["s_yz"]
        if (field.shape != SHAPE or field.dtype.str != "<f4" or field.chunks is not None
                or field.compression is not None or field.external is not None
                or field.is_virtual or field.attrs["units"] != b"kg/m3"
                or any(key in field.attrs for key in ("scale_factor", "add_offset", "missing_value"))):
            raise ValueError(f"unexpected scalar encoding in {first}–{last}")
        for axis, name in enumerate(NAMES):
            units = b"seconds" if axis == 0 else b"meters"
            if list(field.dims[axis]) != [name] or file[name].attrs["units"] != units:
                raise ValueError(f"unexpected coordinate binding in {first}–{last}: {name}")
        history = file.attrs["history"].decode()
        title = file.attrs["title"].decode()
        if ("run: higres_fnl_6mm.06 " not in title
                or not re.search(rf"-d time,{first},{last}\s+\./higres_fnl_6mm_yz\.6\.nc\s", history)):
            raise ValueError(f"unexpected parent run or NCO selection in {first}–{last}")
        axes = [file[name][:] for name in NAMES]
        if not all(np.isfinite(a).all() and (np.diff(a) > 0).all() for a in axes):
            raise ValueError(f"invalid coordinate ordering in {first}–{last}")
        offset = field.id.get_offset()
        size = int(np.prod(SHAPE)) * field.dtype.itemsize
        if offset is None or field.id.get_storage_size() != size or offset + size > reader.size:
            raise ValueError(f"invalid contiguous scalar extent in {first}–{last}")
        return axes, offset, float(field.fillvalue), history, title


def read_slice(reader, offset, fill):
    _, nz, ny, nx = SHAPE
    data = []
    count = (Y_SLICE.stop - Y_SLICE.start) * nx
    for index in LOCAL_INDICES:
        start = ((index * nz + Z_INDEX) * ny + Y_SLICE.start) * nx
        reader.seek(offset + int(start) * 4)
        slab = np.frombuffer(reader.read(count * 4), dtype="<f4").reshape(-1, nx)
        data.append(slab[:, X_INDICES])
    values = np.stack(data)
    if not np.isfinite(values).all() or np.any(values == fill):
        raise ValueError("missing or fill-valued scalar samples")
    return values


def acquire(toc, output):
    output.mkdir(exist_ok=False)
    manifest = toc.read_bytes()
    t28 = json.loads((T28 / "evidence.json").read_text())
    digest = sha256(manifest).hexdigest()
    if digest != t28["manifest_sha256"]:
        raise ValueError("archive manifest differs from the T28 pin")
    rows = {row[2]: row for line in manifest.decode().splitlines()
            if len(row := line.split(" | ")) == 7}
    budget = PayloadBudget()
    records = []
    objects = []
    reference_axes = None
    with ExitStack() as stack:
        for first in range(4001, 12001, 500):
            last = first + 499
            member = f"{MEMBER_PREFIX}{first}_{last}.nc"
            url, _, _, _, size, _, md5 = rows[member]
            reader = stack.enter_context(MemberReader(url, int(size), budget))
            axes, offset, fill, history, title = preflight(reader, first, last)
            t, z, y, x = axes
            if reference_axes is None:
                reference_axes = z, y, x
            if not all(np.array_equal(a, b) for a, b in zip(reference_axes, (z, y, x), strict=True)):
                raise ValueError(f"coordinate mismatch in {member}")
            if (z[Z_INDEX] != t28["z_m"] or x.tolist() != t28["x_m"]
                    or y[[Y_SLICE.start, Y_SLICE.stop - 1]].tolist() != t28["y_bounds_m"]
                    or fill != t28["fill_value"]):
                raise ValueError(f"coordinates or fill differ from T28 in {member}")
            objects.append((reader, offset, fill, t))
            records.append({
                "member": member, "archive_url": url, "parent_indices": [first, last],
                "archive_object_bytes": int(size), "publisher_full_member_md5_unverified": md5,
                "object_etag": reader.etag, "title": title, "history": history, "scalar_offset_bytes": offset,
                "first_last_native_time_s": t[[0, -1]].tolist(),
                "native_dt_min_max_s": [float(np.diff(t).min()), float(np.diff(t).max())],
                "selected_native_time_s": t[LOCAL_INDICES].tolist(),
            })
            print(f"Preflight passed for parent frames {first}–{last}", flush=True)
        full_times = np.concatenate([entry[3] for entry in objects])
        boundaries = np.diff(full_times)[499::500]
        within = np.concatenate([np.diff(entry[3]) for entry in objects])
        if np.any(boundaries <= 0) or np.any(boundaries > within.max()):
            raise ValueError("native time gap or reset at member boundary")
        journal = {
            "manifest_sha256": digest, "payload_budget_bytes": BUDGET,
            "native_boundary_steps_s": boundaries.tolist(),
            "native_within_steps_min_max_s": [float(within.min()), float(within.max())],
            "selected_local_indices": LOCAL_INDICES.tolist(), "axes": list(NAMES),
            "units": ["seconds", "meters", "meters", "meters", "kg/m3"],
            "z_index": Z_INDEX, "y_indices_inclusive": [Y_SLICE.start, Y_SLICE.stop - 1],
            "x_indices": X_INDICES, "members": records,
        }
        (output / "preflight.json").write_text(json.dumps(journal, indent=2, allow_nan=False) + "\n")

        def retrieve(obj):
            return read_slice(*obj[:3])

        # The ranges are independent across objects and share one enforced payload budget.
        with ThreadPoolExecutor(max_workers=4) as pool:
            values = np.stack(list(pool.map(retrieve, objects)))
        for record, (reader, _, _, _), data in zip(records, objects, values, strict=True):
            record.update({
                "verified_range_count": reader.requests, "verified_range_bytes": reader.transferred,
                "archive_range_sha256": reader.ledger, "scalar_bytes_sha256": sha256(data.tobytes()).hexdigest(),
            })
        journal["total_verified_range_bytes"] = sum(obj[0].transferred for obj in objects)
        journal["total_budget_reserved_bytes"] = budget.reserved
        journal["scalar_bytes_sha256"] = sha256(values.tobytes()).hexdigest()
        (output / "receipts.json").write_text(json.dumps(journal, indent=2, allow_nan=False) + "\n")
    z, y, x = reference_axes
    np.savez(output / "subset.npz", concentration=values,
             time_s=np.stack([o[3][LOCAL_INDICES] for o in objects]),
             x_m=x[X_INDICES], y_m=y[Y_SLICE], z_m=z[Z_INDEX])


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    acquire(args.manifest, args.output)
