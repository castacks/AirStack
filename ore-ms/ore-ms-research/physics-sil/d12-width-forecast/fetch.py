"""Qualify and retrieve the frozen D12 windows using original HDF5 byte ranges."""
import json
import re
import sys
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "les-stochastic-discrepancy"))
from acquire import MemberReader, MetadataView, PayloadBudget

T33 = HERE.parent / "atmospheric-flow-evidence"
PREFIX = "LES_POINT_SOURCES/higres_fnl_12mm/OUTPUT/180s_195s/higres_fnl_12mm_yz.6_"
FRAMES = list(range(0, 250, 8))
WINDOWS = {"development": range(1, 2001, 250), "holdout": range(4001, 8001, 250)}
FIELDS = {
    "s_yz": ("kg/m3", "zu", "y", "x_yz"),
    "u_yz": ("m/s", "zu", "y", "xu_yz"),
    "v_yz": ("m/s", "zu", "yv", "x_yz"),
    "w_yz": ("m/s", "zw", "y", "x_yz"),
}
LIMIT = 32 * 1024**2


class StudyBudget(PayloadBudget):
    def reserve(self, count):
        with self.lock:
            if self.reserved + count > LIMIT:
                raise OSError("combined T34 archive payload cap exceeded")
            self.reserved += count


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def write(path, payload):
    with path.open("x") as f:
        json.dump(payload, f, indent=2, allow_nan=False)
        f.write("\n")


def hdf_metadata(reader, first, last):
    fields = {}
    with h5py.File(MetadataView(reader), "r") as file:
        title = file.attrs["title"].decode()
        history = file.attrs["history"].decode()
        if ("run: higres_fnl_12mm.06 " not in title or
                not re.search(rf"-d time,{first},{last}\s+.*\./higres_fnl_12mm_yz\.6\.nc\s", history)):
            raise ValueError("unexpected PALM parent or frame selection")
        t = file["time"][:]
        if (t.shape != (250,) or file["time"].attrs["units"] != b"seconds"
                or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)):
            raise ValueError("invalid native times")
        for variable, (units, *spatial) in FIELDS.items():
            field = file[variable]
            axes = [list(d) for d in field.dims]
            if (field.shape != (250, 514, 512, 40) or field.dtype.str != "<f4"
                    or field.chunks != (25, 514, 512, 40) or field.external is not None
                    or field.is_virtual or field.id.get_create_plist().get_nfilters() != 0
                    or field.attrs["units"] != units.encode() or axes != [[x] for x in ("time", *spatial)]
                    or any(k in field.attrs for k in ("scale_factor", "add_offset", "missing_value"))):
                raise ValueError(f"unqualified native encoding for {variable}")
            values = [file[axis][:] for axis in spatial]
            if any(not np.isfinite(v).all() or np.any(np.diff(v) <= 0) for v in values) or any(
                    file[axis].attrs["units"] != b"meters" for axis in spatial):
                raise ValueError(f"unqualified coordinates for {variable}")
            chunks = []
            for frame in range(0, 250, 25):
                chunk = field.id.get_chunk_info_by_coord((frame, 0, 0, 0))
                if (chunk.byte_offset is None or chunk.filter_mask or chunk.size != 25 * 514 * 512 * 40 * 4
                        or chunk.byte_offset + chunk.size > reader.size):
                    raise ValueError(f"unqualified byte offsets for {variable}")
                chunks.append(chunk.byte_offset)
            fields[variable] = {"chunks": chunks, "fill": float(field.fillvalue),
                                "axes": spatial, "coords": [v.tolist() for v in values]}
    return title, history, t, fields


def preflight(toc, root):
    root.mkdir(exist_ok=False)
    raw = toc.read_bytes()
    prior = json.loads((T33 / "evidence.json").read_text())
    pin = sha256(raw).hexdigest()
    if pin != prior["manifest_sha256"]:
        raise ValueError("archive manifest differs from T33")
    lookup = {row[2]: row for line in raw.decode().splitlines() if len(row := line.split(" | ")) == 7}
    budget = StudyBudget()
    common = None
    records = []
    native_times = {k: [] for k in WINDOWS}
    for window, starts in WINDOWS.items():
        for first in starts:
            member = f"{PREFIX}{first}_{first + 249}.nc"
            url, _, _, _, size, _, md5 = lookup[member]
            with MemberReader(url, int(size), budget) as reader:
                title, history, t, fields = hdf_metadata(reader, first, first + 249)
                coord = {v: {"axes": m["axes"], "coords": m.pop("coords")} for v, m in fields.items()}
                if common is None:
                    common = coord
                    for variable, data in coord.items():
                        z, y, x = data["coords"]
                        retained = prior["variables"][variable]
                        if (z[98] != retained["z_m"] or y[251:260] != retained["y_m"]
                                or x != retained["x_m"] or reader.etag != prior["object_etag"]):
                            raise ValueError(f"coordinates or T33 object identity differ for {variable}")
                if coord != common:
                    raise ValueError(f"coordinate grids changed at parent frame {first}")
                records.append({
                    "window": window, "member": member, "parent_indices_one_based": [first, first + 249],
                    "url": url, "object_bytes": int(size), "publisher_md5_full_object_unverified": md5,
                    "object_etag": reader.etag, "title": title, "history": history,
                    "time_s": t.tolist(), "fields": fields, "metadata_range_sha256": reader.ledger,
                    "metadata_range_bytes": reader.transferred,
                })
                native_times[window].append(t)
    typical = max(max(np.diff(t)) for v in native_times.values() for t in v)
    for window, series in native_times.items():
        joins = [b[0] - a[-1] for a, b in zip(series, series[1:])]
        if any(g <= 0 or g > typical for g in joins):
            raise ValueError(f"missing or nonmonotone native output join in {window}")
    gap = native_times["holdout"][0][0] - native_times["development"][-1][-1]
    if gap <= typical:
        raise ValueError("development and holdout lack the planned gap")
    write(root / "preflight.json", {
        "manifest_sha256": pin, "lock_sha256": digest(HERE / "LOCK.md"), "fields": common,
        "sample_local_indices": FRAMES, "records": records, "total_metadata_bytes": budget.reserved,
        "development_holdout_gap_s": float(gap),
    })


def read_strip(reader, metadata, frame, start, stop):
    within = (((frame % 25) * 514 + 98) * 512 + start) * 40
    reader.seek(metadata["chunks"][frame // 25] + within * 4)
    count = (stop - start) * 40
    raw = reader.read(count * 4)
    values = np.frombuffer(raw, dtype="<f4").reshape(stop - start, 40)[:, [2, 37]]
    if not np.isfinite(values).all() or np.any(values == metadata["fill"]):
        raise ValueError("archive slice contains missing bits")
    return values


def retrieve(root, window):
    preflight_path = root / "preflight.json"
    plan = json.loads(preflight_path.read_text())
    if plan["lock_sha256"] != digest(HERE / "LOCK.md"):
        raise ValueError("execution lock changed")
    budget = StudyBudget()
    budget.reserve(plan["total_metadata_bytes"])
    if window == "holdout":
        seal = json.loads((root / "model-seal.json").read_text())
        for name, expected in seal.items():
            if digest(root / name) != expected:
                raise ValueError("development model/sample lock changed")
        development = json.loads((root / "development-receipts.json").read_text())
        budget.reserve(development["window_range_bytes"])
    records = [m for m in plan["records"] if m["window"] == window]
    if [m["parent_indices_one_based"][0] for m in records] != list(WINDOWS[window]):
        raise ValueError("archive members differ from the locked window")

    def read_member(member):
        with MemberReader(member["url"], member["object_bytes"], budget) as reader:
            reader.etag = member["object_etag"]
            fields = member["fields"]
            y_slice = (0, 512) if window == "development" else (253, 258)
            payload = {"scalar": np.stack([read_strip(reader, fields["s_yz"], i, *y_slice) for i in FRAMES])}
            if window == "development":
                for tag in ("u_yz", "v_yz", "w_yz"):
                    payload[tag] = np.stack([read_strip(reader, fields[tag], i, 255, 256)
                                             for i in FRAMES[::4]])[:, 0]
            receipt = {"member": member["member"], "object_etag": reader.etag,
                       "range_sha256": reader.ledger, "range_bytes": reader.transferred,
                       "payload_sha256": {k: sha256(v.tobytes()).hexdigest() for k, v in payload.items()}}
            print(f"Read {window} parent {member['parent_indices_one_based']}", flush=True)
        return payload, receipt

    with ThreadPoolExecutor(max_workers=8) as pool:
        entries = list(pool.map(read_member, records))
    payload = {k: np.stack([entry[0][k] for entry in entries]) for k in entries[0][0]}
    times = np.array([m["time_s"] for m in records])[:, FRAMES]
    np.savez(root / f"{window}.npz", time_s=times, **payload)
    write(root / f"{window}-receipts.json", {
        "preflight_sha256": digest(preflight_path), "window": window,
        "window_range_bytes": sum(entry[1]["range_bytes"] for entry in entries),
        "combined_range_bytes": budget.reserved, "payload_file_sha256": digest(root / f"{window}.npz"),
        "members": [entry[1] for entry in entries],
    })


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("preflight", *WINDOWS))
    parser.add_argument("output", type=Path)
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()
    if args.stage == "preflight":
        preflight(args.manifest, args.output)
    else:
        retrieve(args.output, args.stage)
