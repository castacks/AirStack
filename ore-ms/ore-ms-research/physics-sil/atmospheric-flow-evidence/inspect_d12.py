"""Inspect a bounded D12 atmospheric archive slice without constructing a model."""
import json
import sys
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "les-stochastic-discrepancy"))
from acquire import MemberReader, MetadataView, PayloadBudget

MEMBER = "LES_POINT_SOURCES/higres_fnl_12mm/OUTPUT/180s_195s/higres_fnl_12mm_yz.6_1_250.nc"
VARIABLES = ("s_yz", "u_yz", "v_yz", "w_yz")
FRAMES = list(range(0, 32, 4))
MANIFEST_SHA256 = "fde1c64816ff462782593d967978b6d735c82eabf1b04441185b6092dcf9c4c8"


def read_unfiltered_y_strip(field, reader):
    # The member is time-chunked. Reading a whole chunk exceeds the budget.
    if field.chunks is None:
        raise ValueError("expected the archived time-chunked array")
    nt, nz, ny, nx = field.chunks
    if (field.dtype.str != "<f4" or (nz, ny, nx) != field.shape[1:]
            or field.id.get_create_plist().get_nfilters() != 0 or field.is_virtual):
        raise ValueError("raw slice requires unfiltered little-endian time-only chunks")
    values = []
    offsets = []
    for frame in FRAMES:
        start_frame = frame // nt * nt
        chunk = field.id.get_chunk_info_by_coord((start_frame, 0, 0, 0))
        if (chunk.byte_offset is None or chunk.filter_mask or chunk.size != nt * nz * ny * nx * 4
                or chunk.byte_offset + chunk.size > reader.size):
            raise ValueError("unverified HDF5 chunk address or storage length")
        within_chunk = (((frame - start_frame) * nz + 98) * ny + 251) * nx
        reader.seek(chunk.byte_offset + within_chunk * 4)
        raw = reader.read(9 * nx * 4)
        offsets.append(reader.tell() - len(raw))
        values.append(np.frombuffer(raw, dtype="<f4").reshape(9, nx))
    return np.stack(values), offsets


def inspect(manifest_path, output):
    manifest = manifest_path.read_bytes()
    if sha256(manifest).hexdigest() != MANIFEST_SHA256:
        raise ValueError("unexpected archive manifest hash")
    line = next(row for row in manifest.decode().splitlines() if f" | {MEMBER} |" in row)
    url, _, _, _, size, _, md5 = line.split(" | ")
    budget = PayloadBudget()
    with MemberReader(url, int(size), budget) as reader:
        with h5py.File(MetadataView(reader), "r") as source:
            history = source.attrs["history"].decode()
            if "-d time,1,250 " not in history or " ./higres_fnl_12mm_yz.6.nc " not in history:
                raise ValueError("unbound D12 parent indices")
            times = source["time"][:]
            if (source["time"].attrs["units"] != b"seconds" or len(times) != 250
                    or not np.isfinite(times).all() or np.any(np.diff(times) <= 0)):
                raise ValueError("invalid D12 time coordinate")
            title = source.attrs["title"].decode()
            records = {}
            arrays = {}
            for variable in VARIABLES:
                field = source[variable]
                axes = [axis[0] for axis in field.dims]
                axis_names = [axis.name.rsplit("/", maxsplit=1)[1] for axis in axes]
                units = [axis.attrs["units"].decode() for axis in axes]
                if axis_names[0] != "time" or units != ["seconds", "meters", "meters", "meters"]:
                    raise ValueError(f"unqualified coordinate units for {variable}")
                xyz = [axis[:] for axis in axes[1:]]
                if not all(np.isfinite(axis).all() and np.all(np.diff(axis) > 0) for axis in xyz):
                    raise ValueError(f"invalid spatial axes for {variable}")
                # Keep the entire x extent of the archived cut, including the disjoint station groups.
                if any(key in field.attrs for key in ("scale_factor", "add_offset", "missing_value")):
                    raise ValueError(f"unexpected scalar or velocity encoding in {variable}")
                values, offsets = read_unfiltered_y_strip(field, reader)
                missing = int(np.sum(~np.isfinite(values) | (values == field.fillvalue)))
                if missing:
                    raise ValueError(f"unexpected fill/nonfinite values in {variable}")
                records[variable] = {
                    "variable_units": field.attrs["units"].decode(),
                    "axes": axis_names, "axis_units": units, "native_shape": list(field.shape),
                    "sample_shape": list(values.shape), "chunks": list(field.chunks), "sample_offsets_bytes": offsets,
                    "z_index": 98, "z_m": float(xyz[0][98]),
                    "y_indices_inclusive": [251, 259], "y_m": xyz[1][251:260].tolist(),
                    "x_m": xyz[2].tolist(), "missing_values": missing,
                    "min_max_header_units": [float(values.min()), float(values.max())],
                    "scalar_or_component_bytes_sha256": sha256(values.tobytes()).hexdigest(),
                }
                arrays[variable] = values
        report = {
            "member": MEMBER, "archive_url": url, "object_bytes": int(size),
            "manifest_sha256": MANIFEST_SHA256, "full_object_md5_unverified": md5,
            "object_etag": reader.etag, "title": title, "nco_history": history,
            "sample_frame_indices": FRAMES, "sample_native_times_s": times[FRAMES].tolist(),
            "native_time_span_s": times[[0, -1]].tolist(),
            "native_dt_min_max_s": [float(np.diff(times).min()), float(np.diff(times).max())],
            "verified_range_bytes": reader.transferred, "verified_range_count": reader.requests,
            "archive_range_sha256": reader.ledger, "variables": records,
        }
    output.mkdir(exist_ok=False)
    np.savez(output / "native_subset.npz", time_s=times[FRAMES], **arrays)
    (output / "evidence.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    inspect(args.manifest, args.output)
