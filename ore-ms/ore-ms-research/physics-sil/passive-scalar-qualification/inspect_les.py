"""Inspect original PALM concentration samples without downloading the full member."""

import io
import hashlib
import time
import requests


class RangeReader(io.RawIOBase):
    """Read a pinned archive object via bounded, identity-checked HTTP ranges."""

    def __init__(self, url, size, budget=2 * 1024**2):
        self.url = url
        self.size = size
        self.budget = budget
        self.position = 0
        self.transferred = 0
        self.requests = 0
        self.etag = None
        self.session = requests.Session()
        self.cache = {}
        self.ledger = {}
        self.redirect = url
        self.refresh_at = 0

    def close(self):
        self.session.close()
        super().close()

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        origin = {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: self.size}[whence]
        self.position = origin + offset
        return self.position

    def read(self, size=-1):
        count = self.size - self.position if size < 0 else min(size, self.size - self.position)
        if count <= 0:
            return b""
        start, end = self.position, self.position + count - 1
        self.position += count
        key = (start, end)
        if key in self.cache:
            return self.cache[key]
        if self.transferred + count > self.budget or self.requests >= 256:
            raise OSError("archive read budget exceeded")
        if time.monotonic() >= self.refresh_at:
            self.redirect = self.url
        with self.session.get(self.redirect, headers={"Range": f"bytes={start}-{end}", "Accept-Encoding": "identity"},
                              stream=True, timeout=20) as response:
            if response.history:
                self.redirect = response.url
                self.refresh_at = time.monotonic() + 35
            etag = response.headers.get("ETag")
            if (response.status_code != 206 or
                    response.headers.get("Content-Range") != f"bytes {start}-{end}/{self.size}" or
                    not etag or (self.etag is not None and self.etag != etag)):
                raise OSError(f"invalid original range or object identity (HTTP {response.status_code})")
            data = response.raw.read(count + 1)
        if len(data) != count:
            raise OSError("truncated or oversized archive range")
        self.etag = etag
        self.transferred += count
        self.requests += 1
        self.cache[key] = data
        self.ledger[f"{start}-{end}"] = hashlib.sha256(data).hexdigest()
        return data

    def readinto(self, buffer):
        data = self.read(len(buffer))
        buffer[:len(data)] = data
        return len(data)


def summarize(values, y):
    import numpy as np

    def correlation(a, b):
        a = a.ravel().astype("float64")
        b = b.ravel().astype("float64")
        if a.std() == 0 or b.std() == 0:
            return None
        return float(np.corrcoef(a, b)[0, 1])

    rows = []
    for x in (2, 37):
        line = values[:, :, x].astype("float64")
        center = line[:, len(y) // 2]
        rows.append({
            "x_index": x,
            "mean_kg_m3": float(line.mean()),
            "sd_kg_m3": float(line.std()),
            "center_sd_kg_m3": float(center.std()),
            "center_lag1_paired_pearson": correlation(center[:-1], center[1:]),
            "center_lag16_paired_pearson": correlation(center[:-16], center[16:]),
            "crosswind_center_pair_pearson": correlation(center, line[:, len(y) // 2 + 1]),
        })
    return rows


def inspect(toc, out):
    import json
    from pathlib import Path

    import h5py
    import numpy as np

    toc_bytes = Path(toc).read_bytes()
    member = "LES_POINT_SOURCES/higres_fnl_6mm/OUTPUT/183s_213s/higres_fnl_6mm_yz.6_1_500.nc"
    manifest_digest = hashlib.sha256(toc_bytes).hexdigest()
    if manifest_digest != "fde1c64816ff462782593d967978b6d735c82eabf1b04441185b6092dcf9c4c8":
        raise ValueError("archive manifest differs from the inspected version")
    row = next(line for line in toc_bytes.decode().splitlines() if f" | {member} |" in line)
    url, _, _, _, size, _, md5 = row.split(" | ")

    with RangeReader(url, int(size)) as reader:
        with h5py.File(reader, "r") as file:
            field = file["s_yz"]
            if (field.shape != (500, 514, 512, 40) or field.dtype.str != "<f4"
                    or field.chunks is not None or field.attrs["units"] != b"kg/m3"):
                raise ValueError("unexpected scalar layout or units")
            names = ("time", "zu", "y", "x_yz")
            for axis, name in enumerate(names):
                if list(field.dims[axis]) != [name]:
                    raise ValueError(f"unexpected coordinate binding at axis {axis}")
                units = b"seconds" if name == "time" else b"meters"
                if file[name].attrs["units"] != units:
                    raise ValueError(f"unexpected units for {name}")
            t, z, y, x = (file[name][:] for name in names)
            if not all(np.isfinite(a).all() and (np.diff(a) > 0).all() for a in (t, z, y, x)):
                raise ValueError("invalid coordinate ordering")
            iy = int(np.argmin(abs(y - 0.4)))
            iz = int(np.argmin(abs(z - 0.19 * 0.8)))
            y_slice = slice(iy - 16, iy + 17)
            # Full x runs and consecutive y rows occupy one contiguous span per time.
            values = np.stack([field[i, iz, y_slice, :] for i in range(64)])
            fill = field.fillvalue
            source_history = file.attrs["history"].decode()
            encoding = {"scale_factor": "scale_factor" in field.attrs,
                        "add_offset": "add_offset" in field.attrs,
                        "missing_value": "missing_value" in field.attrs,
                        "compression": field.compression}
        missing = ~np.isfinite(values) | (values == fill)
        if missing.any():
            raise ValueError(f"admitted slice has {int(missing.sum())} missing values")
        result = {
            "archive_url": url,
            "member": member,
            "manifest_sha256": manifest_digest,
            "archive_object_bytes": int(size),
            "publisher_full_member_md5_unverified": md5,
            "object_etag": reader.etag,
            "source_history": source_history,
            "verified_range_count": reader.requests,
            "verified_range_bytes": reader.transferred,
            "archive_range_sha256": reader.ledger,
            "variable": "s_yz",
            "units": "kg/m3",
            "dimensions": list(names),
            "encoding": encoding,
            "fill_value": float(fill),
            "subset_shape": list(values.shape),
            "frame_indices_inclusive": [0, 63],
            "frame_time_s": [float(t[0]), float(t[63])],
            "full_coordinate_time_s": [float(t[0]), float(t[-1])],
            "sample_dt_min_median_max_s": [float(v) for v in
                                           (np.min(np.diff(t[:64])), np.median(np.diff(t[:64])),
                                            np.max(np.diff(t[:64])))],
            "full_coordinate_dt_min_max_s": [float(np.min(np.diff(t))), float(np.max(np.diff(t)))],
            "z_index": iz,
            "z_m": float(z[iz]),
            "y_indices_inclusive": [y_slice.start, y_slice.stop - 1],
            "y_bounds_m": [float(y[y_slice.start]), float(y[y_slice.stop - 1])],
            "y_step_m": float(y[1] - y[0]),
            "x_m": x.tolist(),
            "missing": int(missing.sum()),
            "negative": int((values < 0).sum()),
            "zeros": int((values == 0).sum()),
            "exact_consecutive_duplicate_frames": int(np.all(values[:-1] == values[1:], axis=(1, 2)).sum()),
            "range_kg_m3": [float(values.min()), float(values.max())],
            "scalar_bytes_sha256": hashlib.sha256(values.tobytes()).hexdigest(),
            "descriptive_index_lag_checks": summarize(values, y[y_slice]),
        }
    out = Path(out)
    out.mkdir(exist_ok=False)
    np.savez(out / "subset.npz", concentration=values, x_m=x, y_m=y[y_slice],
             z_m=z[iz], time_s=t[:64])
    (out / "evidence.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    from argparse import ArgumentParser

    parser = ArgumentParser(description="Inspect 64 archived PALM plume frames with bounded range reads.")
    parser.add_argument("toc")
    parser.add_argument("output")
    args = parser.parse_args()
    inspect(args.toc, args.output)
