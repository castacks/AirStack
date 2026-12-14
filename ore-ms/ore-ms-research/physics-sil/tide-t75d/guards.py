"""Frozen T75 guard logic for a native solver adapter. No launch entry point."""
from dataclasses import dataclass, fields
from hashlib import file_digest
import json
import math
from pathlib import Path, PurePosixPath
import shutil
import os
import subprocess
import time
import tempfile
import zipfile

SEEDS = (761513, 762521, 763531)
SOURCE = "68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80"
PROTOCOL = "2d9908e49ca9c34aa548eb734d90f67d9a535ff1a6a960788afa26243424fd85"
DESIGN = "cac7a0c23d7685fb3a411bcafea989bb1ec68d205cd4f18aa90e67eb7d2a5d66"
EXPORTER = "3fa4f4d3b7049abfab551e21344f848f0798fdeee91bb08627c6caf6843ddaa6"
CHECKPOINTS = frozenset(range(0, 1201, 200))
TOL = 1e-9
GIB = 2**30
ARCHIVE_BYTES = 100_000_000_000
SCRATCH_BYTES = 110_000_000_000


class Abort(RuntimeError):
    """Stop at the previous durable checkpoint and preserve the failure ledger."""


def require(condition, reason):
    if not condition:
        raise Abort(reason)


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def verify_source_files(root, source):
    files = {
        "tide-t75/PROTOCOL.md": PROTOCOL,
        "tide-t75/solver-design.yaml": DESIGN,
        "tide-t75a/live_export.py": EXPORTER,
    }
    for name, digest in files.items():
        require(sha(root/name) == digest, f"source changed: {name}")
    require(sha(source/"source.zip") == SOURCE, "publisher ZIP digest")
    with zipfile.ZipFile(source/"source.zip") as zipped:
        names = {name for name in zipped.namelist() if not name.endswith("/")}
        require(len(names) == 569, "publisher roster")
        for name in names:
            path = source/name
            require(not path.is_symlink() and path.read_bytes() == zipped.read(name),
                    f"publisher member changed: {name}")
        # A shadow module in the source tree would evade member-only verification.
        actual = {p.relative_to(source).as_posix() for p in source.rglob("*") if p.is_file()}
        require(actual == names | {"source.zip"}, "unexpected publisher files")
    return files | {"publisher/source.zip": SOURCE}


def verify_sources(root, source, seed_indexes):
    """Indexes map execution/archive to (JSON path, independently pinned SHA-256)."""
    files = verify_source_files(root, source)
    require(set(seed_indexes) == {"execution", "archive"}, "missing seed indexes")
    for kind, (path, digest) in seed_indexes.items():
        require(sha(path) == digest, f"{kind} seed index digest")
        index = json.loads(path.read_text())
        require(index["scope"] == kind and index["complete"] is True and index["runs"],
                f"incomplete {kind} seed index")
        for row in index["runs"]:
            seeds = row["seeds"]
            require(len(seeds) == 3 and all(type(n) is int for n in seeds), "invalid seed record")
            require(set(seeds).isdisjoint(SEEDS), f"seed already used in {kind}: {row['id']}")
    return files


@dataclass(frozen=True)
class Step:
    number: int
    t: float
    dt: float
    kinetic: float
    half_variance: float
    injection: float
    dissipation: float
    production: float
    diffusion: float
    divergence: float
    keta: float
    keta_b: float
    low_energy: float
    added_energy: float

    def values(self):
        return (self.kinetic, self.half_variance, self.injection, self.dissipation,
                self.production, self.diffusion, self.divergence, self.keta, self.keta_b,
                self.low_energy, self.added_energy)


def weighted(step_rows, lo, hi):
    """Right-end native state weighted by overlap with its elapsed step."""
    integral = [0.] * 11
    duration = 0.
    for row in step_rows:
        overlap = min(hi, row.t) - max(lo, row.t-row.dt)
        if overlap <= 0:
            continue
        duration += overlap
        for i, value in enumerate(row.values()):
            integral[i] += overlap * value
    require(abs(duration-(hi-lo)) <= 1e-7, "missing native window coverage")
    return [value/duration for value in integral]


def stationary(blocks, overall):
    return all(overall[i] > 0 and all(abs(block[i]/overall[i]-1) <= .10 for block in blocks)
               for i in (0, 1))


class NativeGuard:
    def __init__(self):
        self.rows = []
        self.t0 = self.turnover = None
        self.next_index = 0
        self.pending = None
        self.last_frame_time = None
        self.sample_count = self.resolved_count = 0
        self.screen = None
        self.reference = None
        self.last_budget = None

    def observe(self, row, elapsed, seconds_left, reference=None):
        require(self.pending is None, "uncommitted export opportunity")
        previous = self.rows[-1].t if self.rows else 0.
        require(self.next_index <= 1200, "terminal target already completed")
        require(all(math.isfinite(v) for v in (*row.values(), row.t, row.dt, elapsed, seconds_left)),
                "nonfinite step diagnostics")
        require(row.number == len(self.rows)+1 and previous < row.t and
                0 < row.dt <= .005 + TOL and abs(row.t-previous-row.dt) <= TOL, "native clock")
        require(0 <= row.divergence <= 1e-12, "spectral divergence")
        require(min(row.kinetic, row.half_variance, row.dissipation, row.diffusion,
                    row.keta, row.keta_b, row.low_energy, row.added_energy) >= 0,
                "invalid physical diagnostics")
        require(row.number <= 120_000 and 0 <= elapsed <= 43_200 and seconds_left >= 10_800,
                "compute or preservation budget exhausted")
        if self.t0 is None:
            require(elapsed <= 14_400 and row.number <= 30_000, "spin-up budget exhausted")
        self.rows.append(row)
        if self.t0 is None:
            if row.t < 60:
                require(reference is None, "reference before spin-up crossing")
                return None
            self.screen = [weighted(self.rows, start, start+5) for start in range(40, 60, 5)]
            require(stationary(self.screen, weighted(self.rows, 40, 60)), "spin-up stationarity")
            require(reference is not None, "missing velocity reference")
            length, speed, spectrum = reference
            require(all(math.isfinite(x) and x > 0 for x in (length, speed)), "reference L_int/u_rms")
            require(len(spectrum) == 128 and all(math.isfinite(x) and x >= 0 for x in spectrum),
                    "missing or invalid reference spectrum")
            self.turnover = length/speed
            require(1.5 <= self.turnover <= 3., "turnover outside admission range")
            self.t0 = row.t
            self.reference = dict(t=row.t, step=row.number, L_int=length, u_rms=speed,
                                  turnover=self.turnover, E=list(spectrum))
        else:
            require(reference is None, "reference already frozen")

        resolved = min(row.keta, row.keta_b) >= 1.5
        self.sample_count += 1
        self.resolved_count += int(resolved)
        width = .05*self.turnover
        index = self.next_index
        target = self.t0 + width*index
        if row.t < target-TOL:
            return None
        require(previous < target-TOL and row.t-target <= row.dt+TOL and
                row.t < target+width-TOL, "missed or duplicate first crossing")
        if self.last_frame_time is not None:
            require(0 < row.t-self.last_frame_time <= width+.005+TOL, "actual frame interval")
        self.pending = dict(index=index, target=target, t=row.t, step=row.number,
                            accepted=resolved, checkpoint=index in CHECKPOINTS)
        require(resolved, "scheduled scalar output under-resolved")
        if index in CHECKPOINTS:
            if self.last_budget is not None:
                last_step, last_elapsed = self.last_budget
                delta = elapsed-last_elapsed
                require(delta >= 0 and row.number > last_step, "budget clock")
                last_targets = 200
                remaining = (1200-index)/last_targets
                require(row.number+(row.number-last_step)*remaining <= 120_000 and
                        elapsed+delta*remaining <= 43_200 and delta*remaining+10_800 <= seconds_left,
                        "projected checkpoint budget exhausted")
            self.last_budget = row.number, elapsed
        return self.pending.copy()

    def commit(self, frame_sha, frame_size, checkpoint_sha=None):
        require(self.pending is not None and self.pending["accepted"], "no admissible frame")
        require(0 < frame_size <= 68_000_000 and is_digest(frame_sha), "frame receipt")
        if self.pending["checkpoint"]:
            require(is_digest(checkpoint_sha), "missing or invalid checkpoint seal")
        else:
            require(checkpoint_sha is None, "unexpected checkpoint")
        self.last_frame_time = self.pending["t"]
        self.next_index += 1
        self.pending = None

    def checkpoint_state(self, event):
        require(event == self.pending and event["checkpoint"], "guard checkpoint association")
        return dict(t0=self.t0, turnover=self.turnover, next_index=self.next_index+1,
                    last_frame_time=event["t"], sample_count=self.sample_count,
                    resolved_count=self.resolved_count, screen=self.screen,
                    reference=self.reference, last_budget=self.last_budget)

    @classmethod
    def restore(cls, root, state):
        """Restore only after the frozen exporter verifies the complete journal prefix."""
        guard = cls()
        for key, value in state["native_guard"].items():
            require(key in vars(guard) and key not in {"rows", "pending"}, "invalid guard state")
            setattr(guard, key, value)
        names = [field.name for field in fields(Step)]
        for step in range(1,state["step"]+1):
            record = json.loads((root/f"step{step:04d}.json").read_text())
            guard.rows.append(Step(**{key:record["diagnostic"][key] for key in names}))
        require(guard.next_index == state["cursor"]["seen"] == state["cursor"]["accepted"]
                and guard.last_frame_time == state["t"] == guard.rows[-1].t,
                "guard, journal and checkpoint cursor mismatch")
        return guard

    def finish(self, spectrum, eta, witness_pass):
        require(self.next_index == 1201 and self.pending is None, "incomplete target roster")
        require(self.resolved_count/self.sample_count >= .95, "sampling resolution fraction")
        require(witness_pass is True, "D1–D4 and checkpoint audit receipt missing")
        blocks = [weighted(self.rows, self.t0+i*self.turnover,
                           self.t0+(i+10)*self.turnover) for i in range(0, 60, 10)]
        development = weighted(self.rows, self.t0, self.t0+20*self.turnover)
        holdout = weighted(self.rows, self.t0+20*self.turnover, self.t0+60*self.turnover)
        sampled = [row for row in self.rows if row.t >= self.t0]
        errors = balance_errors(sampled)
        require(max(errors) <= .10, "integrated balance")
        a2, a4 = spectral_tail(spectrum, eta)
        require(a2 >= 99.5 and a4 == 0, "A2/A4 resolution tail")
        return dict(stationarity=stationary(blocks[:2], development) and
                    stationary(blocks[2:], holdout), blocks=blocks, balances=errors,
                    a2_percent=a2, a4_upticks=a4)


def is_digest(value):
    return isinstance(value, str) and len(value) == 64 and all(x in "0123456789abcdef" for x in value)


def balance_errors(rows):
    def integral(name):
        return sum((getattr(a, name)+getattr(b, name))*(b.t-a.t)/2
                   for a, b in zip(rows, rows[1:]))
    result = []
    for field, source, sink in (("kinetic", "injection", "dissipation"),
                                ("half_variance", "production", "diffusion")):
        a, b = integral(source), integral(sink)
        require(abs(a)+abs(b) > 0, "undefined integrated balance")
        result.append(abs(getattr(rows[-1], field)-getattr(rows[0], field)-a+b)/(abs(a)+abs(b)))
    return result


def spectral_tail(spectrum, eta):
    import numpy as np
    e = np.asarray(spectrum, dtype=float)
    require(e.shape == (128,) and np.all(np.isfinite(e)) and np.all(e >= 0)
            and math.isfinite(eta) and eta > 0, "invalid sampling spectrum")
    k = np.arange(1, 129)
    tail = (k*eta >= .5) & (k <= 85)
    d = 2*.0024*k*k*e
    fit = tail & (d > 0)
    require(fit.sum() >= 3, "insufficient tail samples")
    slope, intercept = np.polyfit(k[fit]*eta, np.log(d[fit]), 1)
    require(slope < 0, "nondecaying dissipation fit")
    resolved = np.trapezoid(d[:85], k[:85])
    return (float(100*resolved/(resolved-np.exp(intercept+slope*85*eta)/(slope*eta))),
            int((np.diff(e[tail]) > 0).sum()))


@dataclass(frozen=True)
class Allocation:
    uuid: str
    expected_uuid: str
    scheduler_exclusive: bool
    gpu_idle: bool
    vram_free: int
    ram_limit: int
    ram_current: int
    inactive_file: int
    box_free: int
    seconds_left: float

    def monitor(self, next_peak_bytes, minimum_vram, seconds_to_preserve=10_800):
        """Use measured incremental memory demand and never count cached bytes twice."""
        require(bool(self.uuid) and self.uuid == self.expected_uuid, "assigned GPU changed")
        require(self.ram_limit-self.ram_current >= next_peak_bytes >= 0, "cgroup RAM guard")
        require(self.vram_free >= minimum_vram >= 0, "CUDA memory guard")
        require(self.seconds_left >= seconds_to_preserve > 0, "preservation lifetime guard")

    def admit(self, measured_peak_rss):
        require(bool(self.uuid) and self.uuid == self.expected_uuid and self.scheduler_exclusive is True,
                "scheduler GPU ownership or exclusivity unverified")
        require(self.gpu_idle is True and self.vram_free >= 18*GIB, "GPU busy or VRAM shortfall")
        require(measured_peak_rss > 0, "missing measured headroom")
        self.monitor(measured_peak_rss, 18*GIB, 54_000)
        require(self.box_free >= ARCHIVE_BYTES, "Box capacity")


class Scratch:
    """Physically reserve private quota and release chunks before writes."""
    def __init__(self, root, size=SCRATCH_BYTES):
        require(root.is_dir() and root.stat().st_mode & 0o077 == 0 and
                root.stat().st_uid == os.getuid(), "scratch directory must be private")
        self.root = root
        self.remaining = size
        self.file = tempfile.TemporaryFile(dir=root)
        try:
            os.posix_fallocate(self.file.fileno(), 0, size)
            self.file.flush()
            os.fsync(self.file.fileno())
            require(os.fstat(self.file.fileno()).st_blocks*512 >= size, "scratch quota not reserved")
        except BaseException:
            self.file.close()
            raise

    def before_write(self, maximum):
        require(0 < maximum <= self.remaining, "private scratch budget exhausted")
        remaining = self.remaining-maximum
        self.file.truncate(remaining)
        self.file.flush()
        os.fsync(self.file.fileno())
        require(shutil.disk_usage(self.root).free >= maximum, "scratch write headroom")
        self.remaining = remaining

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.file.close()


def transfer_budget(upload_bps, verify_bps, seconds_per_object, retry_seconds, objects):
    require(all(math.isfinite(v) and v > 0 for v in (upload_bps, verify_bps))
            and seconds_per_object >= 0 and retry_seconds > 0 and objects >= 1208,
            "missing representative transfer measurement")
    estimate = (ARCHIVE_BYTES/upload_bps + ARCHIVE_BYTES/verify_bps +
                objects*seconds_per_object + retry_seconds)
    require(math.isfinite(estimate) and estimate <= 7200, "archive transfer budget")
    return estimate


def _safe_name(name):
    p = PurePosixPath(name)
    require(not p.is_absolute() and ".." not in p.parts and p.as_posix() == name and
            bool(p.parts) and not any(ch in name for ch in "\r\n\0"), "invalid archive path")


def archive_batch(root, names, remote, timeout, run=subprocess.run):
    """Upload committed objects only. Retry against the same immutable destination."""
    require(math.isfinite(timeout) and timeout > 0, "invalid archive timeout")
    require(remote.startswith("ore_ms:") and bool(remote[len("ore_ms:"):].strip("/")),
            "project Box destination required")
    names = sorted(set(names))
    require(bool(names) and "SHA256SUMS" not in names, "empty batch or reserved name")
    manifest = {}
    for name in names:
        _safe_name(name)
        path = root/name
        require(path.is_file() and path.resolve().is_relative_to(root.resolve()) and
                not path.is_symlink() and not name.endswith(".partial"), "uncommitted archive source")
        manifest[name] = sha(path)
    with tempfile.TemporaryDirectory(dir=root.parent) as tmp:
        tmp = Path(tmp)
        readback = tmp/"readback"
        selection = tmp/"files"
        selection.write_text("".join(name+"\n" for name in names))
        deadline = time.monotonic()+timeout

        def invoke(*args):
            remaining = deadline-time.monotonic()
            require(remaining > 0, "archive deadline expired")
            run(["rclone", *map(str, args), "--retries", "1"],
                check=True, timeout=remaining)

        invoke("copy", root, remote, "--files-from-raw", selection, "--ignore-existing", "--immutable")
        invoke("copy", remote, readback, "--files-from-raw", selection)
        for name, digest in manifest.items():
            require((readback/name).is_file() and sha(readback/name) == digest,
                    f"Box read-back mismatch: {name}")
            require(time.monotonic() < deadline, "archive verification deadline expired")
        seal = tmp/"SHA256SUMS"
        seal.write_text("".join(f"{digest}  {name}\n" for name, digest in manifest.items()))
        invoke("copy", tmp, remote, "--include", "/SHA256SUMS", "--ignore-existing", "--immutable")
        restored = tmp/"restored.sha256"
        invoke("copyto", remote.rstrip("/")+"/SHA256SUMS", restored)
        require(sha(restored) == sha(seal), "Box manifest read-back mismatch")
    return manifest


def supervise(guard, observations, persist, seal_failure, finish, monitor, *, stop=None):
    """Drive a solver adapter's rows. Never continue after failure or extend sampling.

    persist(row, event) durably writes the step and the requested frame/checkpoint.
    It returns (frame_sha, frame_bytes, checkpoint_sha) on an export.
    seal_failure(error, pending) preserves the last sealed prefix and failure detail.
    finish() supplies the sampling spectrum, eta and independent witness result.
    monitor() samples resource guards before each native advance.
    """
    try:
        rows = iter(observations)
        while guard.next_index <= 1200:
            if stop is not None and stop():
                return None
            monitor()
            try:
                row, elapsed, seconds_left, reference = next(rows)
            except StopIteration as exc:
                raise Abort("native adapter ended before terminal target") from exc
            event = guard.observe(row, elapsed, seconds_left, reference)
            receipt = persist(row, event)
            if event:
                require(isinstance(receipt, tuple) and len(receipt) == 3, "missing durable receipt")
                guard.commit(*receipt)
        return guard.finish(*finish())
    except (Exception, KeyboardInterrupt) as error:
        seal_failure(error, guard.pending)
        raise


def preserve_failure(root, error, pending, checkpoint, digest, committed):
    """Seal an abort record before any copy. Keep the local checkpoint on Box failure.

    The caller supplies only objects from its verified, committed ledger prefix.
    The checkpoint may be absent before the first scheduled saved state.
    """
    names = sorted(set(committed))
    for name in names:
        _safe_name(name)
        require(not name.endswith(".partial") and (root/name).is_file(), "invalid committed prefix")
    if checkpoint is not None:
        require(checkpoint in names and is_digest(digest) and sha(root/checkpoint) == digest,
                "unsealed failure checkpoint")
    temp = root/"failure.json.partial"
    final = root/"failure.json"
    require(not final.exists(), "failure receipt already sealed")
    with temp.open("x") as stream:
        json.dump(dict(reason=str(error), opportunity=pending, checkpoint=checkpoint,
                       sha256=digest, committed=names), stream, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temp, final)
    directory = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)
    return names + [final.name]
