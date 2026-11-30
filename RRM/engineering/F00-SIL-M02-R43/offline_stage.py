"""Stage exact R37 bytes into a NEW offline prefix; never load or activate."""
import hashlib
import io
from pathlib import Path, PurePosixPath
import shutil
import tarfile

R37_SHA = "151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5"


def stage(archive, destination, write=None):
    payload = Path(archive).read_bytes()
    if hashlib.sha256(payload).hexdigest() != R37_SHA:
        raise ValueError("ARCHIVE_HASH")
    destination = Path(destination)
    # Existing paths are never modified, including a dangling symlink.
    if destination.exists() or destination.is_symlink():
        raise ValueError("PREFIX_EXISTS")
    with tarfile.open(fileobj=io.BytesIO(payload), mode='r:gz') as tf:
        members = tf.getmembers()
        if len({m.name for m in members}) != len(members):
            raise ValueError('DUPLICATE_MEMBER')
        for m in members:
            p = PurePosixPath(m.name)
            if not m.isfile() or p.is_absolute() or '..' in p.parts or p.parts[0] != 'package':
                raise ValueError('UNSAFE_MEMBER')
        sums = tf.extractfile('package/SHA256SUMS').read().decode().splitlines()
        expected = {name: digest for digest, name in (line.split('  ', 1) for line in sums)}
        files = {m.name.removeprefix('package/'): tf.extractfile(m).read() for m in members}
        if set(files) - {'SHA256SUMS'} != set(expected):
            raise ValueError('UNCOVERED_MEMBER')
        for name, digest in expected.items():
            if hashlib.sha256(files[name]).hexdigest() != digest:
                raise ValueError('MEMBER_HASH')
    destination.mkdir(mode=0o700)
    try:
        for name, content in files.items():
            path = destination / name
            path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            if write is None:
                with path.open('xb') as f:
                    f.write(content)
            else:
                write(path, content)
    except BaseException:
        shutil.rmtree(destination)
        raise
    return len(expected)
