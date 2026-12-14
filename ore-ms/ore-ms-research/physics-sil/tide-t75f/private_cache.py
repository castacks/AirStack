"""Inspect or release clean cached pages of this workflow's named engineering outputs."""
import argparse
import ctypes
import json
import mmap
import os
from pathlib import Path
import stat

PARENTS = (
    Path("/tmp/t75b/readback"),
    Path("/tmp/t75b/legacy"),
    Path("/tmp/t75e/fixture"),
    Path("/tmp/t75e/fixture-sealed"),
    Path("/tmp/t75e/fixture-isolated"),
    Path("/tmp/t75e/probe"),
    Path("/tmp/t75f/diagnostic"),
)
PAGE = os.sysconf("SC_PAGE_SIZE")
LIBC = ctypes.CDLL(None,use_errno=True)
LIBC.mincore.argtypes = (ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p)
LIBC.mincore.restype = ctypes.c_int


def resident(fd, length):
    # ACCESS_COPY creates a private mapping. Taking the pointer faults no file pages.
    with mmap.mmap(fd,length,access=mmap.ACCESS_COPY) as mm:
        vector = ctypes.create_string_buffer((length+PAGE-1)//PAGE)
        address = ctypes.addressof(ctypes.c_char.from_buffer(mm))
        if LIBC.mincore(address,length,vector) != 0:
            raise OSError(ctypes.get_errno(),"mincore")
        return min(length,sum(entry & 1 for entry in vector.raw)*PAGE)


def inspect(release):
    rows, seen = [], set()
    for root in PARENTS:
        if not root.is_dir() or root.resolve()!=root or root.stat().st_uid!=os.getuid():
            continue
        for path in sorted(root.rglob("*.pt")):
            if path.resolve()!=path:
                continue
            fd = os.open(path,os.O_RDONLY|os.O_NOFOLLOW)
            try:
                info = os.fstat(fd)
                inode = (info.st_dev,info.st_ino)
                if inode in seen or not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or not info.st_size:
                    continue
                seen.add(inode)
                before = resident(fd,info.st_size)
                if release and before:
                    # Linux drops clean pages when possible and leaves file contents intact.
                    os.posix_fadvise(fd,0,0,os.POSIX_FADV_DONTNEED)
                after = resident(fd,info.st_size) if release else before
                rows.append(dict(path=str(path),bytes=info.st_size,before=before,after=after))
            finally:
                os.close(fd)
    return dict(action="release clean private cache" if release else "inspect private cache",
                before=sum(r["before"] for r in rows),after=sum(r["after"] for r in rows),files=rows)


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--release",action="store_true")
    print(json.dumps(inspect(cli.parse_args().release),indent=2))
