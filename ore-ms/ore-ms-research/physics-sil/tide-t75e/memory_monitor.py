"""Sample the current cgroup while a bounded command runs."""
import json
from pathlib import Path
import subprocess
import sys
import time


def monitor(output, command):
    cgroup = Path("/sys/fs/cgroup"+Path("/proc/self/cgroup").read_text().strip().split(":")[-1])
    with output.open("x",buffering=1) as stream, subprocess.Popen(command) as child:
        while True:
            stat = dict(line.split() for line in (cgroup/"memory.stat").read_text().splitlines())
            fields = ("anon","file","inactive_file","file_dirty","file_writeback",
                      "slab_unreclaimable","kernel")
            row = dict(t=time.time(),current=int((cgroup/"memory.current").read_text()),
                       fields={key:int(stat[key]) for key in fields},
                       events=(cgroup/"memory.events").read_text(),
                       pressure=(cgroup/"memory.pressure").read_text())
            stream.write(json.dumps(row)+"\n")
            if (status := child.poll()) is not None:
                return status
            time.sleep(.25)


if __name__ == "__main__":
    sys.exit(monitor(Path(sys.argv[1]),sys.argv[2:]))
