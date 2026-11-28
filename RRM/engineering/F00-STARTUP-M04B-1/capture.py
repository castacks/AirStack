"""Bounded startup records. No ROS, process signalling, or vehicle APIs."""
import base64
import json
import os
from pathlib import Path
import time


class Records:
    def __init__(self, path, limit=64*1024*1024):
        self.file=Path(path).open('xb')
        self.limit=limit
        self.count=self.bytes=0
        self.put('capture_start',dict(limit_bytes=limit))

    def put(self,kind,data):
        row=dict(sequence=self.count,receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),kind=kind,data=data)
        raw=(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n').encode()
        if len(raw)>131072 or self.bytes+len(raw)>self.limit:
            raise ValueError('CAPTURE_BYTE_LIMIT')
        self.file.write(raw);self.file.flush()
        self.count+=1;self.bytes+=len(raw)

    def close(self):
        self.file.flush();os.fsync(self.file.fileno());self.file.close()


def marker(path,data):
    with Path(path).open('x') as file:
        json.dump(data,file,allow_nan=False);file.flush();os.fsync(file.fileno())


def process_event(writer,kind,event):
    action=event.action
    detail=getattr(action,'process_details',{})
    data=dict(pid=getattr(event,'pid',None),name=getattr(event,'process_name',None),
              cmd=[str(x) for x in detail.get('cmd',[])],returncode=getattr(event,'returncode',None))
    if kind=='process_io':
        data.update(stream='stdout' if event.from_stdout else 'stderr' if event.from_stderr else 'stdin',raw_base64=base64.b64encode(event.text).decode())
    writer.put(kind,data)
