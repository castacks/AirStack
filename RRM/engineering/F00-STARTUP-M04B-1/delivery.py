#!/usr/bin/env python3
"""Verify or extract the source-only review bundle into a NEW offline directory.

Never applies protected changes, builds, runs Docker/ROS, or starts a service.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path,PurePosixPath
import tarfile


def verify(archive):
    with tarfile.open(archive,'r:gz') as tar:
        members=tar.getmembers()
        names=[m.name for m in members]
        if len(names)!=len(set(names)) or len(names)>100:raise ValueError('ARCHIVE_DUPLICATE_OR_SIZE')
        if any(not m.isfile() or PurePosixPath(m.name).is_absolute() or '..' in PurePosixPath(m.name).parts or m.size>1048576 for m in members):raise ValueError('UNSAFE_ARCHIVE')
        data={m.name:tar.extractfile(m).read() for m in members}
    index=json.loads(data.pop('DELIVERY_INDEX.json'))
    if set(index['files'])!=set(data):raise ValueError('FILE_SET_MISMATCH')
    if any(hashlib.sha256(raw).hexdigest()!=index['files'][name] for name,raw in data.items()):raise ValueError('PAYLOAD_HASH_MISMATCH')
    return index,data


def extract(archive,destination):
    index,data=verify(archive)
    dest=Path(destination)
    if dest.exists():raise ValueError('DESTINATION_MUST_BE_NEW')
    dest.mkdir(parents=True)
    for name,raw in data.items():
        p=dest/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(raw)
    (dest/'DELIVERY_INDEX.json').write_text(json.dumps(index,indent=2)+'\n')
    return index


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('archive');parser.add_argument('--extract');args=parser.parse_args()
    result=extract(args.archive,args.extract) if args.extract else verify(args.archive)[0]
    print(json.dumps(dict(status='VERIFIED_SOURCE_DELIVERY_ONLY',files=len(result['files']))))
