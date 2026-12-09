"""Lossless stable-row updates for full raw PointCloud2 snapshots.

Bases advance only after the stream receiver acknowledges reconstruction. A new
session or failed acknowledgement causes a full snapshot. No ray filtering,
quantization or score changes. Geometry plus duplicate occurrence identifies each ray. An explicit row order
removes disappeared rays and preserves arbitrary producer ordering exactly.
"""
import copy
import hashlib
import json
import struct
import threading
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2

MAGIC = b'RAYD1'

def _digest(data):
    return hashlib.sha256(data).hexdigest()

def snapshot(source, cloud):
    meta = json.dumps({'source': source}, separators=(',', ':')).encode()
    return struct.pack('!I', len(meta)) + meta + serialize_message(cloud)

def _snapshot(data):
    size, = struct.unpack_from('!I', data)
    source = json.loads(data[4:4+size])['source']
    return source, deserialize_message(data[4+size:], PointCloud2)

def encode_delta(data, base):
    source, cloud = _snapshot(data)
    if cloud.height != 1 or cloud.row_step != cloud.width * cloud.point_step:
        raise ValueError('ray delta requires an unorganized packed cloud')
    raw = bytes(cloud.data)
    if len(raw) != cloud.row_step or cloud.point_step <= 0:
        raise ValueError('invalid raw ray cloud layout')
    schema = [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields]
    layout = (cloud.point_step, cloud.is_bigendian, schema)
    previous = base if base and base['source'] == source and base['layout'] == layout else None
    n, step = cloud.width, cloud.point_step
    if step < 24 or schema[:6] != [(name,4*i,7,1) for i,name in enumerate(('x','y','z','dx','dy','dz'))]:
        raise ValueError('raw ray identity requires six float32 geometry fields')
    old_keys = previous['keys'] if previous else {}
    old_rows = previous['rows'] if previous else {}
    next_id = previous['next_id'] if previous else 0
    keys, rows, order, changed_ids, changed_rows, duplicates = {}, {}, [], [], [], {}
    for i in range(n):
        row = raw[i*step:(i+1)*step]
        geometry = row[:24]
        occurrence = duplicates.get(geometry,0)
        duplicates[geometry] = occurrence+1
        key = (geometry,occurrence)
        identity = old_keys.get(key)
        if identity is None:
            identity = next_id
            next_id += 1
        if identity >= 2**32:
            raise ValueError('ray identity exhausted; start new full session')
        keys[key], rows[identity] = identity, row
        order.append(identity)
        if old_rows.get(identity) != row:
            changed_ids.append(identity)
            changed_rows.append(row)
    template = copy.copy(cloud)
    template.data = b''
    header = {'source': source, 'base': previous['digest'] if previous else None,
              'digest': _digest(raw), 'count': len(changed_ids), 'template': len(serialize_message(template))}
    metadata = json.dumps(header, separators=(',', ':')).encode()
    packet = (MAGIC + struct.pack('!I', len(metadata)) + metadata + serialize_message(template)
              + np.asarray(order,dtype='<u4').tobytes()
              + np.asarray(changed_ids,dtype='<u4').tobytes() + b''.join(changed_rows))
    return packet, {'source':source, 'layout':layout, 'raw':raw, 'digest':header['digest'],
                    'keys':keys, 'rows':rows, 'next_id':next_id}

class RayDeltaReceiver:
    def __init__(self, accept, receive):
        self.accept, self.receive = accept, receive
        self.bases = {}
        self.lock = threading.Lock()

    def __call__(self, packet):
        if len(packet) < 9 or packet[:5] != MAGIC:
            raise ValueError('invalid raw ray delta protocol')
        size, = struct.unpack_from('!I', packet, 5)
        h = json.loads(packet[9:9+size]);source = h['source']
        if not self.accept(source):
            raise ValueError('raw ray source is not an accepted live peer')
        off = 9+size
        cloud = deserialize_message(packet[off:off+h['template']], PointCloud2)
        off += h['template']; n, step = cloud.width, cloud.point_step
        if cloud.height != 1 or step <= 0 or cloud.row_step != n*step:
            raise ValueError('invalid reconstructed raw ray layout')
        count = int(h['count'])
        if count < 0 or len(packet)-off != 4*n+count*(4+step):
            raise ValueError('truncated raw ray delta')
        order = np.frombuffer(packet[off:off+4*n], '<u4')
        off += 4*n
        ids = np.frombuffer(packet[off:off+4*count], '<u4')
        if len(set(ids.tolist())) != count or len(set(order.tolist())) != n:
            raise ValueError('invalid raw ray row identities')
        changed = packet[off+4*count:]
        with self.lock:
            base = self.bases.get(source)
            if h['base'] is not None and (base is None or base[0] != h['base']):
                raise ValueError('raw ray base mismatch; full resync required')
            rows = dict(base[1]) if h['base'] is not None else {}
            for j,identity in enumerate(ids.tolist()):
                rows[identity] = changed[j*step:(j+1)*step]
            try:
                rows = {identity:rows[identity] for identity in order.tolist()}
            except KeyError as exc:
                raise ValueError('missing raw ray row; full resync required') from exc
            raw = b''.join(rows.values())
            if _digest(raw) != h['digest']:
                raise ValueError('raw ray reconstruction checksum mismatch')
            cloud.data = raw
            # Consumer must finish applying the reconstructed cloud before ACK.
            self.receive(source, cloud)
            self.bases[source] = (h['digest'], rows)
        return source
