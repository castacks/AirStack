import json
import struct
import pytest
from coordination_msgs.msg import PeerProfile
from rclpy.serialization import serialize_message
from coordination_bringup.bandwidth import profile_fields, BandwidthRecorder
from summarize_gossip_bytes import summarize

@pytest.mark.parametrize('n', range(16))
def test_cdr_offsets(n):
    m = PeerProfile(robot_name='r'*(n+1), source=1, heading=18.75)
    m.gps_fix.header.frame_id='a'*(n//2)
    m.gps_fix.header.stamp.sec=123456
    m.waypoint.header.frame_id='map'+'x'*n
    assert not profile_fields(m)['valid_waypoint']
    m.waypoint.header.stamp.sec=987654
    m.waypoint.pose.orientation.w=0.8125
    b=serialize_message(m)
    f=profile_fields(m)
    start=b.index(struct.pack('<i',123456))
    wp=b.index(struct.pack('<i',987654))
    end=b.index(struct.pack('<d',0.8125))+8
    assert b[end]==1 and b[wp-8:wp]==struct.pack('<d',18.75)
    assert (wp-start,end-wp)==(f['pose_bytes'],f['waypoint_bytes'])

def test_action_window_and_relays(tmp_path):
    d=tmp_path/'raven_results'
    d.mkdir()
    (d/'robot_1.json').write_text(json.dumps(dict(method='lvlm',mission_start_ts=25)))
    (d/'lvlm_window_robot_1.json').write_text(json.dumps(dict(start=10,end=310)))
    rec=BandwidthRecorder(tmp_path/'gossip_bandwidth_robot_1.jsonl','robot_1')
    m=PeerProfile(robot_name='robot_1')
    for t,direction,hops in [(9,'tx',0),(11,'tx',0),(15,'rx',0),(309,'tx',1),(311,'rx',1)]:
        m.relay_hops=hops
        rec.record(direction,m,len(serialize_message(m)),int(t*1e9),0)
    rec.file.close()
    fleet=summarize(tmp_path)['fleet']
    assert fleet['tx']['messages']==2 and fleet['rx']['messages']==1
    for kind in ['direct','relay']:
        assert fleet['tx']['profile_fields'][kind]['pose_bytes']==profile_fields(m)['pose_bytes']
    assert fleet['rx']['profile_fields']['direct']['valid_waypoint']==0


def test_rejection_is_logged_without_ack():
    import socket
    from coordination_bringup.map_stream import MapStream
    errors, traffic = [], []
    def reject(packet):
        raise ValueError('missing live profile')
    stream = MapStream(reject, lambda *args: traffic.append(args), lambda _: True,
                       host='127.0.0.1', port=0, diagnostic=errors.append)
    try:
        for _ in range(2):
            a, b = socket.socketpair()
            with a:
                a.sendall(struct.pack('!Q', 1) + b'x')
                stream._read(b)
                assert a.recv(1) == b''
        assert len(errors) == 1 and 'missing live profile' in errors[0]
        assert len(traffic) == 2 and all(row[-1] is False for row in traffic)
    finally:
        stream.close()


def test_lvlm_gate(tmp_path, monkeypatch):
    from pathlib import Path
    monkeypatch.setenv('ROBOT_NAME','robot_1')
    monkeypatch.delenv('NUM_ROBOTS', raising=False)
    (tmp_path/'robot_1.json').write_text(json.dumps(dict(method='lvlm',num_odom_samples=50,path_length_m=20)))
    (tmp_path/'lvlm_window_robot_1.json').write_text(json.dumps(dict(start=10,end=310)))
    ledger=tmp_path/'gossip_bandwidth_robot_1.jsonl'
    rec=BandwidthRecorder(ledger,'robot_1')
    for i in (1,2,3):
        m=PeerProfile(robot_name=f'robot_{i}')
        m.gps_fix.status.status=0
        m.waypoint.header.stamp.sec=20
        rec.record('tx' if i==1 else 'rx',m,len(serialize_message(m)),20_000_000_000,0)
    rec.file.close()
    gate=(Path(__file__).parents[1]/'check_lvlm_traffic_trial.py').read_text()
    gate=gate.replace('/root/.cache/raven_results',str(tmp_path)).replace('/tmp/gossip_',str(tmp_path)+'/gossip_')
    exec(gate,{})
    ledger.write_text(''.join(ledger.read_text().splitlines(True)[:2]))
    with pytest.raises(AssertionError,match='missing GPS'):
        exec(gate,{})
