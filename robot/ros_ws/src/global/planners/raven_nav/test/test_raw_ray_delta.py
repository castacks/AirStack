"""Lossless row reconstruction and acknowledged transport in the deployment image."""
import copy,time,json
from types import SimpleNamespace as S
import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2,PointField
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from coordination_bringup.ray_delta import snapshot,encode_delta,RayDeltaReceiver
from coordination_bringup.map_stream import MapStream
from raven_nav.peer_state import PeerState


def cloud(a, stamp=1):
    names=['x','y','z','dx','dy','dz']+[f'sim_{i}' for i in range(a.shape[1]-6)]
    m=PointCloud2(height=1,width=len(a),point_step=a.shape[1]*4,row_step=a.nbytes,is_dense=True)
    m.header.stamp=Time(sec=stamp);m.header.frame_id='map'
    m.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(names)]
    m.data=a.astype('<f4').tobytes();return m


def test_add_change_remove_reorder_empty_and_base_recovery():
    a=np.random.default_rng(7).normal(size=(4000,56)).astype('float32')
    delivered=[]; receiver=RayDeltaReceiver(lambda s:s=='robot_1',lambda s,m:delivered.append(m))
    base=None;lengths=[]
    variants=[a,a.copy(),np.r_[a,a[:5]],a[:3000].copy(),a[:3000][::-1].copy(),a[:0],a]
    variants[1][300,12]=.999
    for rev,arr in enumerate(variants,1):
        m=cloud(arr,rev);packet,newbase=encode_delta(snapshot('robot_1',m),base)
        assert receiver(packet)=='robot_1'
        assert delivered[-1] == m
        if rev==2: assert len(packet)<len(m.data)*.02
        lengths.append(len(packet));base=newbase
    # A new receiver cannot apply a delta based on another receiver's state.
    packet,_=encode_delta(snapshot('robot_1',cloud(a,8)),base)
    other=RayDeltaReceiver(lambda s:True,lambda *args:None)
    with pytest.raises(ValueError,match='base mismatch'):other(packet)
    full,_=encode_delta(snapshot('robot_1',cloud(a,8)),None);assert other(full)=='robot_1'
    corrupt=bytearray(full);corrupt[-1]^=1
    with pytest.raises(ValueError,match='checksum'):other(bytes(corrupt))
    denied=RayDeltaReceiver(lambda s:False,lambda *args:pytest.fail('must not deliver'))
    with pytest.raises(ValueError,match='accepted live peer'):denied(full)


def test_stream_two_receivers_exact_full_and_delta():
    a=np.random.default_rng(2).normal(size=(40000,56)).astype('float32')
    outputs=[[],[]];sizes=[[],[]];receivers=[]
    for i in range(2):
        receive=RayDeltaReceiver(lambda s:True,lambda s,m,i=i:outputs[i].append(m))
        receivers.append(MapStream(receive,lambda *args:None,lambda s:True,host='127.0.0.1',port=0,
            interval=.02,protocol='raven-raw-ray-delta-v1'))
    tx=MapStream(lambda b:'unused',lambda direction,peer,payload,*args:sizes[int(peer[-1])-2].append(payload),
        lambda s:True,host='127.0.0.1',port=0,interval=.02,encode=encode_delta,protocol='raven-raw-ray-delta-v1')
    try:
        for i,r in enumerate(receivers):tx.peer(f'robot_{i+2}',r.endpoint())
        first=cloud(a,1);tx.snapshot(snapshot('robot_1',first))
        deadline=time.monotonic()+15
        while not all(outputs) and time.monotonic()<deadline:time.sleep(.02)
        assert all(outputs)
        b=a.copy();b[5,10]=.987;b=np.r_[b,b[:3]];second=cloud(b,2)
        tx.snapshot(snapshot('robot_1',second));deadline=time.monotonic()+15
        while not all(len(o)>=2 for o in outputs) and time.monotonic()<deadline:time.sleep(.02)
        for o in outputs:
            assert o[-1] == second
            decoded=PeerState()._parse_shared_rays(o[-1],np.zeros(3),0.)
            np.testing.assert_array_equal(decoded.scores,b[:,6:])
        assert all(len(v)>=2 and v[-1]<v[0]*.03 for v in sizes)
    finally:
        tx.close()
        for r in receivers:r.close()


def test_local_file_ingestion_waits_for_live_peer_then_acks(monkeypatch,tmp_path):
    import json
    from coordination_bringup.map_snapshot import write_received_rays
    from raven_nav.raven_nav_node import RavenNavNode
    monkeypatch.setenv('RAVEN_MAP_SNAPSHOT_DIR',str(tmp_path))
    peer=PeerState();acks=[]
    node=S(_boot_enu=np.zeros(3),_alt_ground=0.,_robot_name='robot_2',_ray_received_files={},
        _peer_state=peer,_PEER_TTL_S=8.,_ray_ack_pub=S(publish=lambda m:acks.append(json.loads(m.data))),
        get_clock=lambda:S(now=lambda:S(nanoseconds=120_000_000_000)))
    a=np.random.default_rng(4).normal(size=(100,56)).astype('float32');m=cloud(a,5)
    write_received_rays('robot_2','robot_1',serialize_message(m))
    RavenNavNode._poll_received_raw_rays(node)
    assert not acks and 'robot_1' not in peer.peer_rays
    peer.peer_last_seen['robot_1']=119.0  # Same simulated clock as _on_peer_profile, not wall time.
    RavenNavNode._poll_received_raw_rays(node)
    assert acks[-1]=={'source_robot':'robot_1','revision':5_000_000_000}
    np.testing.assert_array_equal(peer.peer_rays['robot_1'].scores,a[:,6:])
    assert peer.peer_ray_updates['robot_1']==1
    # File polling and retransmission must not fabricate new cloud freshness.
    before=peer.peer_ray_received_at['robot_1']
    write_received_rays('robot_2','robot_1',serialize_message(m))
    RavenNavNode._poll_received_raw_rays(node)
    assert peer.peer_ray_received_at['robot_1']==before
    assert peer.peer_ray_updates['robot_1']==1
    # An empty replacement clears previous rays, including the final removals.
    write_received_rays('robot_2','robot_1',serialize_message(cloud(a[:0],6)))
    RavenNavNode._poll_received_raw_rays(node)
    assert len(peer.peer_rays['robot_1'].scores)==0


def test_received_raw_rays_reject_stale_sim_time_peer(monkeypatch,tmp_path):
    from coordination_bringup.map_snapshot import write_received_rays
    from raven_nav.raven_nav_node import RavenNavNode
    monkeypatch.setenv('RAVEN_MAP_SNAPSHOT_DIR',str(tmp_path))
    peer=PeerState();peer.peer_last_seen['robot_1']=100.;acks=[]
    node=S(_boot_enu=np.zeros(3),_alt_ground=0.,_robot_name='robot_2',_ray_received_files={},
        _peer_state=peer,_PEER_TTL_S=8.,_ray_ack_pub=S(publish=acks.append),
        get_clock=lambda:S(now=lambda:S(nanoseconds=120_000_000_000)))
    write_received_rays('robot_2','robot_1',serialize_message(cloud(np.ones((2,8),np.float32),5)))
    RavenNavNode._poll_received_raw_rays(node)
    assert not acks and not peer.peer_rays
