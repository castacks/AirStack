"""Wide raw rays retain every row/score through fast decode and translation."""
import time,struct,copy
import numpy as np
from sensor_msgs.msg import PointCloud2,PointField
from sensor_msgs_py import point_cloud2
from raven_nav.peer_state import PeerState
from coordination_bringup.frame_utils import transform_point_cloud2,rotate_vector,global_enu_to_local_batch

def test_raw_ray_decode_and_translation_parity():
    rng=np.random.default_rng(3)
    
    for n in [0,1,5000,40000]:
     names=['x','y','z','dx','dy','dz']+[f'sim_{i}' for i in range(50)]
     a=rng.normal(size=(n,len(names))).astype('float32')
     msg=PointCloud2(height=1,width=n,point_step=len(names)*4,row_step=n*len(names)*4,is_dense=True)
     msg.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(names)];msg.data=a.tobytes()
     t=time.perf_counter(); pts=list(point_cloud2.read_points(msg,field_names=tuple(names),skip_nans=True)); old=np.array([list(p) for p in pts],dtype=np.float64).reshape(n,len(names));old_time=time.perf_counter()-t
     t=time.perf_counter();new=PeerState()._parse_shared_rays(msg,np.array([1.,2.,3.]),0.);new_time=time.perf_counter()-t
     np.testing.assert_array_equal(new.origins,global_enu_to_local_batch(old[:,:3],np.array([1.,2.,3.]),local_alt_ground=0.))
     np.testing.assert_array_equal(new.dirs,old[:,3:6].astype('float32'));np.testing.assert_array_equal(new.scores,old[:,6:].astype('float32'))
     t=time.perf_counter();out=transform_point_cloud2(msg,12.345,-15.123,8.654);fast_time=time.perf_counter()-t
     expected=bytearray(msg.data)
     t=time.perf_counter()
     for i in range(n):
      for col,delta in enumerate([12.345,-15.123,8.654]):
       offset=i*msg.point_step+col*4;v,=struct.unpack_from('<f',expected,offset);struct.pack_into('<f',expected,offset,v+delta)
     slow_time=time.perf_counter()-t
     assert bytes(out.data)==bytes(expected);assert bytes(msg.data)==a.tobytes()
     print(dict(rows=n,decode_old_s=old_time,decode_new_s=new_time,transform_old_s=slow_time,transform_new_s=fast_time),flush=True)
    # Non-dense cloud NaN filtering matches the previous decoder.
    msg.is_dense=False;a[2,8]=np.nan;msg.data=a.tobytes()
    old=np.array([list(p) for p in point_cloud2.read_points(msg,field_names=tuple(names),skip_nans=True)],dtype=np.float64)
    new=PeerState()._parse_shared_rays(msg,np.zeros(3),0.)
    np.testing.assert_array_equal(new.scores,old[:,6:].astype('float32'))
    print('Exact row/score parity, NaN filtering, unchanged input and byte-exact translation passed')
