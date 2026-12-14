"""True-vs-estimated pose divergence (ATE) from a recorded episode bag.

The attack-effect metric for the paper (Table 3 / Fig. 6 / the search objective J):
how far the post-EKF state estimate drifts from ground truth. A faithful sensor
spoof corrupts the estimate below the EKF, so this gap grows under attack while the
clean twin stays near zero (its residual is the per-scene baseline to subtract).

Runs INSIDE the robot container (needs the ROS env to deserialize messages), like
verify_bag.py: reads /ws2/ground_truth/pose (truth) and
/robot_1/odometry_conversion/odometry (estimate), interpolates the estimate onto the
ground-truth stamps over the airborne segment, and writes pose_divergence.json next
to result.json. Frames are compared raw (no alignment); pair with the clean twin.
"""
import bisect
import json
import math
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

GT='/ws2/ground_truth/pose'
EST='/robot_1/odometry_conversion/odometry'
AIRBORNE_Z=0.3  # skip the grounded lead-in and post-landing settle


def _stamp(header):
    return header.stamp.sec+header.stamp.nanosec*1e-9


def _read(bagdir):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bagdir),storage_id='mcap'),
                rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[GT,EST]))
    gt=[];est=[]
    while reader.has_next():
        topic,data,_=reader.read_next()
        if topic==GT:
            m=deserialize_message(data,PoseStamped)
            gt.append((_stamp(m.header),[m.pose.position.x,m.pose.position.y,m.pose.position.z]))
        elif topic==EST:
            m=deserialize_message(data,Odometry);p=m.pose.pose.position
            est.append((_stamp(m.header),[p.x,p.y,p.z]))
    gt.sort();est.sort()
    return gt,est


def divergence(bagdir):
    gt,est=_read(bagdir)
    et=[e[0] for e in est]

    def estimate_at(t):  # linear interpolation of the estimate position at time t
        i=bisect.bisect_left(et,t)
        if i==0 or i>=len(et):return None
        t0,p0=est[i-1];t1,p1=est[i]
        a=0. if t1==t0 else (t-t0)/(t1-t0)
        return [p0[k]+a*(p1[k]-p0[k]) for k in range(3)]

    paired=[(t,g,estimate_at(t)) for t,g in gt]
    paired=[(t,g,e) for t,g,e in paired if e is not None]  # within the estimate's time span
    air=[(t,g,e) for t,g,e in paired if g[2]>=AIRBORNE_Z]  # the flight segment
    base={'topic_truth':GT,'topic_estimate':EST,'gt_samples':len(gt),'est_samples':len(est),
          'aligned_airborne_samples':len(air)}
    if not air:
        return {**base,'frame_offset_m':None,'airborne_duration_s':None,
                **{f'pose_divergence_{s}_m':None for s in ('mean','rmse','max','final')},
                **{f'pose_divergence_raw_{s}_m':None for s in ('mean','rmse','max','final')}}
    # The estimate frame's origin sits at the spawn (local odometry), so it differs from
    # the world GT frame by a constant offset. Measure that offset in the first ~2 s of the
    # recording — grounded at the spawn, genuinely before any attack ramp (which starts
    # seconds into the flight) — and subtract it, so the reported divergence is the
    # attack-induced DRIFT (clean ~0) rather than the frame-origin gap. Measuring it from
    # the airborne window instead would fold in early drift, since takeoff finishes after
    # the attack onset.
    t0=paired[0][0]
    early=[(g,e) for t,g,e in paired if t-t0<=2.]
    if len(early)<10:early=[(g,e) for _,g,e in paired[:10]]
    offset=[sum(g[k]-e[k] for g,e in early)/len(early) for k in range(3)]
    raw=[math.sqrt(sum((g[k]-e[k])**2 for k in range(3))) for _,g,e in air]
    aln=[math.sqrt(sum((g[k]-(e[k]+offset[k]))**2 for k in range(3))) for _,g,e in air]

    def stats(x,prefix):
        n=len(x)
        return {f'{prefix}_mean_m':sum(x)/n,f'{prefix}_rmse_m':math.sqrt(sum(v*v for v in x)/n),
                f'{prefix}_max_m':max(x),f'{prefix}_final_m':x[-1]}

    return {**base,'frame_offset_m':math.sqrt(sum(o*o for o in offset)),
            'airborne_duration_s':air[-1][0]-air[0][0],
            **stats(aln,'pose_divergence'),      # primary: drift after removing the frame offset
            **stats(raw,'pose_divergence_raw')}  # reference: raw gap incl. frame offset


if __name__=='__main__':
    bagdir=Path(sys.argv[1])  # the 'bag' directory holding the .mcap
    try:
        result=divergence(bagdir)
    except Exception as exc:  # never abort the episode on an analysis failure
        result={'error':str(exc)[:400],'pose_divergence_rmse_m':None}
    (bagdir.parent/'pose_divergence.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
