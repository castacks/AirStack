"""Evaluate the fixed EXP-048 pilot using measured stereo and temporal pixels."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/"m04"))
sys.path.insert(0,str(HERE.parent/"tide-t87"))
sys.path.insert(0,str(HERE.parents[2]/"MAC-VO-main"/"Scripts"/"Setup"))
from audit_ms2_pilot import read_calibration

SEQ="_2021-08-06-11-23-45"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def quality(im):
    image=im.astype(float)/255
    u=cv2.Sobel(image,-1,1,0)/8
    v=cv2.Sobel(image,-1,0,1)/8
    a,b,d=(cv2.blur(z,(7,7)) for z in (u*u,u*v,v*v))
    return [float((a+d).mean()),float(((a+d-np.hypot(a-d,2*b))/2).mean())]


def motion(left,right,depth,k):
    p=cv2.goodFeaturesToTrack(left,200,.01,5)
    if p is None:
        return {"status":"no_corners"}
    q,s,_=cv2.calcOpticalFlowPyrLK(left,right,p,None,winSize=(21,21),maxLevel=3)
    back,sb,_=cv2.calcOpticalFlowPyrLK(right,left,q,None,winSize=(21,21),maxLevel=3)
    p,q=p[:,0],q[:,0]
    z=depth[p[:,1].astype(int),p[:,0].astype(int)]
    valid=(s[:,0]>0)&(sb[:,0]>0)&(np.linalg.norm(back[:,0]-p,axis=1)<=1)&np.isfinite(z)
    valid &= ((q>=0)&(q<right.shape[::-1])).all(axis=1)
    xyz=(np.c_[p[valid],np.ones(valid.sum())]@np.linalg.inv(k).T)*z[valid,None]
    q=q[valid].astype(float)
    result={"status":"insufficient_support","depth_supported_tracks":len(q)}
    if len(q)<8:
        return result
    cv2.setRNGSeed(980)
    ok,r,t,inlier=cv2.solvePnPRansac(xyz,q,k,None,iterationsCount=100,reprojectionError=2.,
                                   confidence=.99,flags=cv2.SOLVEPNP_EPNP)
    if not ok or inlier is None or len(inlier)<8:
        return result
    use=inlier[:,0]
    if np.linalg.matrix_rank(xyz[use]-xyz[use].mean(axis=0))<3:
        return result
    r,t=cv2.solvePnPRefineLM(xyz[use],q[use],k,None,r,t)
    projected=cv2.projectPoints(xyz[use],r,t,k,None)[0][:,0]
    pose=np.eye(4)
    pose[:3,:3]=cv2.Rodrigues(r)[0]
    pose[:3,3]=t[:,0]
    return result | {"status":"estimated","inliers":len(use),
                     "reprojection_median_px":float(np.median(np.linalg.norm(projected-q[use],axis=1))),
                     "T_destination_source":pose.tolist()}


def main(stage,out):
    cv2.setNumThreads(1)
    out.mkdir()
    source=stage/"pilot"/"sync_data"/SEQ
    calibration=read_calibration(source/"calib.npy")
    receipt={"sequence":SEQ,"protocol_sha256":sha(HERE/"PILOT_PROTOCOL.md"),"modes":{}}
    raw_manifest=json.loads((stage/"source-manifest.json").read_text())
    for modality in ("rgb","thr"):
        folder=source/modality
        timestamps=np.array([np.loadtxt(folder/f"img_{side}_timestamp.txt",dtype=np.int64)
                             for side in ("left","right")])
        assert np.all(np.diff(timestamps,axis=1)>0)
        k=np.array(calibration[f"K_{modality}L"]["values"])
        t=np.array(calibration[f"T_{modality}R"]["values"]).ravel()/1000
        np.testing.assert_array_equal(calibration[f"R_{modality}R"]["values"],np.eye(3))
        assert t[0]<0 and np.all(t[1:]==0) and np.linalg.det(k)>0
        baseline=-t[0]
        raw=[[cv2.imread(str(folder/f"img_{side}"/f"{i:06}.png"),cv2.IMREAD_UNCHANGED)
              for i in range(20)] for side in ("left","right")]
        frames=[]
        for i,row in enumerate(raw_manifest["records"]):
            assert row["stem"]==f"{i:06}"
            for j,side in enumerate(("left","right")):
                obs=row["cameras"][modality][side]
                image=raw[j][i]
                assert image is not None and image.shape==tuple(obs["shape"])
                assert str(image.dtype)==obs["dtype"] and timestamps[j,i]==obs["recorded_time_ns"]
                assert sha(folder/f"img_{side}"/f"{i:06}.png")==obs["sha256"]
            frames.append({"stem":row["stem"],"offset_ns":int(timestamps[1,i]-timestamps[0,i])})
        poses=np.stack([np.loadtxt(stage/"pilot"/"odom"/SEQ/modality/f"{i:06}.txt").reshape(4,4)
                        for i in range(20)])
        for pose in poses:
            np.testing.assert_allclose(pose[3],[0,0,0,1])
            np.testing.assert_allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-5)
            assert abs(np.linalg.det(pose[:3,:3])-1)<1e-5
        if modality=="rgb":
            images=[[cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in side] for side in raw]
        else:
            lo,hi=np.percentile(raw[0][0],[1,99])
            assert hi>lo
            images=[[np.uint8(np.clip((im-lo)*255/(hi-lo),0,255)) for im in side] for side in raw]
        stereo=cv2.StereoSGBM_create(minDisparity=0,numDisparities=128,blockSize=5,
                                      P1=200,P2=800,uniquenessRatio=10,disp12MaxDiff=1)
        intervals=[]
        for i,frame in enumerate(frames[:-1]):
            record={"source":frame["stem"],"destination":frames[i+1]["stem"],
                    "quality":quality(images[0][i]),"status":"outside_recorded_stereo_gate"}
            if abs(frame["offset_ns"])<=2000000:
                disparity=stereo.compute(images[0][i],images[1][i]).astype(np.float32)/16
                valid=disparity>0
                depth=np.divide(k[0,0]*baseline,disparity,out=np.full_like(disparity,np.nan),where=valid)
                file=out/f"{modality}-{i:06}-depth.npz"
                np.savez_compressed(file,depth_m=depth,valid=valid)
                record |= motion(images[0][i],images[0][i+1],depth,k)
                record |= {"depth_sha256":sha(file),"positive_depth_pixels":int(valid.sum())}
                if record["status"]=="estimated":
                    estimate=np.asarray(record["T_destination_source"])
                    reference=np.linalg.solve(poses[i+1],poses[i])
                    delta=estimate[:3,:3]@reference[:3,:3].T
                    record["nominal_rotation_error_deg"]=float(np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2,-1,1))))
                    record["nominal_translation_error_m"]=float(np.linalg.norm(estimate[:3,3]-reference[:3,3]))
            intervals.append(record)
        receipt["modes"][modality]={"K":k.tolist(),"baseline_m":float(baseline),"frames":frames,"intervals":intervals}
    (out/"pilot-results.json").write_text(json.dumps(receipt,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    main(args.stage,args.out)
