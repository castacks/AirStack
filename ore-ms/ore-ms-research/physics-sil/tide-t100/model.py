"""Fixed image-domain mappings and MS² geometry for T100."""
from dataclasses import dataclass
from itertools import combinations
import json
from pathlib import Path
import sys

import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE.parent/"tide-t99"),str(HERE.parent/"tide-t98")]
import feasibility as prior
from pilot_eval import motion,quality

BINS={"short":(0.,.35),"intermediate":(.35,.95),"long":(1.10,1.81)}
ENC={"rgb":("RGB-E0","RGB-E1"),"thr":("LWIR-E0",)}
SCALES={"moderate":.0055,"upper":.0113}
SEEDS=range(100100,100112)
AXIAL=np.linspace(0.,30.,1501)
COLUMN=np.linspace(0.,30.,4097)


def srgb_decode(x):
    return np.where(x<=.04045,x/12.92,((x+.055)/1.055)**2.4)


def srgb_encode(x):
    return np.where(x<=.0031308,12.92*x,1.055*x**(1/2.4)-.055)


def blend(raw,tx,valid,encoding):
    out=raw.copy()
    if not valid.any() or np.all(tx==1):
        return out
    top=np.iinfo(raw.dtype).max
    code=raw[valid].astype(float)/top
    if raw.ndim==3:
        tx=tx[:,[2,1,0]]  # OpenCV BGR
    else:
        tx=tx[:,3]
    linear=srgb_decode(code) if encoding=="RGB-E1" else code
    signal=linear+(1-tx)*(.75-linear)
    assert ((signal>=0)&(signal<=1)).all()
    encoded=srgb_encode(signal) if encoding=="RGB-E1" else signal
    out[valid]=np.rint(encoded*top).astype(raw.dtype)
    return out


def rectified_right(z,valid,k,baseline):
    rays=prior.rays(z.shape,k)
    projected=prior.project_depth(z,valid,rays,k,np.eye(3),np.array([-baseline,0,0]),z.shape)
    valid=np.isfinite(projected)
    return np.where(valid,projected,np.nan),valid


def medium(z,state,time):
    return np.interp(z,AXIAL,prior.slab_burden(AXIAL,state,time))


class Transport:
    def __init__(self,scale):
        self.scale=scale
        self.ext=max(b.extinction_ratio.max() for b in prior.optics.bands())
        self.table=np.concatenate([prior.transmissions(COLUMN[i:i+128],np.ones(len(COLUMN[i:i+128])),scale)
                                   for i in range(0,len(COLUMN),128)]) if 30*scale*self.ext<=.30 else self._domain_table()
        self.table[0]=1.

    def _domain_table(self):
        global_limit=.30/(self.scale*self.ext)
        self.grid=np.r_[COLUMN[COLUMN<global_limit],global_limit]
        # A one-ULP downward margin protects the T87 floating-point inequality.
        self.grid[-1]=np.nextafter(self.grid[-1],0.)
        return prior.transmissions(self.grid,np.ones(len(self.grid)),self.scale)

    def evaluate(self,column):
        grid=getattr(self,"grid",COLUMN)
        if np.max(column,initial=0)>grid[-1]:
            raise ValueError("Spectral optical depth exceeds frozen domain")
        return np.stack([np.interp(column,grid,self.table[:,i]) for i in range(4)],axis=-1)


@dataclass
class Image:
    raw: np.ndarray
    axial: np.ndarray
    path: np.ndarray
    valid: np.ndarray

    @classmethod
    def build(cls,raw,z,valid,k):
        path=z*np.linalg.norm(prior.rays(z.shape,k),axis=-1)
        mask=valid&(path>=1)&(path<=30)
        return cls(raw,z[mask],path[mask],mask)

    def column(self,state,time):
        return self.path*medium(self.axial,state,time)


def load(root):
    stage=root/"staged"
    source=stage/"pilot"/"sync_data"/prior.SEQ
    source_manifest=json.loads((stage/"source-manifest.json").read_text())
    assert prior.sha(stage/"source-manifest.json")==prior.sha(HERE.parent/"tide-t98"/"pilot-source-manifest.json")
    frozen=json.loads((HERE.parent/"tide-t98"/"pilot-results.json").read_text())
    info={}
    for m in ENC:
        meta=frozen["modes"][m]
        k=np.array(meta["K"])
        baseline=meta["baseline_m"]
        clocks=[np.loadtxt(source/m/f"img_{side}_timestamp.txt",dtype=np.int64)[:20]
                for side in ("left","right")]
        assert all(np.all(np.diff(clock)>0) for clock in clocks)
        assert [int(v) for v in clocks[1]-clocks[0]]==[f["offset_ns"] for f in meta["frames"]]
        assert all(int(clocks[j][i])==row["cameras"][m][side]["recorded_time_ns"]
                   for i,row in enumerate(source_manifest["records"])
                   for j,side in enumerate(("left","right")))
        frames={}
        for i,record in enumerate(meta["intervals"]):
            if "depth_sha256" not in record:
                continue
            assert abs(clocks[1][i]-clocks[0][i])<=2000000
            z,valid,_,_=prior.depth_geometry(root/"evaluation"/f"{m}-{i:06}-depth.npz",record["depth_sha256"],k)
            right,rv=rectified_right(z,valid,k,baseline)
            images=[]
            for j,side in enumerate(("left","right")):
                path=source/m/f"img_{side}"/f"{i:06}.png"
                assert prior.sha(path)==source_manifest["records"][i]["cameras"][m][side]["sha256"]
                raw=cv2.imread(str(path),cv2.IMREAD_UNCHANGED)
                assert raw.shape[:2]==z.shape
                images.append(Image.build(raw,z if j==0 else right,valid if j==0 else rv,k))
            frames[i]=images
        pose=np.stack([np.loadtxt(stage/"pilot"/"odom"/prior.SEQ/m/f"{i:06}.txt").reshape(4,4)
                       for i in range(20)])
        info[m]={"frames":frames,"clocks":clocks,"k":k,"baseline":baseline,"poses":pose}
    return info


def roster(info):
    output={}
    for m,source in info.items():
        clock=source["clocks"][0]
        spans={(i,j):int(clock[j]-clock[i]) for i,j in combinations(range(20),2)}
        output[m]={}
        for name,(lo,hi) in BINS.items():
            total=[(i,j,t) for (i,j),t in spans.items() if lo<t/1e9<=hi or (name=="long" and t/1e9==lo)]
            eligible=sorted((row for row in total if all(i in source["frames"] for i in row[:2])),
                            key=lambda a:(a[2],a[0],a[1]))
            chosen=[eligible[x] for x in np.linspace(0,len(eligible)-1,min(6,len(eligible)),dtype=int)]
            output[m][name]={"recorded_pairs":len(total),"excluded_missing_admitted_depth":len(total)-len(eligible),
                             "eligible":len(eligible),"pairs":chosen}
    return output


def gray(im,mode,range_thermal):
    if mode=="rgb":
        return cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
    lo,hi=range_thermal
    return np.uint8(np.clip((im.astype(float)-lo)*255/(hi-lo),0,255))


def geometry(a,b,next_left,meta,ref):
    stereo=cv2.StereoSGBM_create(minDisparity=0,numDisparities=128,blockSize=5,
                                P1=200,P2=800,uniquenessRatio=10,disp12MaxDiff=1)
    disp=stereo.compute(a,b).astype(np.float32)/16
    valid=disp>0
    k=meta["k"]
    depth=np.divide(k[0,0]*meta["baseline"],disp,out=np.full_like(disp,np.nan),where=valid)
    result=motion(a,next_left,depth,k)
    result["depth_pixels"]=int(valid.sum())
    if result["status"]=="estimated":
        estimate=np.asarray(result["T_destination_source"])
        error=estimate[:3,:3]@ref[:3,:3].T
        result["nominal_rotation_deg"]=float(np.degrees(np.arccos(np.clip((np.trace(error)-1)/2,-1,1))))
        result["nominal_translation_m"]=float(np.linalg.norm(estimate[:3,3]-ref[:3,3]))
    return result
