"""Audit staged MS² geometry and evaluate a controlled path-transport witness."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import random
import struct
import sys
import zlib

import numpy as np
from scipy.special import expit

HERE=Path(__file__).resolve().parent
RESEARCH=HERE.parents[1]
sys.path[:0]=[str(RESEARCH/"m05"),str(RESEARCH/"m08"),str(HERE.parent/"tide-t87")]
from dynamics import CONFIG,MODEL,ZERO,advance,stationary,transition
import observation as optics

IDS=(1,4,9)
SCALE=.008
SEED=99099
SEQ="_2021-08-06-11-23-45"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def png_chunks(path):
    data=path.read_bytes()
    assert data[:8]==b"\x89PNG\r\n\x1a\n"
    offset=8
    chunks=[]
    while offset<len(data):
        n,tag=struct.unpack_from(">I4s",data,offset)
        end=offset+8+n
        assert zlib.crc32(data[offset+4:end])&0xffffffff==struct.unpack_from(">I",data,end)[0]
        chunks.append(tag.decode())
        offset=end+4
    assert offset==len(data) and chunks[-1]=="IEND"
    return sorted(set(chunks))


def rays(shape,k):
    v,u=np.indices(shape)
    return np.stack(((u-k[0,2])/k[0,0],(v-k[1,2])/k[1,1],np.ones(shape)),axis=-1)


def depth_geometry(path,expected,k):
    assert sha(path)==expected
    with np.load(path,allow_pickle=False) as data:
        z=data["depth_m"]
        valid=data["valid"]
    np.testing.assert_array_equal(valid,np.isfinite(z)&(z>0))
    assert valid.dtype==bool and np.isnan(z[~valid]).all()
    ray=rays(z.shape,k)
    slant=z*np.linalg.norm(ray,axis=-1)
    assert (slant[valid]>=z[valid]).all()
    return z,valid,ray,slant


def project_depth(z,valid,ray,k,r,t,shape):
    cloud=(ray[valid]*z[valid,None])@r.T+t
    cloud=cloud[cloud[:,2]>0]
    pixels=np.rint((cloud@k.T)[:,:2]/cloud[:,2,None]).astype(int)
    scoped=((pixels>=0)&(pixels<shape[::-1])).all(axis=1)
    u,v=pixels[scoped].T
    depth=np.full(shape,np.inf)
    np.minimum.at(depth,(v,u),cloud[scoped,2])
    return depth


def states(times):
    rng=random.Random(SEED)
    state=stationary(rng,CONFIG["sigma"],MODEL.size)
    result=[state]
    for dt in np.diff(times):
        state=advance(state,ZERO,transition(float(dt),CONFIG["tau_s"],CONFIG["sigma"]),rng)
        result.append(state)
    return result


def slab_burden(z,state,time):
    fraction=(np.arange(16)+.5)/16
    angle=2*np.pi*(z[...,None]*fraction-CONFIG["velocity_m_s"]*time)/MODEL.period_m
    value=state[0]*np.sqrt(MODEL.weights[0])
    for i,w in enumerate(MODEL.weights[1:],1):
        value=value+np.sqrt(w)*(state[2*i-1]*np.cos(i*angle)+state[2*i]*np.sin(i*angle))
    return expit(value).mean(axis=-1)


def transmissions(path,burden,scale):
    fields=[]
    for band in optics.bands():
        t,_=optics.attenuation(band,path,burden,scale)
        fields.append(t@band.weight/band.weight.sum())
    return np.stack(fields,axis=-1)


def mix(signal,transmission,valid):
    result=np.array(signal,copy=True)
    t=transmission[valid]
    result[valid]=signal[valid]+(1-t)*(.75-signal[valid])
    return result


def main(root,out):
    stage=root/"staged"
    data=stage/"pilot"/"sync_data"/SEQ
    original=json.loads((stage/"source-manifest.json").read_text())
    integrity=json.loads((stage/"integrity.json").read_text())
    hashes={key.split("ms2-day-replication/",1)[1]:value for key,value in integrity["members"].items()}
    for name in (f"pilot/sync_data/{SEQ}/calib.npy","calibration.json","source-manifest.json"):
        assert sha(stage/name)==hashes[name]
    cal=json.loads((stage/"calibration.json").read_text())
    pose=json.loads((root/"evaluation"/"pilot-results.json").read_text())
    saved=json.loads((HERE.parent/"tide-t98"/"pilot-results.json").read_text())
    assert pose==saved
    def value(k):
        return np.asarray(cal[k]["values"])
    k={m:value(f"K_{m}L") for m in ("rgb","thr")}
    rotation=value("R_nir2thr")@value("R_nir2rgb").T
    shift=value("T_nir2thr").ravel()/1000-rotation@value("T_nir2rgb").ravel()/1000
    np.testing.assert_allclose(rotation.T@rotation,np.eye(3),atol=1e-5)
    assert np.linalg.det(rotation)>0
    img_times=[]
    enc={}
    for m in ("rgb","thr"):
        img_times.append([])
        enc[m]=Counter()
        for side in ("left","right"):
            clock=data/m/f"img_{side}_timestamp.txt"
            assert sha(clock)==hashes[str(clock.relative_to(stage))]
            times=np.loadtxt(clock,dtype=np.int64)[:20]
            assert (np.diff(times)>0).all()
            img_times[-1].append(times)
            for i,row in enumerate(original["records"]):
                record=row["cameras"][m][side]
                path=data/m/f"img_{side}"/f"{i:06}.png"
                assert times[i]==record["recorded_time_ns"] and sha(path)==record["sha256"]
                info=path.read_bytes()[:29]
                w,h,bits,color=struct.unpack_from(">IIBB",info,16)
                assert (h,w)==tuple(record["shape"][:2])
                assert (bits,color)==((8,2) if m=="rgb" else (16,0))
                enc[m].update(png_chunks(path))
    raw=np.array(img_times)
    dt=raw[:,1]-raw[:,0]
    cross=raw[1,0]-raw[0,0]
    joint=(np.abs(dt)<=2000000).all(axis=0)&(np.abs(cross)<=30000000)
    times=(raw[0,0,list(IDS)]-raw[0,0,IDS[0]])/1e9
    history=states(times)
    assert history==states(times)
    max_tau=float(30*SCALE*max(b.extinction_ratio.max() for b in optics.bands()))
    assert max_tau<=.30
    witness=[]
    rows=[]
    for index,i in enumerate(IDS):
        frame={"stem":f"{i:06}","elapsed_s":float(times[index]),"joint_recorded_gate":bool(joint[i]),
               "rgb_stereo_offset_ns":int(dt[0,i]),"lwir_stereo_offset_ns":int(dt[1,i]),
               "cross_left_offset_ns":int(cross[i]),"modes":{}}
        geo={}
        for m in ("rgb","thr"):
            record=pose["modes"][m]["intervals"][i]
            path=root/"evaluation"/f"{m}-{i:06}-depth.npz"
            z,valid,ray,slant=depth_geometry(path,record["depth_sha256"],k[m])
            assert int(valid.sum())==record["positive_depth_pixels"]
            geo[m]=(z,valid,ray,slant)
            use=valid&(slant>=1)&(slant<=30)
            depths=z[use]
            distance=slant[use]
            burden=slab_burden(depths,history[index],times[index])
            assert len(distance)>0
            tx=np.concatenate([transmissions(distance[j:j+4096],burden[j:j+4096],SCALE)
                               for j in range(0,len(distance),4096)])
            assert np.isfinite(tx).all() and ((tx>0)&(tx<=1)).all()
            control=np.array([.20,.90,.43])
            mask=np.array([True,True,False])
            np.testing.assert_array_equal(mix(control,np.ones(3),mask),control)
            mixed=mix(control,np.r_[tx.mean(axis=0)[0],tx.mean(axis=0)[0],1.],mask)
            assert .20<mixed[0]<.75<mixed[1]<.90 and mixed[2]==control[2]
            frame["modes"][m]={"depth_sha256":record["depth_sha256"],"valid_axial":int(valid.sum()),
                                 "supported_slant":len(distance),"raster_pixels":int(valid.size),
                                 "median_slant_m":float(np.median(distance)),
                                 "median_slant_to_axial":float(np.median(distance/depths)),
                                 "mean_band_transmission":tx.mean(axis=0).tolist(),
                                 "max_spectral_tau":float(np.max(distance*burden)*SCALE*
                                                            max(b.extinction_ratio.max() for b in optics.bands()))}
        rgb,valid,ray,_=geo["rgb"]
        lw,lmask,_,_=geo["thr"]
        projected=project_depth(rgb,valid,ray,k["thr"],rotation,shift,lw.shape)
        overlap=np.isfinite(projected)&lmask
        agreement=overlap&(np.abs(projected-lw)<=np.maximum(.25,.05*lw))
        frame["cross_projection"]={"zbuffer_pixels":int(np.isfinite(projected).sum()),
                                    "native_overlap":int(overlap.sum()),
                                    "nominal_depth_agreement":int(agreement.sum()),
                                    "provisional_joint_support":int(agreement.sum()) if joint[i] else 0}
        d=np.arange(1,31,dtype=float)
        tx=transmissions(d,slab_burden(d,history[index],times[index]),SCALE)
        clear=transmissions(d,np.ones(len(d)),0.)
        np.testing.assert_allclose(clear,1,atol=1e-14,rtol=0)
        assert (np.diff(tx,axis=0)<0).all()
        witness.append(tx.tolist())
        rows.append(frame)
    receipt={"protocol_sha256":sha(HERE/"PROTOCOL.md"),"sequence":SEQ,"png_chunks":{m:dict(c) for m,c in enc.items()},
             "recorded_stereo_admitted":(np.abs(dt)<=2000000).sum(axis=1).tolist(),
             "recorded_joint_admitted":int(joint.sum()),
             "clock_offsets_ns":{"rgb_stereo":dt[0].tolist(),"lwir_stereo":dt[1].tolist(),"cross_left":cross.tolist()},
             "rgb_to_lwir_nominal":{"rotation":rotation.tolist(),"translation_m":shift.tolist()},
             "tau_upper_bound":max_tau,"subset":rows,"state":history,"witness_transmission":witness,
             "witness_max_adjacent_change":float(np.max(np.abs(np.diff(witness,axis=0)))),
             "recorded_operators":{"rgb":"withheld_unknown_transfer","lwir":"withheld_raw_codes_unknown_radiometric_transfer"}}
    out.write_text(json.dumps(receipt,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("receipt",type=Path)
    args=p.parse_args()
    main(args.root,args.receipt)
