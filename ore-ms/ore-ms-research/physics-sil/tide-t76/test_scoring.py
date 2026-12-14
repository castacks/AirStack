import unittest
from unittest.mock import patch

import numpy as np

from scoring import (BLOCK, DRAWS, MIN_DRAWS, Calibration, Cohort, MINIMUM,
                     Unsupported, anchors, assess, block_labels, decide,
                     development_uncertainty, ess, observations, pairs, t74, zero_shot)
import score_run


def synthetic(indices, x, anchors_count):
    xcoord = 2*np.pi*np.arange(256)/256
    rng = np.random.default_rng(529)
    w = rng.normal(size=(len(indices),anchors_count,16))+1j*rng.normal(size=(len(indices),anchors_count,16))
    for j in range(1,len(w)):
        w[j] += w[j-1]*.8
    w *= np.exp(-2j*np.pi*indices[:,None,None]*.05*.08*np.arange(16))
    w[:,:,0] = w[:,:,0].real
    weights = np.r_[np.ones(3),np.full(13,.22)]
    return np.real((w*weights)@np.exp(1j*np.arange(16)[:,None]*xcoord))


class ScientificScoreTest(unittest.TestCase):
    def test_anchor_draw_and_transfer(self):
        z,y,x = anchors()
        self.assertEqual(len(x),256)
        self.assertEqual(len(y),len(z))
        frozen = zero_shot()
        self.assertEqual(frozen.tau_s[0],frozen.tau_s[1])
        self.assertAlmostEqual(frozen.speed,.0395*2.201621443856313)
        self.assertEqual(len(frozen.power),16)

    def test_development_reader_never_requests_holdout(self):
        z,y,x = anchors()
        times = np.arange(1201)*.05
        with patch.object(score_run,"load_lines",return_value=np.zeros((400,(z<64).sum(),256))) as read:
            cal = score_run.development(None,None,times,z,y,x)
        req = read.call_args.args
        np.testing.assert_array_equal(req[2],np.arange(400))
        self.assertTrue(np.all(req[3]<64))
        self.assertEqual(cal.indices[-1],399)
        times[400:] += 999.
        with patch.object(score_run,"load_lines",return_value=np.zeros((400,(z<64).sum(),256))):
            revised = score_run.development(None,None,times,z,y,x)
        np.testing.assert_array_equal(cal.time,revised.time)
        with self.assertRaisesRegex(ValueError,"holdout"):
            Calibration(np.arange(401),times[:401],np.zeros((401,1,256)),np.array([0]))

    def test_pairing_no_compression_or_bootstrap_seams(self):
        idx=np.array([400,401,403,404,479,480,481,1200])
        labels,n=block_labels(idx,400,1200,4)
        self.assertEqual(n,10)
        self.assertEqual(labels[-1],9)
        a,b=pairs(idx,1,labels)
        self.assertEqual(list(zip(idx[a],idx[b])),[(400,401),(403,404),(480,481)])
        a,b=pairs(idx,2)
        self.assertIn((401,403),list(zip(idx[a],idx[b])))

    def test_pooled_weighted_pearson_and_covariance(self):
        idx=np.arange(400,450)
        time=idx*.05+np.sin(idx)*.0001
        x=np.array([0,14,21,62])
        lines=synthetic(idx,x,len(x))
        model=zero_shot()
        coeff=np.fft.rfft(lines,axis=-1)/256
        obs=observations(lines,x)
        cohort=Cohort(idx,time,coeff,obs,x,model)
        paired=cohort.lags[0]
        weights=np.where(paired.issue%3==0,4,1)
        row,_=paired.pooled(weights,True)
        a=np.repeat(np.arange(len(weights)),weights)
        y0,y1=obs[:,a],obs[:,a+1]
        np.testing.assert_allclose(row["rho"],[t74.pearson(*v) for v in zip(y0,y1)])
        coeff[:,:,0]-=model.dc
        expected=t74.covariance(t74.moments(coeff,a,a+1),time[a+1]-time[a],model.speed)
        np.testing.assert_allclose(row["band"],expected.real)
        with self.assertRaises(Unsupported):
            paired.pooled(np.zeros_like(weights))

    def test_bootstrap_repeatability_and_refits(self):
        idx=np.arange(400,1201)
        x=np.array([1,9,26,57])
        lines=synthetic(idx,x,4)
        coh=Cohort(idx,idx*.05,np.fft.rfft(lines,axis=-1)/256,observations(lines,x),x,zero_shot())
        one=coh.block_bootstrap(BLOCK)
        self.assertEqual(one,coh.block_bootstrap(BLOCK))
        self.assertEqual(one["valid"],DRAWS)
        idx=np.arange(400)
        cal=Calibration(idx,idx*.05,synthetic(idx,x,4),x)
        result=development_uncertainty(cal,draws=20)
        self.assertEqual(result["valid"],20)
        self.assertEqual(len(result["interval90"][0]),4)

    def test_scoring_supported_and_missing_pairs(self):
        idx=np.arange(400,1201)
        x=np.array([1,9,26,57])
        z=np.array([0,12,129,140])
        time=idx*.05
        lines=synthetic(idx,x,4)
        s=np.random.default_rng(42).normal(size=len(idx))
        report=assess(idx,time,lines,z,x,zero_shot(),s,s,True)
        self.assertEqual(len(report["lags"]),5)
        self.assertGreaterEqual(report["bootstrap"]["4"]["valid"],MIN_DRAWS)
        self.assertEqual(len(report["robustness"]),4+len(np.arange(20,60,2.2/2.201621443856313)))

    def test_ess_refuses_constant_missing_and_short_chains(self):
        for x in (np.full(800,.1),np.array([1,2]),np.r_[np.ones(800),np.nan]):
            self.assertIsNone(ess(x,40.,4))
        alternator=np.tile([-1.,1.],400)
        self.assertEqual(ess(alternator,40.,4),800)
        persistent=np.sin(np.arange(800)*.01)
        self.assertLess(ess(persistent,40.,6),ess(persistent,40.,2))

    def test_decisions_supported_failure_and_inconclusive(self):
        v=(2*MINIMUM).tolist()
        main=dict(valid=DRAWS,point=v,upper=v,joint_minimum_p05=.3)
        boot={str(w):main.copy() for w in (2,4,8)}
        effective={"K":{"2":10,"4":10,"6":10}}
        robustness={"first":v,"last":v}
        model=zero_shot()
        def result(full=v,r=robustness,e=effective,s=True,b=boot,m=model,**other):
            return decide(full,b,r,e,s,m,**other)["disposition"]
        self.assertEqual(result(),"PASS")
        self.assertEqual(result(s=False),"INCONCLUSIVE")
        self.assertEqual(result(e={"K":{"2":None}}),"INCONCLUSIVE")
        self.assertEqual(result(r={"missing":None}),"INCONCLUSIVE")
        bad={k:d|dict(upper=[.01,.001,.001]) for k,d in boot.items()}
        self.assertEqual(result(full=[0,0,0],b=bad),"FAIL")
        self.assertEqual(result(full=[0,0,0]),"INCONCLUSIVE")
        self.assertEqual(result(b=boot|{"8":main|dict(joint_minimum_p05=-.5)}),"INCONCLUSIVE")
        self.assertEqual(result(b=boot|{"4":main|dict(valid=MIN_DRAWS-1)}),"INCONCLUSIVE")
        dev=dict(valid=DRAWS,interior=DRAWS,interval90=[[.1,.3,.1,2.],[.2,.5,.2,3.]],
                 fraction_ratio_above=.95)
        self.assertEqual(result(dev=dev,share=.2),"PASS")
        self.assertEqual(result(dev=dev,share=.4),"FAIL")
        self.assertEqual(result(dev=dev|dict(interior=1000),share=.2),"INCONCLUSIVE")


if __name__ == "__main__":
    unittest.main()
