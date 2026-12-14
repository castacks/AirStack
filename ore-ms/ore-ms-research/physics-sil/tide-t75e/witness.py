"""Independent CPU checks of native 256-cube checkpoint fields."""
import numpy as np


def witnessed(state, row):
    """Recompute full-field Parseval reductions on CPU, independently of TIDE."""
    u = state["u_hat"].detach().cpu().numpy()
    q = state["theta_hat"][0].detach().cpu().numpy()
    k, x = np.fft.fftfreq(256,1/256), np.arange(129)
    k2 = k[:,None,None]**2+k[None,:,None]**2+x**2
    weight = np.where((x==0)|(x==128),1.,2.)/256**6
    eu = np.sum(abs(u)**2,axis=0)*weight
    eq = abs(q)**2*weight
    div = u[0]*x+u[1]*k[None,:,None]+u[2]*k[:,None,None]
    measured = dict(kinetic=.5*eu.sum(),half_variance=.5*eq.sum(),
                    dissipation=.0024*(eu*k2).sum(),diffusion=.0024*(eq*k2).sum(),
                    production=-(weight*(u[2]*q.conj()).real).sum(),
                    divergence=np.linalg.norm(div)/np.linalg.norm(u))
    for name,value in measured.items():
        np.testing.assert_allclose(value,getattr(row,name),rtol=1e-12,atol=1e-15)
    return {k:float(v) for k,v in measured.items()}
