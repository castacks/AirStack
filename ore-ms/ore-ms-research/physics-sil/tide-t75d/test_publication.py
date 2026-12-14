"""Bounded publication integration with the preserved CUDA checkpoint."""
from pathlib import Path
import tempfile
import unittest

from guards import Scratch, Step, sha
from publication import Publication


class PublicationTest(unittest.TestCase):
    @unittest.skipUnless(Path("/tmp/t75b/run/reference/checkpoint0002.pt").is_file(),
                         "archived T75B fixture unavailable")
    def test_guarded_publisher_binding(self):
        import torch
        source = Path("/tmp/t75b/run/reference/checkpoint0002.pt")
        saved = torch.load(source, map_location="cpu", weights_only=True, mmap=True)
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with Scratch(root, 1_070_000_000) as scratch:
                publisher = Publication(root, scratch, lambda n: saved,
                                        lambda n: saved["theta_hat"])
                row = Step(1, .005, .005, 1, 1, .05, .05, .05, .05, 0., 2., 2., .3, .2)
                frame_digest, frame_size, checkpoint_digest = publisher.persist(
                    row, dict(accepted=True, index=0, target=.005, checkpoint=True))
                self.assertEqual(frame_digest, sha(root/"frame0000.pt"))
                self.assertEqual(frame_size, 67_110_505)
                self.assertEqual(checkpoint_digest, sha(root/"checkpoint0001.pt"))
                restored = publisher.export.restore_checkpoint(root/"checkpoint0001.pt")
                self.assertEqual(restored["cursor"], dict(seen=1, accepted=1, rejected=0))
                self.assertTrue(torch.equal(restored["cuda_rng"], saved["cuda_rng"]))

    def test_native_adapter_clock_with_stubbed_integrator(self):
        from types import SimpleNamespace
        import numpy as np
        import torch
        from native import Native

        adapter = Native.__new__(Native)
        adapter.torch = torch
        adapter.shape = (32,)*3
        calls = []
        u = torch.zeros((3,32,32,17),dtype=torch.complex128)
        u[0,0,0,0] = 1.
        q = torch.zeros((1,32,32,17),dtype=torch.complex128)
        adapter.grid = SimpleNamespace(kx=0.,ky=0.,kz=0.,k_max_resolved=85,
                                       shell_spectrum=lambda _: (torch.arange(1,129),torch.ones(128)))
        solver = SimpleNamespace(t=59.995,n_steps=11999,u_hat=u,cfg=SimpleNamespace(nu=.0024),
                                 forcing=SimpleNamespace(b_hat=u),suggest_dt=lambda: .005,
                                 scalars=lambda: dict(K=1.,eps=.04,eps_inj=.04))

        def step(dt):
            calls.append(("velocity",dt))
            solver.t += dt
            solver.n_steps += 1

        solver.step = step
        adapter.solver = solver
        adapter.scalar = SimpleNamespace(theta_hat=q,step=lambda _,dt: calls.append(("scalar",dt)))
        adapter.scalar_cfg = SimpleNamespace(mean_grad=1.,kappa=.0024)
        adapter.work = torch.empty((3,32,32,32),dtype=torch.float64)
        adapter.variance = lambda *_: 2.
        adapter.diffusion = lambda *_: .1
        adapter.flux = lambda *_: -.05
        adapter.spectral_summary = lambda *_: {"L":1.,"u_rms":.5,"eta":.02}
        adapter.spectrum_stride = 100
        adapter.spectrum = np.zeros(128)
        adapter.spectrum_count = 0
        row, reference = adapter.step()
        self.assertEqual(calls,[("scalar",.0025),("velocity",.005),("scalar",.0025)])
        self.assertEqual((row.t,row.number,row.production,row.half_variance),(60.,12000,.05,1.))
        self.assertEqual(reference[:2],(1.,.5))
        self.assertEqual(adapter.terminal_spectrum()[1],.02)
