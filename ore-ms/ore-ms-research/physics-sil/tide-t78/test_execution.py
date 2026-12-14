"""Bounded native boundary tests using the frozen writer with tiny payloads."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from execution import Guard, TerminalPublication, equilibration
from guards import Abort, Step, sha, stationary, weighted


def row(n, *, keta=2.):
    return Step(n,n*.005,.005,4. if n<9000 else 1.,1.,1.,1.,1.,1.,0.,
                keta,keta,.5,.2)


class CrossingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cross = row(12000)
        self.guard = Guard()
        self.guard.rows = [row(n) for n in range(1,12000)]
        self.order = []
        self.during_readback = None

        def preserve(names):
            self.order.append("read-back")
            sealed = self.read("t0-receipt.json")
            self.assertEqual(sha(self.root/sealed["checkpoint"]),sealed["sha256"])
            self.assertFalse((self.root/"equilibration.json").exists())
            return (self.during_readback(names) if self.during_readback else
                    {n:sha(self.root/n) for n in names})

        def witness(step):
            self.order.append("witness")
            self.assertIs(step,self.cross)
            return {"pressure":{"poisson":0.,"gradient":0.}}

        def state(step):
            return dict.fromkeys(("u_hat","theta_hat","ou_hat","ou_rng","torch_rng","cuda_rng",
                                  "numpy_rng","python_rng","config","controller","last_umax",
                                  "last_eps_inj","schedule","ou_freeze"),step)

        class Space:
            def before_write(self, size):
                pass

        self.writer = TerminalPublication(self.root,Space(),state,lambda n:None,self.guard,
                                          witness,preserve,{"sources":{"fixture":"pin"}})
        # Retain real publication, checkpoint serialization, and sealing.
        self.writer.export.scalar_frame = lambda _q,_shape,t,j:dict(t=t,frame=j)
        self.writer.export.ledger_digest = lambda _root,_step:"fixture-prefix"
        patcher = patch("execution.package_journal",side_effect=self.small_journal)
        patcher.start()
        self.addCleanup(patcher.stop)

    def read(self, name):
        return json.loads((self.root/name).read_text())

    def small_journal(self,root,through,_scratch,name):
        self.order.append("pack")
        out = root/name
        out.write_bytes((root/f"step{through:04}.json").read_bytes())
        return out

    def boundary(self,reference=(2.,1.,[1.]*128)):
        event = self.guard.observe(self.cross,60.,50000.,reference)
        with patch("execution.equilibration",side_effect=self.physical):
            result = self.writer.persist(self.cross,event)
        if event:
            self.guard.commit(*result)
        return event

    def physical(self,guard):
        self.order.append("equilibration")
        self.assertTrue((self.root/"t0-durable.json").is_file())
        return equilibration(guard)

    def test_old_amplitude_failure_keeps_fixed_first_crossings(self):
        self.assertEqual(self.boundary()["target"],60.)
        self.assertEqual(self.order,["witness","pack","read-back","equilibration"])
        import torch
        checkpoint = torch.load(self.root/"checkpoint12000.pt",weights_only=True)
        self.assertEqual(checkpoint["t78_witness"],self.read("witness012000.json"))
        self.assertEqual(checkpoint["t78_provenance"],{"sources":{"fixture":"pin"}})
        blocks = self.read("equilibration.json")
        self.assertFalse(stationary(blocks["block_means"],weighted(self.guard.rows,40,60)))
        self.assertEqual(self.read("t0-receipt.json")["cursor"],dict(seen=1,accepted=1,rejected=0))
        for n in range(12001,12020):
            self.assertIsNone(self.guard.observe(row(n),61.,49000.))
        self.assertEqual(self.guard.observe(row(12020),61.,49000.)["index"],1)
        self.assertEqual(self.guard.pending["target"],60.1)

    def test_failed_preservation_is_a_hard_stop_before_assessment(self):
        self.during_readback = lambda _names:{}
        with self.assertRaisesRegex(Abort,"durable t0"):
            self.boundary()
        self.assertEqual(self.order,["witness","pack","read-back"])
        self.assertEqual(self.guard.next_index,0)
        self.assertFalse((self.root/"t0-durable.json").exists())

    def test_invalid_reference_seals_presampling_cursor_and_stops(self):
        with self.assertRaisesRegex(Abort,"turnover outside"):
            self.boundary((1.,1.,[1.]*128))
        receipt = self.read("t0-receipt.json")
        self.assertEqual(receipt["stage"],"PRE_SAMPLING_REJECTION")
        self.assertEqual(receipt["cursor"],dict(seen=0,accepted=0,rejected=0))
        self.assertFalse((self.root/"frame0000.pt").exists())
        self.assertIn(receipt["checkpoint"],self.read("t0-durable.json")["files"])

    def test_under_resolved_j0_seals_presampling_cursor(self):
        self.cross = row(12000,keta=1.4)
        with self.assertRaisesRegex(Abort,"under-resolved"):
            self.boundary()
        self.assertEqual(self.read("t0-receipt.json")["stage"],"PRE_SAMPLING_REJECTION")
        self.assertFalse((self.root/"frame0000.pt").exists())
