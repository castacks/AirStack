"""Bounded guard regressions using fabricated ledgers and archive I/O faults."""
from dataclasses import replace
from pathlib import Path
import shutil
import tempfile
import unittest

import numpy as np

from guards import (Abort, Allocation, CHECKPOINTS, GIB, NativeGuard, Scratch, Step,
                    archive_batch, preserve_failure, sha, supervise, transfer_budget, verify_sources)

HASH = "0"*64


def row(number, t, **changes):
    return replace(Step(number, t, .005, 1, 1, .05, .05, .05, .05,
                        1e-16, 2, 2, .3, .2), **changes)


def complete_first(guard):
    guard.rows = [row(n, n*.005) for n in range(1, 12000)]
    return guard.observe(row(12000, 60.), 2000, 50000, (1., .5, [1.]*128))


class GuardsTest(unittest.TestCase):
    def test_full_synthetic_native_roster(self):
        guard = NativeGuard()
        first = complete_first(guard)
        expected = []
        self.assertEqual(first["target"], 60.)
        guard.commit(HASH, 100, HASH)
        expected.append(first["index"])
        for n in range(12001, 36001):
            event = guard.observe(row(n, n*.005), n*.2, 54000 - n*.2)
            if event:
                expected.append(event["index"])
                self.assertEqual(event["checkpoint"], event["index"] in CHECKPOINTS)
                self.assertLessEqual(abs(event["target"]-event["t"]), 1e-9)
                guard.commit(HASH, 100, HASH if event["checkpoint"] else None)
        self.assertEqual(expected, list(range(1201)))
        verdict = guard.finish(np.exp(-np.arange(1,129)*.5), .025, True)
        self.assertTrue(verdict["stationarity"])
        self.assertEqual(verdict["balances"], [0., 0.])
        with self.assertRaisesRegex(Abort, "terminal"):
            guard.observe(row(36001, 180.005), 7201, 46000)

    def test_early_stationarity_abort(self):
        guard = NativeGuard()
        guard.rows = [row(n, n*.005, kinetic=2. if 9100 < n <= 10000 else 1.)
                      for n in range(1, 12000)]
        with self.assertRaisesRegex(Abort, "spin-up stationarity"):
            guard.observe(row(12000, 60.), 2000, 50000, (1., .5, [1.]*128))

    def test_rejected_target_and_missing_checkpoint(self):
        guard = NativeGuard()
        complete_first(guard)
        with self.assertRaisesRegex(Abort, "checkpoint"):
            guard.commit(HASH, 100)
        guard.commit(HASH, 100, HASH)
        for n in range(12001, 12020):
            self.assertIsNone(guard.observe(row(n,n*.005), 2050, 50000))
        with self.assertRaisesRegex(Abort, "under-resolved"):
            guard.observe(row(12020,60.1,keta_b=1.49), 2051, 50000)
        self.assertFalse(guard.pending["accepted"])

    def test_failures_and_safe_abort(self):
        rows = [(row(1,.005), 5, 50_000, None), (row(2,.012), 6, 50_000, None)]
        sealed = []
        writes = []
        with self.assertRaisesRegex(Abort, "native clock"):
            supervise(NativeGuard(), rows, lambda r,e: writes.append(r.number),
                      lambda error,event: sealed.append((str(error),event)), None, lambda: None)
        self.assertEqual(writes,[1])
        self.assertEqual(sealed,[("native clock",None)])
        for elapsed, left, reason in ((14_401, 30_000, "spin-up budget"), (5, 10_799, "preservation")):
            with self.assertRaisesRegex(Abort,reason):
                NativeGuard().observe(row(1,.005),elapsed,left)

    def test_resource_and_recovery(self):
        admit = Allocation("GPU-a","GPU-a",True,True,20*GIB,48*GIB,8*GIB,0,110_000_000_000,55_000)
        admit.admit(4*GIB)
        with self.assertRaisesRegex(Abort,"scheduler"):
            replace(admit,scheduler_exclusive=False).admit(4*GIB)
        with self.assertRaisesRegex(Abort,"RAM guard"):
            replace(admit,ram_current=47*GIB).admit(4*GIB)
        self.assertLess(transfer_budget(60e6,120e6,.1,600,1210),7200)
        with self.assertRaisesRegex(Abort,"archive transfer budget"):
            transfer_budget(10e6,120e6,.1,600,1210)

    def test_scratch_and_box_recovery(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with Scratch(root, 8192) as scratch:
                scratch.before_write(4096)
                with self.assertRaisesRegex(Abort,"scratch budget"):
                    scratch.before_write(8192)
            self.assertEqual(list(root.iterdir()), [])
            data = root/"batch"
            data.mkdir()
            (data/"checkpoint.pt").write_bytes(b"complete")
            remote = root/"remote"
            remote.mkdir()
            corrupt = True

            def transport(command, **kwargs):
                action, src, dst = command[1:4]
                project = "ore_ms:project/attempt-1"
                if action == "copy" and "--include" in command:
                    if not (remote/"SHA256SUMS").exists():
                        shutil.copyfile(Path(src)/"SHA256SUMS",remote/"SHA256SUMS")
                elif action == "copy":
                    names = Path(command[5]).read_text().splitlines()
                    from_root, to_root = ((data,remote) if dst == project else (remote,Path(dst)))
                    to_root.mkdir(exist_ok=True)
                    for name in names:
                        if "--ignore-existing" not in command or not (to_root/name).exists():
                            shutil.copyfile(from_root/name,to_root/name)
                        if corrupt and src == project:
                            (to_root/name).write_bytes(b"damaged")
                elif src.startswith(project):
                    shutil.copyfile(remote/"SHA256SUMS",dst)
                else:
                    shutil.copyfile(src,remote/"SHA256SUMS")
            with self.assertRaisesRegex(Abort,"read-back mismatch"):
                archive_batch(data,["checkpoint.pt"],"ore_ms:project/attempt-1",5,transport)
            self.assertFalse((remote/"SHA256SUMS").exists())
            checkpoint = data/"checkpoint.pt"
            self.assertEqual(preserve_failure(data, Abort("simulated network loss"), None,
                                              checkpoint.name, sha(checkpoint), [checkpoint.name]),
                             ["checkpoint.pt", "failure.json"])
            self.assertTrue(checkpoint.is_file())
            self.assertIn("simulated network loss", (data/"failure.json").read_text())
            corrupt = False
            self.assertEqual(archive_batch(data,["checkpoint.pt"],"ore_ms:project/attempt-1",5,transport),
                             {"checkpoint.pt":sha(data/"checkpoint.pt")})

    @unittest.skipUnless(Path("/tmp/t75b/src/source.zip").exists(), "verified publisher fixture unavailable")
    def test_real_source_integrity_and_seed_index_failures(self):
        # The released archive is verified against a pair of synthetic index records.
        import json
        with tempfile.TemporaryDirectory() as tmp:
            indexes = {}
            for kind in ("execution","archive"):
                path = Path(tmp)/kind
                path.write_text(json.dumps(dict(scope=kind,complete=True,runs=[dict(id="prior",seeds=[1,2,3])])))
                indexes[kind] = (path,sha(path))
            root = Path(__file__).resolve().parents[1]
            source = Path("/tmp/t75b/src")
            verify_sources(root, source, indexes)
            path = indexes["archive"][0]
            path.write_text(json.dumps(dict(scope="archive",complete=True,runs=[dict(id="reused",seeds=[761513,2,3])])))
            with self.assertRaisesRegex(Abort, "seed index digest"):
                verify_sources(root, source, indexes)
            indexes["archive"] = path,sha(path)
            with self.assertRaisesRegex(Abort, "seed already used"):
                verify_sources(root, source, indexes)


if __name__ == "__main__":
    unittest.main()
