from pathlib import Path
import subprocess
import tempfile
import unittest


class WriterBootstrapTests(unittest.TestCase):
    def test_exact_loopback_inventory(self):
        bootstrap = Path(__file__).with_name("run-writer.sh").resolve()
        cases = [(("lo",), 0), (("lo", "eth0"), 1), (("lo", "tunl0"), 1), ((), 1), (("eth0",), 1)]
        for names, expected in cases:
            with self.subTest(names=names), tempfile.TemporaryDirectory() as temp:
                for name in names:
                    (Path(temp) / name).mkdir()
                run = subprocess.run(
                    ["bash", "-c", 'source "$1"; check_interfaces "$2"', "bash", str(bootstrap), temp],
                    text=True, capture_output=True, check=False,
                )
                self.assertEqual(run.returncode, expected)
                self.assertIn("expected=lo observed=", run.stdout)
                for name in names:
                    self.assertIn(name, run.stdout.split("observed=", 1)[1])
                self.assertEqual("isolation predicate failed" in run.stderr, bool(expected))
