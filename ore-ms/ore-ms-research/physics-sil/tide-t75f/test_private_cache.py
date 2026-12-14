"""The advisory action is scoped to owned tensor artifacts and deduplicates links."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import private_cache


class CacheScopeTest(unittest.TestCase):
    def test_only_owned_tensor_artifact_once(self):
        with tempfile.TemporaryDirectory() as directory:
            allowed = Path(directory)/"private"
            allowed.mkdir()
            tensor = allowed/"checkpoint.pt"
            tensor.write_bytes(b"fixture checkpoint")
            (allowed/"same-inode.pt").hardlink_to(tensor)
            notes = allowed/"notes.txt"
            notes.write_bytes(b"unchanged")
            outside = allowed.parent/"outside.pt"
            outside.write_bytes(b"out of scope")
            (allowed/"symlink.pt").symlink_to(outside)
            with patch.object(private_cache,"PARENTS",(allowed,)), \
                 patch.object(private_cache,"resident",return_value=tensor.stat().st_size), \
                 patch.object(private_cache.os,"posix_fadvise") as advise:
                read_only = private_cache.inspect(False)
                advise.assert_not_called()
                released = private_cache.inspect(True)
                advise.assert_called_once()
            self.assertEqual(len(read_only["files"]),1)
            self.assertEqual(len(released["files"]),1)
            self.assertEqual(tensor.read_bytes(),b"fixture checkpoint")
            self.assertEqual(outside.read_bytes(),b"out of scope")
            self.assertEqual(notes.read_bytes(),b"unchanged")
