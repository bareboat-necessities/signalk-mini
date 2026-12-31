"""Test completeness and integrity gates without publishing a release."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ci"))
from assemble import assemble, expected


class Assembly(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.source = Path(folder.name) / "in"
        self.output = Path(folder.name) / "out"
        self.source.mkdir()
        for name in expected("0.1.0"):
            data = name.encode()
            self.payload = self.source / name
            self.payload.write_bytes(data)
            digest = hashlib.sha256(data).hexdigest()
            (self.source / (name + ".sha256")).write_text(f"{digest}  {name}\n")

    def run_assembly(self):
        assemble(self.source, self.output, "0.1.0", "commit")

    def test_complete(self):
        self.run_assembly()
        self.assertEqual(len((self.output / "SHA256SUMS").read_text().splitlines()), 10)
        self.assertEqual((self.output / "REVISION").read_text().strip(), "commit")
        license_path = Path(__file__).resolve().parents[1] / "LICENSE"
        self.assertEqual((self.output / "LICENSE").read_bytes(), license_path.read_bytes())

    def test_missing(self):
        self.payload.unlink()
        self.assertRaises(ValueError, self.run_assembly)

    def test_corrupt(self):
        self.payload.write_bytes(b"changed")
        self.assertRaises(ValueError, self.run_assembly)

    def test_duplicate(self):
        (self.source / "duplicate").mkdir()
        (self.source / "duplicate" / self.payload.name).write_bytes(b"duplicate")
        self.assertRaises(ValueError, self.run_assembly)


if __name__ == "__main__":
    unittest.main()
