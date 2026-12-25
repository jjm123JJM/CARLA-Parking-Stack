from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from apa.storage import experiment


class StorageTests(unittest.TestCase):
    def test_replace_and_fail(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / "latest"
            for value in ("first", "second"):
                with experiment(target) as folder:
                    (folder / "frame").write_text(value)
            with self.assertRaises(RuntimeError):
                with experiment(target) as folder:
                    (folder / "frame").write_text("invalid")
                    raise RuntimeError("capture failed")
            self.assertEqual((target / "frame").read_text(), "second")
            self.assertEqual(list(Path(tmp).iterdir()), [target])
