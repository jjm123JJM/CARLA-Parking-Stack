from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from apa.storage import experiment


class StorageTests(unittest.TestCase):
    def test_nested_files_and_conflicts(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / "batch"
            for i in range(3):
                with experiment(target) as out:
                    case = out / "run"
                    case.mkdir()
                    (case / "score.json").write_text(str(i))
                note = target / "run/note.md"
                if not i:
                    note.write_text("personal")
                self.assertEqual(note.read_text(), "personal")
            with self.assertRaises(ValueError):
                with experiment(target) as out:
                    (out / "run").mkdir()
                    (out / "run/note.md").touch()
            self.assertEqual(note.read_text(), "personal")
            self.assertEqual((target / "run/score.json").read_text(), "2")

    def test_batch_failure_keeps_last_publication(self):
        from unittest.mock import patch, Mock
        from apa.apps import benchmark

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            dest = root / "results/benchmarks/native-production-robust"
            with experiment(dest) as out:
                (out / "scores.json").write_text("original")
            client = Mock()
            client.get_server_version.return_value = (
                client.get_client_version.return_value
            ) = "mock"
            for clean in (False, True):
                with patch("sys.argv", ["benchmark"]), patch.multiple(
                    benchmark,
                    ROOT=root,
                    connect=lambda c: client,
                    execute=lambda *a, **kw: dict(clean=clean),
                    report=Mock(side_effect=RuntimeError("report")),
                ):
                    with self.assertRaises(RuntimeError):
                        benchmark.main()
                self.assertEqual((dest / "scores.json").read_text(), "original")

    def test_refresh_failure(self):
        from apa.storage import refresh

        with TemporaryDirectory() as tmp:
            target = Path(tmp) / "batch"
            with experiment(target) as out:
                (out / "report.html").write_text("old")
            with self.assertRaises(RuntimeError):
                with refresh(target) as out:
                    (out / "report.html").write_text("partial")
                    raise RuntimeError("render")
            self.assertEqual((target / "report.html").read_text(), "old")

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
