"""离线检查发布入口，不连接仿真器。"""
import io
import json
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch, Mock

from apa.apps import cli, online, acceptance, check
from apa.runtime.keyframes import provenance, source_digest
from apa.scenarios.acceptance import REPRESENTATIVE
from apa.storage import write_json


class ReleaseTests(unittest.TestCase):
    def test_version(self):
        from apa import __version__

        output = io.StringIO()
        with redirect_stdout(output), self.assertRaises(SystemExit) as result:
            cli.main(["--version"])
        self.assertEqual(result.exception.code, 0)
        self.assertEqual(output.getvalue().strip(), f"carla-parking {__version__}")

    def test_dispatch(self):
        with patch.object(online, "run") as run:
            for cmd, expected in [
                (["demo"], ("nearfield", "stationary", None)),
                (["interactive"], ("driver", "choice", "user")),
                (
                    ["run", "--suite", "obstruction", "--scenario", "crossing"],
                    ("obstruction", "crossing", None),
                ),
            ]:
                cli.main(cmd)
                args = run.call_args.args[0]
                self.assertEqual((args.suite, args.case, args.select), expected)
        with patch.object(online, "connect") as client, redirect_stderr(io.StringIO()):
            self.assertEqual(cli.main(["run", "--case", "bad"]), 1)
            client.assert_not_called()

    def test_offline(self):
        with patch.object(check, "server_status") as server, redirect_stdout(
            io.StringIO()
        ) as out:
            self.assertEqual(cli.main(["check", "--offline"]), 0)
            cli.main(["scenarios"])
            cli.main(["evaluate", "list"])
            server.assert_not_called()
            self.assertIn("stationary", out.getvalue())
            self.assertIn("E05", out.getvalue())
            with patch.object(check, "dependency", side_effect=ImportError("missing")):
                self.assertEqual(cli.main(["check", "--offline"]), 1)

    def test_server_read_only(self):
        client = Mock()
        client.get_client_version.return_value = (
            client.get_server_version.return_value
        ) = "0.9.16"
        world = client.get_world.return_value
        world.get_settings.return_value.synchronous_mode = False
        world.get_actors.return_value.filter.return_value = []
        world.get_map.return_value.name = "Town10HD_Opt"
        with patch("apa.runtime.runner.client_for_map", return_value=client):
            self.assertIn("Town10HD", check.server_status())
            world.get_settings.return_value.synchronous_mode = True
            with self.assertRaises(RuntimeError):
                check.server_status()
            world.get_settings.return_value.synchronous_mode = False
            world.get_actors.return_value.filter.return_value = [1]
            with self.assertRaises(RuntimeError):
                check.server_status()
            client.get_server_version.return_value = "0.9.15"
            with self.assertRaises(ValueError):
                check.server_status()
        client.load_world.assert_not_called()
        world.tick.assert_not_called()
        world.apply_settings.assert_not_called()

    def test_digest_and_zip(self):
        with TemporaryDirectory() as tmp, patch(
            "apa.resources.SOURCE", Path(tmp)
        ), patch("platform.platform", return_value="test"), patch(
            "subprocess.check_output"
        ) as git:
            with patch("apa.resources.PACKAGE", Path(tmp)):
                p = Path(tmp) / "abc.py"
                p.write_bytes(b"a\r\n")
                first = provenance()
                self.assertIsNone(first["head"])
                self.assertIsNone(first["dirty"])
                git.assert_not_called()
                p.write_bytes(b"a\n")
                self.assertEqual(source_digest(), first["source_sha256"])
                p.write_bytes(b"b\n")
                self.assertNotEqual(source_digest(), first["source_sha256"])

    def test_reproduction_batch(self):
        def capture(dest, rid, source):
            dest.mkdir()
            write_json(
                dest / "run.json",
                dict(
                    session=rid,
                    provenance=source,
                    client="0.9.16",
                    server="0.9.16",
                    final_collisions=[],
                    error=None,
                ),
            )

        self.assertEqual(
            REPRESENTATIVE, ("A01", "A05", "A06", "B01", "C01", "D04", "D10", "E05")
        )
        with TemporaryDirectory() as tmp, patch.object(
            acceptance, "ROOT", Path(tmp)
        ), patch.object(
            acceptance, "capture", side_effect=capture
        ) as collect, patch.object(
            acceptance,
            "assess",
            side_effect=lambda d, *a: dict(
                id=d.name, valid=True, checks={"collision_free": True}
            ),
        ), patch.object(
            check, "server_status"
        ) as server, redirect_stdout(
            io.StringIO()
        ):
            cli.main(["evaluate"])
            root = Path(tmp) / "results/reproduction/representative"
            self.assertFalse((Path(tmp) / "results/acceptance").exists())
            manifest = json.loads((root / "manifest.json").read_text(encoding="utf8"))
            self.assertEqual(
                manifest["schedule"], [key + "_01" for key in REPRESENTATIVE]
            )
            self.assertFalse(manifest["formal"])
            self.assertEqual(manifest["profile"], "representative")
            self.assertTrue((root / "report/index.html").is_file())
            with self.assertRaises(ValueError):
                acceptance.representative("start", "representative")
            with self.assertRaises(ValueError):
                acceptance.representative("start", "../acceptance")
            cli.main(["evaluate", "resume"])
            server.reset_mock()
            cli.main(["evaluate", "rescore"])
            server.assert_not_called()
            self.assertEqual(collect.call_count, 8)
            with patch.object(
                acceptance, "provenance", return_value={"head": "changed"}
            ), self.assertRaises(ValueError):
                acceptance.representative("rescore", "representative")
