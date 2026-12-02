"""Exercise resolver output, permissions and readers during replacement."""
import importlib.util
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import yaml


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/replace_yaml_placeholders.py"
SPEC = importlib.util.spec_from_file_location("replace_yaml_placeholders", SCRIPT)
resolver = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(resolver)


class ResolverFilesystemTest(unittest.TestCase):
    def run_main(self, source, destination):
        with mock.patch.object(sys, "argv", [str(SCRIPT), str(source), str(destination), "PERIOD=0.004"]):
            resolver.main()

    def test_creates_output_parents_and_preserves_input(self):
        for relative in ("controller.yaml", "new/controller.yaml", "new/fleet/vision60/controller.yaml"):
            with self.subTest(relative=relative), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                source = root / "template.yaml"
                original = (
                    '"/${ROBOT}/wolf_controller":\n'
                    '  ros__parameters:\n'
                    '    period: ${PERIOD}\n'
                    '    publish_odom_tf: ${PUBLISH_TF}\n'
                    '    input_device: ${INPUT_DEVICE}\n'
                )
                source.write_text(original)
                destination = root / relative
                result = subprocess.run(
                    [sys.executable, str(SCRIPT), str(source), str(destination),
                     "ROBOT=fleet/vision60", "PERIOD=0.004", "PUBLISH_TF=false", "INPUT_DEVICE=none"],
                    capture_output=True, text=True,
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(source.read_text(), original)
                self.assertEqual(yaml.safe_load(destination.read_text()), {
                    "/fleet/vision60/wolf_controller": {"ros__parameters": {
                        "period": 0.004, "publish_odom_tf": False, "input_device": "none",
                    }},
                })

    def test_readers_keep_completed_file_until_replacement(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, destination = root / "template.yaml", root / "controller.yaml"
            source.write_text("period: ${PERIOD}\n")
            previous = "period: 0.008\n"
            destination.write_text(previous)
            observations = []
            safe_dump = yaml.safe_dump

            def observe_during_write(data, stream, **options):
                observations.append(destination.read_text())
                safe_dump(data, stream, **options)
                stream.flush()
                observations.append(destination.read_text())

            with mock.patch.object(resolver.yaml, "safe_dump", side_effect=observe_during_write):
                self.run_main(source, destination)
            self.assertEqual(observations, [previous, previous])
            self.assertEqual(yaml.safe_load(destination.read_text()), {"period": 0.004})
            self.assertEqual(set(root.iterdir()), {source, destination})

    def test_failed_write_preserves_previous_file_and_cleans_temporary(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, destination = root / "template.yaml", root / "controller.yaml"
            source.write_text("period: ${PERIOD}\n")
            previous = "period: 0.008\n"
            destination.write_text(previous)

            def fail_after_partial_write(data, stream, **options):
                stream.write("partial: [")
                stream.flush()
                raise OSError("simulated disk write failure")

            with mock.patch.object(resolver.yaml, "safe_dump", side_effect=fail_after_partial_write):
                with self.assertRaisesRegex(OSError, "simulated disk write failure"):
                    self.run_main(source, destination)
            self.assertEqual(destination.read_text(), previous)
            self.assertEqual(set(root.iterdir()), {source, destination})

    def test_failed_replace_preserves_previous_file_and_cleans_temporary(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, destination = root / "template.yaml", root / "controller.yaml"
            source.write_text("period: ${PERIOD}\n")
            previous = "period: 0.008\n"
            destination.write_text(previous)
            with mock.patch("os.replace", side_effect=OSError("simulated replacement failure")):
                with self.assertRaisesRegex(OSError, "simulated replacement failure"):
                    self.run_main(source, destination)
            self.assertEqual(destination.read_text(), previous)
            self.assertEqual(set(root.iterdir()), {source, destination})

    def test_output_permissions_preserve_existing_mode_or_respect_umask(self):
        cases = ((None, 0o002, 0o664), (None, 0o077, 0o600),
                 (0o640, 0o077, 0o640), (0o600, 0o002, 0o600))
        for existing_mode, umask, expected_mode in cases:
            with self.subTest(existing_mode=existing_mode, umask=umask):
                with tempfile.TemporaryDirectory() as temporary:
                    root = Path(temporary)
                    source, destination = root / "template.yaml", root / "controller.yaml"
                    source.write_text("period: ${PERIOD}\n")
                    if existing_mode is not None:
                        destination.write_text("period: 0.008\n")
                        destination.chmod(existing_mode)
                    result = subprocess.run(
                        [sys.executable, str(SCRIPT), str(source), str(destination), "PERIOD=0.004"],
                        capture_output=True, text=True, umask=umask,
                    )
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertEqual(stat.S_IMODE(destination.stat().st_mode), expected_mode)
                    self.assertEqual(yaml.safe_load(destination.read_text()), {"period": 0.004})


if __name__ == "__main__":
    unittest.main()
