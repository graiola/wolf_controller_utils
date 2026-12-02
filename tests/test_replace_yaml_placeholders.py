"""Exercise the installed resolver CLI on fresh and nested output directories."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/replace_yaml_placeholders.py"


class ResolverFilesystemTest(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
