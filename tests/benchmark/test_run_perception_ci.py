"""Tests for the perception CI runner's preflight checks."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]


class PerceptionCIPreflightTest(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        (self.root / "tests").mkdir()
        (self.root / "cloud/scripts").mkdir(parents=True)
        (self.root / "bin").mkdir()
        self.runner = self.root / "tests/run_perception_ci.sh"
        shutil.copyfile(REPO_ROOT / "tests/run_perception_ci.sh", self.runner)

        (self.root / "cloud/scripts/launch.sh").write_text(
            'touch "$PROVISION_MARKER"\nexit 77\n')
        # Keep the eligible fixture from writing a real launch log.
        tee = self.root / "bin/tee"
        tee.write_text("#!/usr/bin/env bash\ncat\n")
        tee.chmod(0o755)
        self.marker = self.root / "provisioned"
        self.output = self.root / "results.json"

    def run_ci(self, baseline):
        env = os.environ.copy()
        env["PROVISION_MARKER"] = str(self.marker)
        env["PATH"] = str(self.root / "bin") + os.pathsep + env["PATH"]
        return subprocess.run(
            ["bash", str(self.runner), "--baseline", str(baseline),
             "--output", str(self.output)],
            env=env, text=True, capture_output=True, timeout=10,
        )

    def assert_skips_provisioning(self, baseline):
        result = self.run_ci(baseline)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("NOT CHECKED", result.stdout)
        self.assertFalse(self.marker.exists())
        payload = json.loads(self.output.read_text())
        self.assertEqual(payload["metrics"], {})
        self.assertIs(payload["dry_run"], False)
        self.assertEqual(payload["cost"], 0)

    def test_latency_reference_skips_provisioning(self):
        reference = self.root / "baseline.json"
        reference.write_text(json.dumps({"scenarios": {"s1": {
            "latency": {"stages": {"Detect": {"count": 5, "p95_ns": 2000}}},
        }}}))
        self.assert_skips_provisioning(reference)

    def test_zero_detection_and_tracking_skip_provisioning(self):
        reference = self.root / "baseline.json"
        reference.write_text(json.dumps({"scenarios": {"s1": {
            "detection": {"micro_recall": 0}, "tracking": {"mota": 0},
        }}}))
        self.assert_skips_provisioning(reference)

    def test_nonzero_detection_reaches_stub_launcher(self):
        reference = self.root / "baseline.json"
        reference.write_text(json.dumps({"scenarios": {"s1": {
            "detection": {"micro_recall": 0.8},
        }}}))
        result = self.run_ci(reference)
        self.assertEqual(result.returncode, 77, result.stderr)
        self.assertTrue(self.marker.exists())
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
