"""Regression tests for the CI driver's exit status and independent jobs."""

import os
from pathlib import Path
import shutil
import subprocess


ROOT = Path(__file__).resolve().parents[2]


def test_failing_formatter_is_reported_as_failure(tmp_path):
    formatter = tmp_path / "clang-format-18"
    formatter.write_text("#!/bin/sh\nexit 1\n")
    formatter.chmod(0o755)
    result = subprocess.run(
        ["bash", str(ROOT / "deploy/run_ci_local.sh"), "--job", "FMT"],
        env={**os.environ, "PATH": f"{tmp_path}{os.pathsep}{os.environ['PATH']}"},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 1
    assert "FAIL FMT" in result.stdout


def test_failed_command_aborts_its_job_and_later_jobs_run(tmp_path):
    runner = tmp_path / "run_ci_local.sh"
    shutil.copyfile(ROOT / "deploy/run_ci_local.sh", runner)
    (tmp_path / "ci_check.sh").write_text(
        '#!/bin/bash\nset -e\nif [[ "$1" == FMT ]]; then false; echo masked; fi\n'
    )
    result = subprocess.run(
        ["bash", str(runner), "--quick"], capture_output=True, text=True, check=False,
    )
    assert result.returncode == 1
    assert "masked" not in result.stdout
    assert "PASS DOC" in result.stdout
    assert "PASS BUILD" in result.stdout
