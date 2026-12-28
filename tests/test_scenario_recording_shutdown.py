"""Verify the real launcher and scenario runner with stand-ins for the processes."""

import json
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]
PROCESSES = (
    "system_monitor", "video_capture", "comms", "perception", "slam_vio_nav",
    "mission_planner", "payload_manager",
)


@pytest.mark.parametrize(
    ("shutdown", "status", "launcher_message"),
    [
        ("failed", 1, "Flight recorder exited with status 1"),
        ("slow", 0, "Flight recorder shut down successfully"),
        ("timeout", 1, "Flight recorder shutdown timed out"),
    ],
)
def test_scenario_checks_final_flush(tmp_path, shutdown, status, launcher_message):
    for relative in (
        "deploy/launch_all.sh",
        "tests/run_scenario.sh",
        "tests/lib_scenario_logging.sh",
        "config/scenarios/25_flight_recorder_replay.json",
    ):
        dest = tmp_path / relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / relative, dest)

    scenario = tmp_path / "config/scenarios/25_flight_recorder_replay.json"
    settings = json.loads(scenario.read_text())
    settings["scenario"]["timeout_s"] = 8
    scenario.write_text(json.dumps(settings))
    (tmp_path / "config/default.json").write_text('{"ipc_backend":"zenoh"}')

    # One replayable wire-v6 PayloadStatus from an earlier fault flush.
    topic = b"/payload_status"
    payload = struct.pack("<QffI???x", 1, 0, 0, 0, False, False, False)
    fixture = tmp_path / "previous.flog"
    fixture.write_bytes(
        struct.pack("<IIQQ", 0x474F4C46, 1, 1, 0)
        + struct.pack("<IBBHIQIQH", 0x4E4F5244, 6, 0, 50, len(payload), 1, 0, 0, len(topic))
        + topic + payload
    )

    binaries = tmp_path / "build/bin"
    binaries.mkdir(parents=True)
    stub = binaries / "process_stub"
    stub.write_text("""#!/usr/bin/env python3
import json
import os
from pathlib import Path
import signal
import sys
import time

name = Path(sys.argv[0]).name
fixture = Path(os.environ["RECORDER_FIXTURE"])
outcome = os.environ["RECORDER_SHUTDOWN"]

def stop(_signum, _frame):
    if name == "flight_recorder":
        if outcome == "failed":
            sys.exit(1)
        time.sleep(2.5 if outcome == "slow" else 60)
    sys.exit(0)

signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
if name == "flight_recorder":
    config = Path(sys.argv[sys.argv.index("--config") + 1])
    output = Path(json.loads(config.read_text())["recorder"]["output_dir"])
    output.mkdir()
    (output / "earlier.flog").write_bytes(fixture.read_bytes())
elif name == "flight_replay":
    assert sys.argv[2] == "--verify"
    assert Path(sys.argv[1]).read_bytes() == fixture.read_bytes()
    print("Verified earlier recording")
    sys.exit(0)
elif name == "mission_planner":
    print("IDLE PREFLIGHT TAKEOFF Mission complete", flush=True)

print("READY", flush=True)
while True:
    signal.pause()
""")
    stub.chmod(0o755)
    for name in (*PROCESSES, "flight_recorder", "flight_replay"):
        (binaries / name).symlink_to(stub.name)

    # The runner's shared-memory cleanup must stay away from the test host.
    shims = tmp_path / "shims"
    shims.mkdir()
    for command in ("rm", "pkill"):
        shim = shims / command
        shim.write_text("#!/bin/sh\nexit 0\n")
        shim.chmod(0o755)

    env = dict(os.environ, PATH=f"{shims}:{os.environ['PATH']}",
               RECORDER_FIXTURE=str(fixture), RECORDER_SHUTDOWN=shutdown)
    logs = tmp_path / "runs"
    with subprocess.Popen(
        ["bash", str(tmp_path / "tests/run_scenario.sh"), str(scenario), "--log-dir", str(logs)],
        cwd=tmp_path, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True,
    ) as process:
        try:
            output, _ = process.communicate(timeout=30)
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    assert "Verified earlier recording" in output
    assert process.returncode == status, output
    suffix = "PASS" if status == 0 else "FAIL"
    metadata, = logs.glob(f"flight_recorder_replay/*_{suffix}/run_metadata.json")
    assert (metadata.parent / "recordings/earlier.flog").read_bytes() == fixture.read_bytes()
    assert launcher_message in (metadata.parent / "launcher.log").read_text()
