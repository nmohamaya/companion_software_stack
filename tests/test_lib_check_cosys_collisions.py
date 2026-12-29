"""Verify the collision gate with Cosys poller JSONL and a flight window."""

import json
import subprocess
import sys
from pathlib import Path

import pytest


HELPER = Path(__file__).with_name("lib_check_cosys_collisions.py")
START_NS = 1_100_000_000
END_NS = 1_900_000_000


def sample(tick, *, contact=None, time_ns=None):
    return {
        "tick": tick,
        "t_ns": (1_000_000_000 + tick * 100_000_000) if time_ns is None else time_ns,
        "coll": {
            "has": contact is not None,
            "obj": contact or "",
            "fresh": False,
            "ts": 0,
            "count": 0,
        },
    }


def capture_with_contact(tick, name):
    return [sample(i, contact=name if i == tick else None) for i in range(11)]


def check(tmp_path, rows, *, window=None, allowlist=None):
    capture = tmp_path / "cosys_telemetry.jsonl"
    if rows is not None:
        capture.write_text(
            "".join((row if isinstance(row, str) else json.dumps(row)) + "\n" for row in rows)
        )
    bounds = tmp_path / "collision_window.txt"
    bounds.write_text(f"{START_NS}\n{END_NS}\n" if window is None else window)
    command = [sys.executable, str(HELPER), str(capture), str(bounds)]
    if allowlist is not None:
        scenario = tmp_path / "scenario.json"
        scenario.write_text(json.dumps({"flight_quality_gates": {"contact_allowlist": allowlist}}))
        command.extend(["--scenario", str(scenario)])
    return subprocess.run(command, capture_output=True, text=True, check=False)


@pytest.mark.parametrize(
    ("name", "allowlist"),
    [(None, None), ("Ground", None), ("LandingPad", ["LandingPad"])],
)
def test_usable_clean_capture(tmp_path, name, allowlist):
    rows = capture_with_contact(0, name)
    rows[-1] = sample(10, contact=name)
    rows[3]["gt_err"] = "kinematics unavailable"
    result = check(tmp_path, rows, allowlist=allowlist)
    assert result.returncode == 0, result.stderr
    assert "11 collision samples" in result.stdout


@pytest.mark.parametrize(
    ("tick", "name"),
    [(0, "TemplateCube_23"), (2, "BP_PIPCamera"), (8, "GroundObstacle"), (10, ""), (10, "Wall_01")],
)
def test_strike_does_not_depend_on_contact_number_or_timestamp(tmp_path, tick, name):
    result = check(tmp_path, capture_with_contact(tick, name))
    assert result.returncode == 1, result.stderr
    assert "Obstacle contact" in result.stdout
    assert repr(name or "<unknown>") in result.stdout


@pytest.mark.parametrize(
    ("rows", "diagnostic"),
    [
        (None, "No such file"),
        ([], "empty collision telemetry"),
        ([sample(0)], "ended before"),
        ([sample(0, time_ns=START_NS + 1)], "began after"),
        ([sample(0), sample(2)], "expected tick 1"),
        ([sample(0), sample(1, time_ns=3_100_000_000)], "telemetry gap"),
        ([sample(0), sample(1, time_ns=999_999_999)], "timestamp order"),
        ([sample(0), '{"tick":'], "malformed JSON"),
        ([sample(0), {"tick": 1, "t_ns": START_NS, "gt": {}}], "missing or invalid"),
        ([sample(0), {"tick": 1, "t_ns": START_NS, "coll_err": "RPC timeout"}], "RPC timeout"),
        ([sample(0), sample(True)], "invalid sample timestamp or tick"),
        ([sample(0), {**sample(1), "coll": {"has": "false", "obj": ""}}], "missing or invalid"),
    ],
)
def test_missing_or_unusable_evidence_fails(tmp_path, rows, diagnostic):
    result = check(tmp_path, rows)
    assert result.returncode == 2, result.stdout
    assert diagnostic in result.stderr


@pytest.mark.parametrize("window", ["", "100", "100\n90\n", "invalid 100", "100 200 300"])
def test_invalid_flight_window_fails(tmp_path, window):
    assert check(tmp_path, capture_with_contact(0, None), window=window).returncode == 2


@pytest.mark.parametrize("allowlist", ["Ground", [""], [123]])
def test_invalid_allowlist_fails(tmp_path, allowlist):
    result = check(tmp_path, capture_with_contact(0, None), allowlist=allowlist)
    assert result.returncode == 2
    assert "contact_allowlist" in result.stderr
