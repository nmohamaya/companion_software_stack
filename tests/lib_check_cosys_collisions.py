#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-Companion-Academic-1.0
"""Verify Cosys collision telemetry against the runner's monotonic clock window."""

import argparse
import json
import sys
from pathlib import Path


# The poller targets 10 Hz. Allow scheduling and RPC latency on busy sim hosts
# while failing runs with a sustained blind spot.
MAX_SAMPLE_GAP_NS = 2_000_000_000


def allowed_contacts(scenario_path: Path | None) -> set[str]:
    if scenario_path is None:
        return {"Ground"}
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    if not isinstance(scenario, dict):
        raise ValueError("expected a scenario JSON object")
    gates = scenario.get("flight_quality_gates", {})
    if not isinstance(gates, dict):
        raise ValueError("flight_quality_gates must be an object")
    names = gates.get("contact_allowlist", [])
    if not isinstance(names, list) or any(
        not isinstance(name, str) or not name.strip() for name in names
    ):
        raise ValueError("contact_allowlist must be an array of nonempty object names")
    return {"Ground", *names}


def check_capture(path: Path, start_ns: int, end_ns: int, allowed: set[str]) -> int:
    if not 0 < start_ns < end_ns:
        raise ValueError("invalid flight window")
    previous_ns = None
    records = 0
    with path.open(encoding="utf-8") as capture:
        for line_no, line in enumerate(capture, start=1):
            try:
                record = json.loads(line)
            except json.JSONDecodeError as error:
                raise ValueError(f"line {line_no}: malformed JSON") from error
            if not isinstance(record, dict):
                raise ValueError(f"line {line_no}: expected a telemetry object")
            timestamp = record.get("t_ns")
            tick = record.get("tick")
            if type(timestamp) is not int or timestamp <= 0 or type(tick) is not int:
                raise ValueError(f"line {line_no}: invalid sample timestamp or tick")
            if tick != records:
                raise ValueError(f"line {line_no}: expected tick {records}, got {tick}")
            if previous_ns is None and timestamp > start_ns:
                raise ValueError("collision telemetry began after companion startup")
            if previous_ns is not None and not 0 < timestamp - previous_ns <= MAX_SAMPLE_GAP_NS:
                raise ValueError(
                    f"line {line_no}: invalid timestamp order or collision telemetry gap exceeds 2 s"
                )

            if "coll_err" in record:
                raise ValueError(f"line {line_no}: collision RPC failed: {record['coll_err']!r}")
            collision = record.get("coll")
            if (
                not isinstance(collision, dict)
                or type(collision.get("has")) is not bool
                or not isinstance(collision.get("obj"), str)
            ):
                raise ValueError(f"line {line_no}: missing or invalid collision sample")
            # Check every reported contact, including the first one and a
            # latched contact with an unchanged simulator timestamp.
            if collision["has"] and collision["obj"] not in allowed:
                name = collision["obj"] or "<unknown>"
                print(f"Obstacle contact with {name!r} (tick {tick}, time {timestamp} ns)")
                return 1
            previous_ns = timestamp
            records += 1

    if previous_ns is None:
        raise ValueError("empty collision telemetry")
    if previous_ns < end_ns:
        raise ValueError("collision telemetry ended before companion shutdown")
    print(f"No obstacle contacts across {records} collision samples")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path, help="cosys_telemetry.jsonl")
    parser.add_argument("window", type=Path, help="collision_window.txt from the same run")
    parser.add_argument("--scenario", type=Path, help="scenario JSON used to configure allowed contacts")
    args = parser.parse_args()
    try:
        bounds = args.window.read_text(encoding="utf-8").split()
        if len(bounds) != 2:
            raise ValueError("flight window must contain start and end timestamps")
        start_ns, end_ns = map(int, bounds)
        return check_capture(args.telemetry, start_ns, end_ns, allowed_contacts(args.scenario))
    except (OSError, ValueError) as error:
        print(f"Collision evidence incomplete: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
