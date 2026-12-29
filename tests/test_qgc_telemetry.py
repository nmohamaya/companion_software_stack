"""Verify the Zenoh-to-MAVLink telemetry bridge on loopback."""

import json
import socket
import struct
import threading
import time
from pathlib import Path

import pytest
import zenoh
from pymavlink.dialects.v20 import common as mavlink

from tools.gcs_client import qgc_telemetry as bridge


def fixture_state(stamp, *, length=72, mode=3, armed=1, connected=1, voltage=16.42, remaining=72):
    payload = bytearray(length)
    struct.pack_into("<Q", payload, 0, stamp)
    struct.pack_into("<ffBBB", payload, 48, voltage, remaining, mode, armed, connected)
    return payload


def test_current_fc_state_size_matches_ipc_contract():
    manifest = json.loads((Path(__file__).parents[1] / "contracts/topics.json").read_text())
    state = next(topic for topic in manifest["topics"] if topic["topic"] == "/fc_state")
    assert max(bridge.FC_STATE_SIZES) == state["sizeof_bytes"]


@pytest.mark.parametrize("size", [64, 72])
def test_decode_flight_state_layout(size):
    state = bridge.decode_fc_state(fixture_state(50, length=size))
    assert state == bridge.FlightState(50, pytest.approx(16.42), 72, 3, True, True)


@pytest.mark.parametrize(
    "payload",
    [bytes(71), bytes(73), fixture_state(50, mode=4), fixture_state(50, armed=2),
     fixture_state(50, connected=2)],
)
def test_reject_invalid_frame(payload):
    assert bridge.decode_fc_state(payload) is None


@pytest.mark.parametrize(
    ("stamp", "connected", "fresh"),
    [(0, 1, False), (10_000_000_001, 1, False), (7_000_000_000, 1, False),
     (7_000_000_001, 1, True), (9_000_000_000, 0, False)],
)
def test_freshness_uses_source_time_and_link_state(stamp, connected, fresh):
    state = bridge.decode_fc_state(fixture_state(stamp, connected=connected))
    assert state.is_fresh(10_000_000_000) == fresh


def receive_packets(receiver):
    decoder = mavlink.MAVLink(None)
    return [decoder.parse_char(receiver.recv(512)) for _ in range(3)]


@pytest.mark.parametrize(
    ("mode", "armed", "flags"),
    [
        (0, 0, mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED),
        (1, 1, mavlink.MAV_MODE_FLAG_GUIDED_ENABLED),
        (2, 1, mavlink.MAV_MODE_FLAG_AUTO_ENABLED),
        (3, 1, mavlink.MAV_MODE_FLAG_AUTO_ENABLED),
    ],
)
def test_send_three_valid_mavlink_packets(mode, armed, flags):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        receiver.bind((bridge.LOOPBACK, 0))
        receiver.settimeout(2)
        encoder = mavlink.MAVLink(
            bridge.UdpDestination(sender, receiver.getsockname()[1]), srcSystem=42, srcComponent=1
        )
        state = bridge.decode_fc_state(fixture_state(50, mode=mode, armed=armed))
        bridge.send_telemetry(encoder, state)
        heartbeat, system, battery = receive_packets(receiver)

    assert [m.get_type() for m in (heartbeat, system, battery)] == [
        "HEARTBEAT", "SYS_STATUS", "BATTERY_STATUS"
    ]
    assert [m.get_seq() for m in (heartbeat, system, battery)] == [0, 1, 2]
    assert heartbeat.get_srcSystem() == 42
    assert heartbeat.get_srcComponent() == mavlink.MAV_COMP_ID_AUTOPILOT1
    assert heartbeat.autopilot == mavlink.MAV_AUTOPILOT_GENERIC
    assert heartbeat.base_mode == flags | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    assert system.voltage_battery == battery.voltages[0] == 16420
    assert system.battery_remaining == battery.battery_remaining == 72


def test_unavailable_battery_uses_mavlink_sentinels():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        receiver.bind((bridge.LOOPBACK, 0))
        receiver.settimeout(2)
        encoder = mavlink.MAVLink(bridge.UdpDestination(sender, receiver.getsockname()[1]))
        state = bridge.decode_fc_state(fixture_state(50, voltage=0, remaining=0))
        bridge.send_telemetry(encoder, state)
        _, system, battery = receive_packets(receiver)
    assert system.voltage_battery == battery.voltages[0] == 65535
    assert system.battery_remaining == battery.battery_remaining == -1


def test_zenoh_to_udp_stops_when_fc_disconnects():
    with socket.socket() as ports:
        ports.bind((bridge.LOOPBACK, 0))
        zenoh_port = ports.getsockname()[1]
    router_config = zenoh.Config.from_json5(json.dumps({
        "mode": "router",
        "listen": {"endpoints": [f"tcp/{bridge.LOOPBACK}:{zenoh_port}"]},
        "scouting": {"multicast": {"enabled": False}, "gossip": {"enabled": False}},
    }))
    with zenoh.open(router_config) as router, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind((bridge.LOOPBACK, 0))
        receiver.settimeout(0.15)
        stop = threading.Event()
        thread = threading.Thread(
            target=bridge.run_bridge,
            args=(zenoh_port, receiver.getsockname()[1], 42, bridge.FC_STATE_TOPIC, stop),
            daemon=True,
        )
        thread.start()
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                router.put(bridge.FC_STATE_TOPIC, fixture_state(time.monotonic_ns()))
                try:
                    first = receiver.recv(512)
                    break
                except TimeoutError:
                    continue
            else:
                pytest.fail("No MAVLink output from the Zenoh bridge")
            decoder = mavlink.MAVLink(None)
            assert decoder.parse_char(first).get_type() == "HEARTBEAT"
            assert decoder.parse_char(receiver.recv(512)).get_type() == "SYS_STATUS"
            assert decoder.parse_char(receiver.recv(512)).get_type() == "BATTERY_STATUS"

            router.put(bridge.FC_STATE_TOPIC, fixture_state(time.monotonic_ns(), connected=0))
            receiver.settimeout(1.5)
            with pytest.raises(TimeoutError):
                receiver.recv(512)
        finally:
            stop.set()
            thread.join(timeout=3)
        assert not thread.is_alive()
