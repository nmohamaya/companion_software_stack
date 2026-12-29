"""Forward local companion flight state to QGroundControl over loopback UDP."""

import argparse
import logging
import signal
import socket
import struct
import threading
import time
from dataclasses import dataclass

import zenoh
from pymavlink.dialects.v20 import common as mavlink

from .gcs_client import build_zenoh_config


LOG = logging.getLogger(__name__)
LOOPBACK = "127.0.0.1"
FC_STATE_TOPIC = "drone/comms/fc_state"
STATE_MAX_AGE_NS = 3_000_000_000
# FCState in ipc_types.h and contracts/topics.json. Zenoh publishes its raw
# little-endian layout. The legacy layout omits the final altitude timestamp.
FC_STATE_SIZES = (64, 72)
FC_STATE_FIELDS = struct.Struct("<Q40xffBBB")
MODE_FLAGS = (
    mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED,
    mavlink.MAV_MODE_FLAG_GUIDED_ENABLED,
    mavlink.MAV_MODE_FLAG_AUTO_ENABLED,
    mavlink.MAV_MODE_FLAG_AUTO_ENABLED,  # RTL is automatic in the generic mode flags.
)


@dataclass(frozen=True)
class FlightState:
    timestamp_ns: int
    voltage: float
    remaining: float
    mode: int
    armed: bool
    connected: bool

    def is_fresh(self, now_ns: int) -> bool:
        return (
            self.connected
            and self.timestamp_ns > 0
            and 0 <= now_ns - self.timestamp_ns < STATE_MAX_AGE_NS
        )


def decode_fc_state(payload: bytes) -> FlightState | None:
    if len(payload) not in FC_STATE_SIZES:
        return None
    stamp, voltage, remaining, mode, armed, connected = FC_STATE_FIELDS.unpack_from(payload)
    if mode >= len(MODE_FLAGS) or armed not in (0, 1) or connected not in (0, 1):
        return None
    return FlightState(stamp, voltage, remaining, mode, bool(armed), bool(connected))


@dataclass(frozen=True)
class UdpDestination:
    socket: socket.socket
    port: int

    def write(self, packet: bytes) -> int:
        return self.socket.sendto(packet, (LOOPBACK, self.port))


def send_telemetry(encoder: mavlink.MAVLink, state: FlightState) -> None:
    mode = MODE_FLAGS[state.mode]
    if state.armed:
        mode |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    encoder.heartbeat_send(
        mavlink.MAV_TYPE_QUADROTOR,
        mavlink.MAV_AUTOPILOT_GENERIC,
        mode,
        0,
        mavlink.MAV_STATE_ACTIVE if state.armed else mavlink.MAV_STATE_STANDBY,
    )

    # FCState uses zero voltage before a battery report arrives. Preserve
    # unknown power fields using the MAVLink sentinels.
    voltage_known = 0 < state.voltage <= 60
    voltage_mv = round(state.voltage * 1000) if voltage_known else 65535
    remaining = -1
    if voltage_known and 0 <= state.remaining <= 100:
        remaining = round(state.remaining)
    encoder.sys_status_send(0, 0, 0, 0, voltage_mv, -1, remaining, 0, 0, 0, 0, 0, 0)
    encoder.battery_status_send(
        0,  # Single battery from FCState.
        mavlink.MAV_BATTERY_FUNCTION_ALL,
        mavlink.MAV_BATTERY_TYPE_UNKNOWN,
        32767,  # Unknown temperature.
        [voltage_mv] + [65535] * 9,
        -1,  # Unknown current.
        -1,  # Unknown charge consumed.
        -1,  # Unknown energy consumed.
        remaining,
    )


def run_bridge(
    zenoh_port: int, qgc_port: int, system_id: int, topic: str, stop: threading.Event
) -> None:
    latest = None
    lock = threading.Lock()

    def receive(sample):
        nonlocal latest
        state = decode_fc_state(bytes(sample.payload))
        if state is not None:
            with lock:
                if latest is None or state.timestamp_ns >= latest.timestamp_ns:
                    latest = state

    config = zenoh.Config.from_json5(build_zenoh_config(LOOPBACK, zenoh_port, "tcp"))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender, zenoh.open(config) as session:
        encoder = mavlink.MAVLink(
            UdpDestination(sender, qgc_port),
            srcSystem=system_id,
            srcComponent=mavlink.MAV_COMP_ID_AUTOPILOT1,
        )
        with session.declare_subscriber(topic, receive):
            LOG.info("Waiting for fresh %s. MAVLink destination %s:%d", topic, LOOPBACK, qgc_port)
            forwarding = False
            while not stop.is_set():
                with lock:
                    state = latest
                fresh = state is not None and state.is_fresh(time.monotonic_ns())
                if fresh:
                    if not forwarding:
                        LOG.info("Forwarding flight state for system %d", system_id)
                    send_telemetry(encoder, state)
                elif forwarding:
                    LOG.warning("Flight state is stale or disconnected. MAVLink telemetry paused.")
                forwarding = fresh
                stop.wait(1.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zenoh-port", type=int, default=7447, help="Local Zenoh TCP port")
    parser.add_argument("--qgc-port", type=int, default=14550, help="Local QGroundControl UDP port")
    parser.add_argument("--system-id", type=int, default=42, help="MAVLink system ID")
    parser.add_argument("--topic", default=FC_STATE_TOPIC, help="Exact Zenoh flight-state key")
    args = parser.parse_args()
    if not (1 <= args.zenoh_port <= 65535 and 1 <= args.qgc_port <= 65535):
        parser.error("Ports must be in [1, 65535]")
    if not 1 <= args.system_id <= 254:
        parser.error("MAVLink system ID must be in [1, 254]")
    if not args.topic or "*" in args.topic or "$" in args.topic:
        parser.error("Choose an exact flight-state topic")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    def shutdown(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, shutdown)
    try:
        run_bridge(args.zenoh_port, args.qgc_port, args.system_id, args.topic, threading.Event())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
