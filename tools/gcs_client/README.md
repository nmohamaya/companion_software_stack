# GCS Client

A Python tool for subscribing to drone telemetry over a Zenoh network link.

## Read-only QGroundControl telemetry

The bridge reads flight-controller state from the local Zenoh router and sends
MAVLink heartbeat and battery messages at 1 Hz to QGroundControl on the same
Linux machine. Its default system ID is 42 so you can distinguish it from
PX4's direct stream. Stale or disconnected flight state pauses transmission.

From the repository root, install the bridge dependencies into a virtual
environment and start the bridge.

```bash
python3 -m venv build/venv-gcs
build/venv-gcs/bin/python -m pip install -r tools/gcs_client/requirements-qgc.txt
build/venv-gcs/bin/python -m tools.gcs_client.qgc_telemetry
```

The default endpoints are TCP `127.0.0.1:7447` for Zenoh and UDP
`127.0.0.1:14550` for QGroundControl. Use `--zenoh-port`, `--qgc-port`,
and `--system-id` to match your setup. For a namespaced stack, pass the
exact FC state key with `--topic`.

To try it with Gazebo, run a Zenoh router listening on TCP `127.0.0.1:7447`
and use your existing Gazebo profile with an explicit client connection.
If you have [zenohd](https://zenoh.io/docs/getting-started/installation/),
start the router in a separate terminal.

```bash
zenohd --listen tcp/127.0.0.1:7447 --rest-http-port none
```

You can generate a local profile under `build/` from the default profile.

```bash
mkdir -p build
python3 - <<'PY'
import json
from pathlib import Path

config = json.loads(Path("config/gazebo_sitl.json").read_text())
config.setdefault("zenoh", {})["network"] = {
    "enabled": True,
    "mode": "client",
    "connect_endpoints": ["tcp/127.0.0.1:7447"],
    "multicast_scouting": False,
    "gossip_scouting": False,
}
Path("build/gazebo-qgc.json").write_text(json.dumps(config, indent=2))
PY
bash tests/run_scenario_gazebo.sh config/scenarios/02_obstacle_avoidance.json \
    --base-config build/gazebo-qgc.json --timeout 420
```

Open [MAVLink Inspector](https://docs.qgroundcontrol.com/Stable_V5.0/en/qgc-user-guide/analyze_view/mavlink_inspector.html)
in QGroundControl and select system 42. Check `HEARTBEAT`, `SYS_STATUS`,
and `BATTERY_STATUS`. Use a matching [UDP link](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html)
if you override the destination port.

The bridge reports the armed flag and the existing Stabilize, Guided, and
Auto categories. RTL also displays as Auto because the generic heartbeat has
one automatic-mode flag. GPS map position and operator commands are tracked
in [#34](https://github.com/nmohamaya/companion_software_stack/issues/34).

## Quick Start

```bash
# Install dependencies
pip install -r requirements.txt

# Connect to drone on default port
python3 gcs_client.py --drone-ip 192.168.1.10

# Subscribe to specific topics
python3 gcs_client.py --drone-ip 192.168.1.10 --key "drone/slam/*"

# Show periodic statistics
python3 gcs_client.py --drone-ip 10.0.0.2 --stats-interval 5
```

## Options

| Flag | Default | Description |
|------|---------|-------------|
| `--drone-ip` | *(required)* | IP address of the drone |
| `--port` | 7447 | Zenoh TCP port on the drone |
| `--protocol` | tcp | Transport protocol (tcp/udp/tls) |
| `--key` | `drone/**` | Zenoh key expression filter |
| `--stats-interval` | 0 | Print stats every N seconds (0 = off) |

> **Security note:** The default `tcp` protocol uses plaintext with no
> authentication — suitable for development only. For production, use
> `--protocol tls` with proper certificates configured in the Zenoh
> session. See [PRODUCTION_READINESS.md](../../docs/architecture/PRODUCTION_READINESS.md)
> items 2.1 and 2.6.

## Wire Format

Messages are prefixed with a 24-byte packed header:

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 4 | magic | `0x4E4F5244` ("DRON" LE) |
| 4 | 1 | version | Wire format version (1) |
| 5 | 1 | flags | Reserved |
| 6 | 2 | msg_type | `WireMessageType` enum |
| 8 | 4 | payload_size | Payload bytes after header |
| 12 | 8 | timestamp_ns | Sender's timestamp |
| 20 | 4 | sequence | Per-topic counter |

See `common/ipc/include/ipc/wire_format.h` for the C++ definition.
