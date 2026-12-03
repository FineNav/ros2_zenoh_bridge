# ROS 2 ↔ Eclipse Zenoh topic bridge (M1)

A standalone, RMW-agnostic C++17 bridge that forwards an explicit whitelist of
ROS 2 topics to/from Eclipse Zenoh using **zero-transcode CDR passthrough**.
The authoritative specification is [`DESIGN.md`](DESIGN.md); this README covers
building, configuring, and the M1 implementation.

```
local ROS topic ──GenericSubscription──> [egress] + R2R header ──> Zenoh Publisher.put
                                                                        │
                                                                   Zenoh network
                                                                        │
local ROS topic <──GenericPublisher──< [ingress] validate/strip header <── Zenoh Subscriber
```

## Status (M1)

Implemented: whitelist egress/ingress routing, R2R wire codec, QoS mapping,
per-route `max_frequency` throttle, YAML config, Zenoh session lifecycle with a
retry/reconnect path. Not in M1: service bridging, runtime config reload,
automatic discovery, history replay (see DESIGN.md).

## Layout

| Path | Responsibility |
|---|---|
| `src/main.cpp` | CLI parsing, `rclcpp::init`, spin |
| `src/bridge_node.{hpp,cpp}` | `rclcpp::Node`; owns Zenoh session + route lists, reconnect |
| `src/route.{hpp,cpp}` | rule structs + YAML load/validate (no ROS/Zenoh) |
| `src/wire.{hpp,cpp}` | R2R header encode/decode (pure, no ROS/Zenoh) |
| `src/qos.hpp` | QoS description + frequency throttle (pure) |
| `src/egress.{hpp,cpp}` | GenericSubscription → R2R header → `Publisher::put` |
| `src/ingress.{hpp,cpp}` | Subscriber → validate/strip header → GenericPublisher |
| `tests/wire_test.cpp` | dependency-free codec + throttle tests |
| `config/bridge.yaml.example` | example whitelist config |

`egress`/`ingress` are the only modules that touch the rclcpp `Generic*` API and
Zenoh. `wire` and `qos` are pure and compile with a plain C++17 compiler.

## Dependencies

Tested on Ubuntu 22.04 with ROS 2 Humble (rclcpp + Fast DDS) and the Eclipse
Zenoh Debian packages.

- ROS 2 Humble with `rclcpp` (source `/opt/ros/humble/setup.bash`)
- `yaml-cpp`
- Eclipse Zenoh C/C++: `libzenohc`, `libzenohc-dev`, `libzenohcpp-dev`
  (provides the CMake target `zenohcxx::zenohc`)
- `Threads` + CMake ≥ 3.16
- Python 3 with `rclpy` and `std_msgs` for the integration test (shipped with ROS 2)

### Install on a fresh Ubuntu + ROS 2 machine

```bash
# YAML config parser
sudo apt install -y libyaml-cpp-dev

# Eclipse Zenoh apt repository (public key + source entry)
sudo mkdir -p /etc/apt/keyrings
sudo wget -O /etc/apt/keyrings/zenoh-public-key \
  https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key
sudo chmod 644 /etc/apt/keyrings/zenoh-public-key
echo "deb [signed-by=/etc/apt/keyrings/zenoh-public-key] https://download.eclipse.org/zenoh/debian-repo/ /" \
  | sudo tee /etc/apt/sources.list.d/zenoh.list > /dev/null
sudo apt update
sudo apt install -y libzenohc libzenohc-dev libzenohcpp-dev

# ROS 2 must be installed separately (e.g. the official Humble apt packages)
source /opt/ros/humble/setup.bash
```

If `wget` is not available, fetch the key with
`curl -fsSL https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key -o /etc/apt/keyrings/zenoh-public-key`
instead.

## Build

```bash
source /opt/ros/humble/setup.bash

# Wire/qos test only — works without ROS or Zenoh:
cmake -S . -B build-wire -DBRIDGE_WIRE_ONLY=ON
cmake --build build-wire
./build-wire/wire_test

# Full bridge node (requires the Zenoh packages above):
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure   # unit test
```

Or build/run the unit test directly:

```bash
g++ -std=c++17 -Isrc tests/wire_test.cpp -o /tmp/wire_test && /tmp/wire_test
```

This repository has no `package.xml`, so `colcon` is not used; CMake is driven
directly. The Zenoh Debian packages install into `/usr`, so no
`CMAKE_PREFIX_PATH` tweak is normally needed.

## Run

```bash
cp config/bridge.yaml.example config/bridge.yaml
# edit config/bridge.yaml
./build/ros2_zenoh_bridge_node -c config/bridge.yaml
```

`--ros-args ...` is passed through to `rclcpp`; the local ROS domain is selected
with the usual `ROS_DOMAIN_ID` environment variable and is independent of the
Zenoh topology.

## Configuration

```yaml
zenoh:
  mode: peer                 # peer | client | router
  listen: ["tcp/0.0.0.0:7447"]
  connect: []                # e.g. ["tcp/10.0.0.2:7447"]

bridge:
  node_name: zenoh_bridge
  publish:
    - ros_topic: /chatter
      ros_type: std_msgs/msg/String
      zenoh_key_prefix: robot1     # default "ros2"; empty -> bare topic name
      max_frequency: 10.0          # Hz; omit or null = unlimited
      qos: { reliable: true, transient_local: false, depth: 10 }
  subscribe:
    - zenoh_key: robot2/chatter    # exact key
      ros_topic: /remote_chatter
      ros_type: std_msgs/msg/String
      qos: { reliable: true, transient_local: false, depth: 10 }
```

Routing rules:

- **Egress** `publish[]`: Zenoh key = `{zenoh_key_prefix}/{ros_topic without leading /}`;
  an empty prefix yields the trimmed topic name alone.
- **Ingress** `subscribe[]`: subscribes to the exact `zenoh_key` and publishes to
  the configured local `ros_topic` (which may be renamed).
- Only `msg` types (`pkg/msg/Type`) are accepted in M1. Duplicate resolved
  egress keys and duplicate ingress keys are rejected at load time.

### QoS mapping

| Field | Default | Mapping |
|---|---|---|
| `reliable` | `true` | `true` → RELIABLE, `false` → BEST_EFFORT |
| `transient_local` | `false` | `true` → TRANSIENT_LOCAL, `false` → VOLATILE |
| `depth` | `10` | KEEP_LAST with depth ≥ 1 |

### Throttle

`max_frequency` (Hz) gates egress samples by average rate:
`(sent + 1) / elapsed <= limit`. Omit it or set it to `null` for unlimited.
The window resets after `max(1/limit, 1 s)`.

## Wire format

| offset | size | field |
|---|---|---|
| 0 | 3 | magic `R2R` |
| 3 | 1 | version `1` |
| 4 | 4 | type-name length N (u32 little-endian) |
| 8 | N | UTF-8 type name, e.g. `std_msgs/msg/String` |
| 8+N | … | ROS CDR payload |

Egress prepends the header; ingress validates and strips it. Ingress rejects:

- bad magic (`BadMagic`)
- unsupported version (`BadVersion`)
- type-name length out of range — `N == 0`, `N > 4096`, or `N` larger than the
  remaining payload (`TypeNameLengthOutOfRange`)
- type name different from the subscribed `ros_type` (`TypeMismatch`)
- CDR body shorter than 4 bytes (`CdrTooShort`)

## Session lifecycle

`BridgeNode` builds a Zenoh config from the `zenoh:` section (`mode`,
`listen/endpoints`, `connect/endpoints`), opens one session, then creates all
routes. Routes are torn down before the session is closed. If the initial
connection fails, the node stays alive and a 5-second wall timer retries; a
public `reconnect()` performs an explicit teardown/rebuild.

## Tests

### Unit test (`wire` / `qos`)

`tests/wire_test.cpp` covers codec round-trips, exact byte layout, every
rejection case above, a 1 MiB payload, and the throttle boundaries. It has no
ROS or Zenoh dependency and also validates the pure `qos.hpp` throttle.

```bash
g++ -std=c++17 -Isrc tests/wire_test.cpp -o /tmp/wire_test && /tmp/wire_test
# or, after configuring the CMake build:
ctest --test-dir build --output-on-failure
```

### Run the integration test

`tests/integration.py` is a real end-to-end test: it spawns two
`build/ros2_zenoh_bridge_node` processes on distinct ROS domains
(`ROS_DOMAIN_ID=71` and `72`) and distinct Zenoh listen ports, connects them
over loopback TCP (bridge B `connect`s to bridge A's `listen` endpoint), and
drives them with `rclpy`.

```bash
source /opt/ros/humble/setup.bash
python3 tests/integration.py
```

It generates its own throwaway YAML configs and cleans up both bridge
processes. It verifies:

1. basic cross-domain round-trip in both directions with exact content;
2. a 1 MiB string followed by short and empty strings, intact;
3. `max_frequency` actually limits the delivered rate;
4. a topic absent from the whitelist is not forwarded (plus a positive control);
5. best-effort QoS routes work in both directions without crashing.

It prints a PASS/FAIL line per case and a summary, and exits non-zero on any
failure (usable directly from CI). The binary path defaults to
`build/ros2_zenoh_bridge_node`; override it with `BRIDGE_BIN=/path/to/binary`.
The run takes roughly 20–40 seconds because it waits for DDS discovery and the
Zenoh peer link before asserting.
