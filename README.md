# ROS 2 ↔ Zenoh topic bridge

Forward ROS 2 topics between machines and ROS domains over [Eclipse Zenoh](https://zenoh.io) — a lightweight, **RMW-agnostic**, standalone C++17 bridge with **zero-transcode** CDR passthrough.

> Because it is built on the `rcl` layer (not on DDS), it works with **any** RMW: Fast DDS, CycloneDDS, etc.

## Why use it

ROS 2's default DDS transport is awkward across machines: multicast discovery, a burst of UDP ports, and firewall/NAT friction. Zenoh gives you a single TCP port, automatic reconnect, and key-based routing. This bridge runs **one Zenoh node per machine** and forwards only the topics you configure:

```
 Machine A                          Machine B
  /chatter ── bridge A ──Zenoh── bridge B ──> /remote_chatter
```

## What it does (M1)

- **Zero transcode** — forwards raw serialized CDR; never decodes message fields.
- **RMW-agnostic** — `rclcpp::GenericSubscription`/`GenericPublisher` on the `rcl` layer.
- **Explicit whitelist** — only configured topics cross the wire.
- **Topic renaming** — import a remote topic under a different local name.
- **QoS** — reliability, transient-local durability, history depth.
- **Rate limiting** — per-route `max_frequency`.
- **Standalone binary** — no `zenohd` required; each bridge *is* a Zenoh node.

Not yet implemented: services/actions, automatic discovery, Zenoh history replay. See [`DESIGN.md`](DESIGN.md) for the roadmap.

## Requirements

- ROS 2 Humble (Ubuntu 22.04) or a compatible distro, with `rclcpp` installed.
- C++17 toolchain, CMake ≥ 3.16.
- Python 3 (`rclpy`, `std_msgs`) for the integration test.
- `libyaml-cpp-dev`.
- Eclipse Zenoh C/C++ libraries (`zenohc` + `zenoh-cpp`).

### Install dependencies

```bash
# yaml-cpp
sudo apt update
sudo apt install -y libyaml-cpp-dev

# Eclipse Zenoh apt repository (provides zenohc + zenoh-cpp)
curl -L https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key \
  | sudo gpg --dearmor --yes --output /etc/apt/keyrings/zenoh-public-key.gpg
echo "deb [signed-by=/etc/apt/keyrings/zenoh-public-key.gpg] https://download.eclipse.org/zenoh/debian-repo/ /" \
  | sudo tee /etc/apt/sources.list.d/zenoh.list
sudo apt update
sudo apt install -y libzenohc libzenohc-dev libzenohcpp-dev
```

## Build

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j
# binary: build/ros2_zenoh_bridge_node
```

## Configure

Copy `config/bridge.yaml.example` and edit it:

```yaml
zenoh:
  mode: peer                 # peer | client | router
  listen: ["tcp/0.0.0.0:7447"]
  connect: []                # e.g. ["tcp/10.0.0.2:7447"] to join a peer

bridge:
  node_name: zenoh_bridge
  publish:                   # local ROS topic -> Zenoh key
    - ros_topic: /chatter
      ros_type: std_msgs/msg/String
      zenoh_key_prefix: robot1   # key = robot1/chatter; empty -> "chatter"
      max_frequency: 10.0        # Hz; null / omit = unlimited
      qos: { reliable: true, transient_local: false, depth: 10 }
  subscribe:                 # exact Zenoh key -> local ROS topic
    - zenoh_key: robot1/chatter
      ros_topic: /remote_chatter
      ros_type: std_msgs/msg/String
      qos: { reliable: true, transient_local: false, depth: 10 }
```

### Routing rules

- **`publish`** — forwards a local topic to Zenoh. The Zenoh key is
  `{zenoh_key_prefix}/{topic without the leading /}`; an empty prefix yields the
  bare topic name.
- **`subscribe`** — imports the exact `zenoh_key` and republishes it locally under
  `ros_topic` (which may be renamed).
- `ros_type` must be `pkg/msg/Type` (message topics only in M1). Duplicate
  resolved keys are rejected at load time.

### QoS

| field | default | meaning |
|---|---|---|
| `reliable` | `true` | `true` → RELIABLE, `false` → BEST_EFFORT |
| `transient_local` | `false` | `true` → TRANSIENT_LOCAL, `false` → VOLATILE |
| `depth` | `10` | KEEP_LAST history depth (≥ 1) |

### Rate limiting

`max_frequency` (Hz) limits egress by average rate. Omit it or set `null` for
unlimited forwarding.

## Run

The local ROS domain is selected with `ROS_DOMAIN_ID` (default 0) and is
independent of the Zenoh topology.

```bash
./build/ros2_zenoh_bridge_node -c config/bridge.yaml
```

**Multi-machine**: give each bridge a reachable `listen` endpoint and put the
peer's address in `connect`. For topology details see the Zenoh
[configuration guide](https://zenoh.io/docs/manual/configuration/).

## Test

```bash
source /opt/ros/humble/setup.bash

# unit test (pure codec + throttle; no ROS/Zenoh needed)
ctest --test-dir build --output-on-failure

# end-to-end integration test (spawns two real bridges + rclpy, ~20–40 s)
python3 tests/integration.py
```

`tests/integration.py` defaults to `build/ros2_zenoh_bridge_node`; override with
`BRIDGE_BIN=/path/to/binary`. It covers round-trip, 1 MiB payloads, throttling,
whitelist isolation, and best-effort QoS, and exits non-zero on failure.

## License

Apache-2.0 — see [`LICENSE`](LICENSE).
