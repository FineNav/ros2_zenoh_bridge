# AGENTS.md — developer / agent guide

Authoritative context for anyone (human or AI agent) modifying this repository.
The user-facing doc is [`README.md`](README.md); the design rationale lives in
[`DESIGN.md`](DESIGN.md). Read this before changing code.

## 1. What this is

A standalone, **RMW-agnostic** C++17 bridge that forwards an explicit whitelist
of ROS 2 topics over Eclipse Zenoh with **zero-transcode CDR passthrough**.

- Data plane: `rclcpp::GenericSubscription` / `GenericPublisher` (the `rcl`
  layer — never DDS), so it works with any RMW.
- Wire: a custom `R2R` header + raw serialized CDR. No message decoding, no
  rosidl codegen.
- Routing: explicit whitelist (config-driven), not auto-discovery.
- M1 scope: topics only. Services/actions, auto-discovery, and history replay
  are future work.

## 2. Build & test (exact commands)

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build && cmake --build build -j

# unit test (pure codec + throttle; also buildable without ROS/Zenoh)
ctest --test-dir build --output-on-failure
# dependency-free build of just the unit test:
cmake -S . -B build-wire -DBRIDGE_WIRE_ONLY=ON && cmake --build build-wire

# real end-to-end test (spawns two bridge processes + rclpy, ~20–40 s)
python3 tests/integration.py            # BRIDGE_BIN=/path/to/binary to override
```

Dependencies (Ubuntu): `libyaml-cpp-dev`, and from the Eclipse Zenoh apt repo
`libzenohc`/`libzenohc-dev`/`libzenohcpp-dev`. Exact steps are in README.

## 3. Module map & dependency direction

Only upper modules may depend on lower ones. `wire` and `qos` are **pure**
(no ROS, no Zenoh) and must stay that way — that is what keeps them trivially
unit-testable with a plain C++17 compiler.

| file | responsibility | depends on |
|---|---|---|
| `src/wire.{hpp,cpp}` | R2R header encode/decode (byte-level) | stdlib only |
| `src/qos.hpp` | `QosSpec` + `Throttle` (average-rate gate) | stdlib only |
| `src/route.{hpp,cpp}` | rule structs + YAML load/validate | `qos`, yaml-cpp |
| `src/egress.{hpp,cpp}` | `GenericSubscription` → +R2R header → `Publisher::put` | ROS + Zenoh, `route`/`wire`/`qos` |
| `src/ingress.{hpp,cpp}` | `Subscriber` → validate/strip R2R → `GenericPublisher` | ROS + Zenoh, `route`/`wire`/`qos` |
| `src/bridge_node.{hpp,cpp}` | owns Zenoh session + route lists; reconnect | ROS + Zenoh, `egress`/`ingress`/`route` |
| `src/main.cpp` | CLI parse, `rclcpp::init`, spin | `bridge_node`, `route` |

`egress` and `ingress` are the **only** modules allowed to touch the rclcpp
`Generic*` API and the Zenoh API. Keep it that way.

## 4. Data flow (one message, end to end)

```
egress:  ROS topic --GenericSubscription--> +R2R header --> zenoh Publisher.put
ingress: zenoh Subscriber --> validate/strip R2R --> GenericPublisher --> ROS topic
```

- **Egress** — `EgressRoute::onRosMessage` reads the raw CDR via
  `message->get_rcl_serialized_message()`, applies the throttle, calls
  `wire::encode(ros_type, cdr)`, then `publisher_->put(...)`.
- **Ingress** — `IngressRoute::onZenohSample` calls
  `wire::decode(raw, ros_type, ...)`, which validates and strips the header,
  then copies the CDR into an `rclcpp::SerializedMessage` and publishes it.

## 5. Wire format (R2R)

| offset | size | field |
|---|---|---|
| 0 | 3 | magic `R2R` |
| 3 | 1 | version `1` |
| 4 | 4 | type-name length N (u32 little-endian) |
| 8 | N | UTF-8 type name (`pkg/msg/Type`) |
| 8+N | … | ROS CDR (≥ 4 bytes) |

Constants live in `wire.hpp` (`kFixedHeaderSize=8`, `kMinCdrSize=4`,
`kMaxTypeNameLength=4096`). Ingress rejects bad magic/version, `N` out of range,
type-name mismatch, and CDR < 4 bytes — see the `DecodeError` enum in `wire.hpp`.

## 6. Configuration schema

Top-level `zenoh:` (`mode`, `listen`, `connect`) and `bridge:` (`node_name`,
`publish[]`, `subscribe[]`). Field meanings are in README; the example is
`config/bridge.yaml.example`. Validation lives in `route.cpp::loadConfig` —
rejects non-`pkg/msg/Type`, non-absolute `ros_topic`, `depth < 1`, non-finite /
non-positive `max_frequency`, and duplicate resolved keys.

## 7. Concurrency model

- `BridgeNode` runs on a `MultiThreadedExecutor` (2 threads). Zenoh callbacks
  (ingress) run on **Zenoh's own threads**, not the executor. So egress (ROS
  callback) and ingress (Zenoh callback) can run concurrently.
- `EgressRoute`: `throttle_mutex_` (throttle state), `publisher_mutex_`
  (publisher handle), `atomic<bool> active_` (stop flag). The callback re-checks
  `active_` under the publisher lock before `put`.
- `IngressRoute`: `publisher_mutex_` + `atomic<bool> active_`.
- `BridgeNode`: `mutex_` serializes `connectLocked` / `disconnectLocked` /
  `reconnect`. Routes are torn down **before** the Zenoh session is closed, so no
  callback outlives its Zenoh handle.

## 8. Design invariants (do not break)

1. **Zero transcode** — never deserialize message fields in the data path.
2. **Type safety** — ingress validates the R2R type name against the configured
   `ros_type` before publishing locally.
3. **Pure `wire`/`qos`** — no ROS/Zenoh deps.
4. **Whitelist routing** — no implicit forwarding.
5. **Session lifecycle** — initial connect failure does not exit; 5 s retry
   timer; `reconnect()` tears down and rebuilds.

## 9. How to extend

- **Add a config field**: struct in `route.hpp`, parse+validate in
  `route.cpp::loadConfig`, consume in `egress`/`ingress`/`bridge_node`.
- **Services (M2)**: new modules analogous to egress/ingress, using
  `rcl_service`/`rcl_client` + a type-support handle. Keep the same split:
  a "route" module (structs + validation) plus one module per direction.
- **New wire version**: bump `kVersion`, add a `decode` branch; keep old readers
  working or reject cleanly with `BadVersion`.
- **Wire the integration test into CTest**: it is run directly on purpose (it
  needs the ROS environment); add it behind an option only if CI provides ROS.

## 10. Gotchas

- `RCLCPP_*` logs go to **stderr**, not stdout — capture with `2>&1`.
- `main.cpp` filters its own `-c/--config/-h` args before `rclcpp::init`;
  passing them through would throw `UnknownROSArgsError`. Preserve this when
  adding CLI flags — `rclcpp::init` must receive only `argv[0]` + the
  `--ros-args ...` tail.
- yaml-cpp's Debian package exports the un-namespaced `yaml-cpp` target (not
  `yaml-cpp::yaml-cpp`); `CMakeLists.txt` already handles both.
- Zenoh handles (`Publisher`, `Subscriber`) are move-only and must be released
  (routes destroyed) before the session closes.
- `build/` and `config/bridge.yaml` are gitignored.

## 11. Commit convention

The maintainer does **not** want `Co-Authored-By` lines in commit messages.
Write a plain subject + body, no coauthor/trailer lines.
