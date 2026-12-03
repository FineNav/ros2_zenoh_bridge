#!/usr/bin/env python3
"""End-to-end integration test for the ROS 2 -> Zenoh topic bridge.

Spawns two real bridge processes on distinct ROS domains (and distinct Zenoh
listen ports), connects them over loopback TCP, and drives them with rclpy:

  domain A (bridge_a) --Zenoh--> domain B (bridge_b)
  domain A <--Zenoh-- domain B (bridge_b)

Covered cases:
  (a) basic cross-domain round-trip, both directions, exact content
  (b) 1 MiB string followed by short/empty strings, exact contents
  (c) max_frequency throttle actually limits the delivered rate
  (d) a topic absent from the whitelist is not forwarded (with a positive control)
  (e) best-effort QoS route works in both directions (does not crash)

Run (after sourcing ROS):
    source /opt/ros/humble/setup.bash
    python3 tests/integration.py

The binary defaults to <repo>/build/ros2_zenoh_bridge_node; override with
BRIDGE_BIN=/path/to/binary. Exits non-zero if any case fails.
"""

import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BINARY = ROOT / "build" / "ros2_zenoh_bridge_node"

try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from std_msgs.msg import String
except ImportError as exc:  # pragma: no cover - environment guard
    sys.stderr.write(
        "error: cannot import rclpy/std_msgs (%s)\n"
        "       source /opt/ros/humble/setup.bash before running this test\n" % exc
    )
    sys.exit(2)


# ---------------------------------------------------------------------------
# Small utilities
# ---------------------------------------------------------------------------

def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_true(predicate, timeout, description, poll=0.05):
    """Poll `predicate` until true or timeout. Returns bool."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            if predicate():
                return True
        except Exception:
            pass
        time.sleep(poll)
    try:
        return bool(predicate())
    except Exception as exc:
        print("  [debug] predicate for %s raised: %s" % (description, exc))
        return False


def qos_profile(reliable=True, depth=10):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class Recorder:
    """Thread-safe message recorder used as a subscription callback."""

    def __init__(self):
        self._lock = threading.Lock()
        self._messages = []

    def callback(self, msg):
        with self._lock:
            self._messages.append(msg.data)

    def clear(self):
        with self._lock:
            self._messages.clear()

    def snapshot(self):
        with self._lock:
            return list(self._messages)

    def wait_for(self, predicate, timeout, poll=0.02):
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if predicate(list(self._messages)):
                    return True
            time.sleep(poll)
        with self._lock:
            return predicate(list(self._messages))

    def wait_last(self, value, timeout):
        return self.wait_for(lambda msgs: bool(msgs) and msgs[-1] == value, timeout)


class DomainRos:
    """An rclpy node bound to one ROS domain (one DDS context)."""

    def __init__(self, domain_id, name):
        self.domain_id = domain_id
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain_id)
        self.node = Node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()
        self._subscriptions = []

    def create_publisher(self, topic, msg_type, reliable=True):
        return self.node.create_publisher(msg_type, topic, qos_profile(reliable))

    def create_subscriber(self, topic, msg_type, recorder, reliable=True):
        sub = self.node.create_subscription(
            msg_type, topic, recorder.callback, qos_profile(reliable)
        )
        self._subscriptions.append(sub)
        return sub

    def count_publishers(self, topic):
        return self.node.count_publishers(topic)

    def shutdown(self):
        try:
            self.executor.shutdown(timeout_sec=2.0)
        except Exception:
            pass
        for sub in self._subscriptions:
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown(context=self.context)
        except Exception:
            pass


class BridgeProcess:
    """A bridge subprocess with drained output and session-ready detection."""

    def __init__(self, name, binary, config_path, domain_id):
        self.name = name
        self.lines = []
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = str(domain_id)
        self.proc = subprocess.Popen(
            [str(binary), "-c", str(config_path)],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            self.lines.append(line.rstrip())

    def alive(self):
        return self.proc.poll() is None

    def wait_for_line(self, needle, timeout):
        return wait_true(lambda: any(needle in line for line in self.lines),
                         timeout, "%s log: %s" % (self.name, needle))

    def wait_ready(self, timeout=20.0):
        if not self.wait_for_line("Zenoh session open", timeout):
            return False
        return self.alive()

    def logs(self):
        return "\n".join(self.lines[-80:])

    def stop(self):
        if self.proc.poll() is None:
            try:
                self.proc.send_signal(signal.SIGTERM)
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass


def send_and_wait(publisher, recorder, data, timeout=10.0, period=0.1):
    """Publish `data` until the recorder sees it (tolerates discovery/links)."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        publisher.publish(String(data=data))
        if recorder.wait_for(lambda msgs: data in msgs, period):
            return True
    return False


# ---------------------------------------------------------------------------
# Config generation
# ---------------------------------------------------------------------------

def bridge_yaml(node_name, listen_port, connect_port, publish, subscribe):
    lines = [
        "zenoh:",
        "  mode: peer",
        '  listen: ["tcp/127.0.0.1:%d"]' % listen_port,
    ]
    if connect_port is not None:
        lines.append('  connect: ["tcp/127.0.0.1:%d"]' % connect_port)
    else:
        lines.append("  connect: []")
    lines.append("bridge:")
    lines.append("  node_name: %s" % node_name)

    lines.append("  publish:")
    for rule in publish:
        lines.append("    - ros_topic: %s" % rule["ros_topic"])
        lines.append("      ros_type: %s" % rule["ros_type"])
        lines.append("      zenoh_key_prefix: %s" % rule.get("prefix", "ros2"))
        if rule.get("max_frequency") is not None:
            lines.append("      max_frequency: %s" % rule["max_frequency"])
        qos = rule.get("qos", {})
        lines.append(
            "      qos: { reliable: %s, transient_local: %s, depth: %d }"
            % (
                "true" if qos.get("reliable", True) else "false",
                "true" if qos.get("transient_local", False) else "false",
                qos.get("depth", 10),
            )
        )

    lines.append("  subscribe:")
    for rule in subscribe:
        lines.append("    - zenoh_key: %s" % rule["zenoh_key"])
        lines.append("      ros_topic: %s" % rule["ros_topic"])
        lines.append("      ros_type: %s" % rule["ros_type"])
        qos = rule.get("qos", {})
        lines.append(
            "      qos: { reliable: %s, transient_local: %s, depth: %d }"
            % (
                "true" if qos.get("reliable", True) else "false",
                "true" if qos.get("transient_local", False) else "false",
                qos.get("depth", 10),
            )
        )
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Test cases
# ---------------------------------------------------------------------------

class Harness:
    def __init__(self):
        self.results = []

    def record(self, name, ok, detail=""):
        self.results.append((name, ok, detail))
        status = "PASS" if ok else "FAIL"
        suffix = (" — " + detail) if detail else ""
        print("[%s] %s%s" % (status, name, suffix), flush=True)

    def summary(self):
        passed = sum(1 for _, ok, _ in self.results if ok)
        failed = len(self.results) - passed
        print("\n=== INTEGRATION RESULT: %d passed, %d failed ===" % (passed, failed))
        return failed == 0


def run_case(harness, name, fn):
    try:
        ok, detail = fn()
    except Exception:
        ok, detail = False, "exception:\n" + traceback.format_exc()
    harness.record(name, ok, detail)


def main():
    binary = Path(os.environ.get("BRIDGE_BIN", str(DEFAULT_BINARY)))
    if not binary.is_file():
        sys.stderr.write(
            "error: bridge binary not found at %s\n"
            "       build it first: source /opt/ros/humble/setup.bash && "
            "cmake -S . -B build && cmake --build build -j\n" % binary
        )
        return 2

    port_a = free_port()
    port_b = free_port()
    while port_b == port_a:
        port_b = free_port()

    config_a = [
        dict(ros_topic="/to_b", ros_type="std_msgs/msg/String", prefix="bridgeA"),
        dict(ros_topic="/to_b_throttled", ros_type="std_msgs/msg/String",
             prefix="bridgeA", max_frequency=2.0),
        dict(ros_topic="/to_b_best_effort", ros_type="std_msgs/msg/String",
             prefix="bridgeA", qos={"reliable": False}),
    ]
    subscribe_a = [
        dict(zenoh_key="bridgeB/to_a", ros_topic="/from_b",
             ros_type="std_msgs/msg/String"),
        dict(zenoh_key="bridgeB/to_a_best_effort", ros_topic="/from_b_best_effort",
             ros_type="std_msgs/msg/String", qos={"reliable": False}),
    ]
    config_b = [
        dict(ros_topic="/to_a", ros_type="std_msgs/msg/String", prefix="bridgeB"),
        dict(ros_topic="/to_a_best_effort", ros_type="std_msgs/msg/String",
             prefix="bridgeB", qos={"reliable": False}),
    ]
    subscribe_b = [
        dict(zenoh_key="bridgeA/to_b", ros_topic="/from_a",
             ros_type="std_msgs/msg/String"),
        dict(zenoh_key="bridgeA/to_b_throttled", ros_topic="/from_throttled",
             ros_type="std_msgs/msg/String"),
        dict(zenoh_key="bridgeA/to_b_best_effort", ros_topic="/from_a_best_effort",
             ros_type="std_msgs/msg/String", qos={"reliable": False}),
        # Negative control: bridge A never publishes this key because the
        # source topic /not_whitelisted is not in bridge A's whitelist.
        dict(zenoh_key="bridgeA/other_key", ros_topic="/from_b_other",
             ros_type="std_msgs/msg/String"),
    ]

    tmpdir = Path(tempfile.mkdtemp(prefix="r2r_it_"))
    cfg_a = tmpdir / "bridge_a.yaml"
    cfg_b = tmpdir / "bridge_b.yaml"
    cfg_a.write_text(bridge_yaml("bridge_a", port_a, None, config_a, subscribe_a))
    cfg_b.write_text(bridge_yaml("bridge_b", port_b, port_a, config_b, subscribe_b))

    print("repository : %s" % ROOT)
    print("binary     : %s" % binary)
    print("configs    : %s" % tmpdir)
    print("bridge A   : ROS_DOMAIN_ID=71 zenoh listen tcp/127.0.0.1:%d" % port_a)
    print("bridge B   : ROS_DOMAIN_ID=72 zenoh listen tcp/127.0.0.1:%d "
          "connect tcp/127.0.0.1:%d" % (port_b, port_a), flush=True)

    bridges = []
    dom_a = None
    dom_b = None
    harness = Harness()
    try:
        bridges.append(BridgeProcess("bridge_a", binary, cfg_a, 71))
        bridges.append(BridgeProcess("bridge_b", binary, cfg_b, 72))

        if not all(b.wait_ready(timeout=25) for b in bridges):
            for b in bridges:
                print("\n--- %s logs ---\n%s" % (b.name, b.logs()))
            print("\n[FAIL] bridge startup / session open")
            return 1
        print("both bridges reported an open Zenoh session", flush=True)

        dom_a = DomainRos(71, "it_domain_a")
        dom_b = DomainRos(72, "it_domain_b")

        pub_to_b = dom_a.create_publisher("/to_b", String)
        pub_to_b_throttled = dom_a.create_publisher("/to_b_throttled", String)
        pub_to_b_be = dom_a.create_publisher("/to_b_best_effort", String, reliable=False)
        pub_not_whitelisted = dom_a.create_publisher("/not_whitelisted", String)
        pub_to_a = dom_b.create_publisher("/to_a", String)
        pub_to_a_be = dom_b.create_publisher("/to_a_best_effort", String, reliable=False)

        rec_from_a = Recorder()
        rec_from_throttled = Recorder()
        rec_from_a_be = Recorder()
        rec_from_b_other = Recorder()
        rec_from_b = Recorder()
        rec_from_b_be = Recorder()

        dom_b.create_subscriber("/from_a", String, rec_from_a)
        dom_b.create_subscriber("/from_throttled", String, rec_from_throttled)
        dom_b.create_subscriber("/from_a_best_effort", String, rec_from_a_be, reliable=False)
        dom_b.create_subscriber("/from_b_other", String, rec_from_b_other)
        dom_a.create_subscriber("/from_b", String, rec_from_b)
        dom_a.create_subscriber("/from_b_best_effort", String, rec_from_b_be, reliable=False)

        # Wait for DDS discovery between rclpy and both bridges.
        discovery_ok = all([
            wait_true(lambda: pub_to_b.get_subscription_count() >= 1, 15,
                      "A egress /to_b matched"),
            wait_true(lambda: pub_to_b_throttled.get_subscription_count() >= 1, 15,
                      "A egress /to_b_throttled matched"),
            wait_true(lambda: pub_to_b_be.get_subscription_count() >= 1, 15,
                      "A egress /to_b_best_effort matched"),
            wait_true(lambda: pub_to_a.get_subscription_count() >= 1, 15,
                      "B egress /to_a matched"),
            wait_true(lambda: pub_to_a_be.get_subscription_count() >= 1, 15,
                      "B egress /to_a_best_effort matched"),
            wait_true(lambda: dom_b.count_publishers("/from_a") >= 1, 15,
                      "B ingress /from_a published"),
            wait_true(lambda: dom_b.count_publishers("/from_throttled") >= 1, 15,
                      "B ingress /from_throttled published"),
            wait_true(lambda: dom_b.count_publishers("/from_a_best_effort") >= 1, 15,
                      "B ingress /from_a_best_effort published"),
            wait_true(lambda: dom_b.count_publishers("/from_b_other") >= 1, 15,
                      "B ingress /from_b_other published"),
            wait_true(lambda: dom_a.count_publishers("/from_b") >= 1, 15,
                      "A ingress /from_b published"),
            wait_true(lambda: dom_a.count_publishers("/from_b_best_effort") >= 1, 15,
                      "A ingress /from_b_best_effort published"),
        ])
        if not discovery_ok:
            for b in bridges:
                print("\n--- %s logs ---\n%s" % (b.name, b.logs()))
            harness.record("dds_discovery", False, "rclpy/bridge endpoints did not match")
            return 1
        print("all rclpy/bridge ROS endpoints discovered", flush=True)

        # Wait for the Zenoh peer link by round-tripping a probe; retries cover
        # the time until bridge B's connect to bridge A has completed.
        rec_from_a.clear()
        link_ok = send_and_wait(pub_to_b, rec_from_a, "link-probe", timeout=20.0)
        if not link_ok:
            for b in bridges:
                print("\n--- %s logs ---\n%s" % (b.name, b.logs()))
            harness.record("zenoh_link", False, "no probe message crossed the peers")
            return 1
        print("zenoh peer link verified", flush=True)

        # ---- (a) basic round-trip both directions -------------------------
        def case_basic():
            rec_from_a.clear()
            text_ab = "hello-from-A-basic"
            if not send_and_wait(pub_to_b, rec_from_a, text_ab):
                return False, "A->B message not received"
            got = rec_from_a.snapshot()
            if text_ab not in got:
                return False, "A->B content mismatch: %r" % (got,)

            rec_from_b.clear()
            text_ba = "hello-from-B-basic"
            if not send_and_wait(pub_to_a, rec_from_b, text_ba):
                return False, "B->A message not received"
            got = rec_from_b.snapshot()
            if text_ba not in got:
                return False, "B->A content mismatch: %r" % (got,)
            return True, "A->B and B->A exact content"

        run_case(harness, "basic_roundtrip", case_basic)

        # ---- (b) 1 MiB then short/empty -----------------------------------
        def case_large_then_small():
            large = "L" * (1024 * 1024)
            rec_from_a.clear()
            if not send_and_wait(pub_to_b, rec_from_a, large, timeout=20.0):
                return False, "1 MiB message not received"
            got = rec_from_a.snapshot()
            if large not in got:
                return False, "1 MiB content mismatch (len=%d)" % len(got[0] if got else "")

            # Send the two follow-ups once each; republish only if lost.
            for expected in ("short-after-large", ""):
                rec_from_a.clear()
                if not send_and_wait(pub_to_b, rec_from_a, expected):
                    return False, "follow-up %r not received" % expected
                got = rec_from_a.snapshot()
                if got[-1] != expected:
                    return False, "follow-up mismatch: last=%r expected=%r" % (got[-1], expected)
            return True, "1 MiB + short + empty intact"

        run_case(harness, "large_then_small_payloads", case_large_then_small)

        # ---- (c) max_frequency throttle -----------------------------------
        def case_throttle():
            rec_from_throttled.clear()
            sent = 0
            start = time.time()
            while time.time() - start < 3.0:
                pub_to_b_throttled.publish(String(data="throttle-%d" % sent))
                sent += 1
                time.sleep(0.02)  # ~50 Hz
            time.sleep(0.5)
            received = len(rec_from_throttled.snapshot())
            # 2 Hz average gate over ~3 s should admit only a handful.
            if received < 1:
                return False, "sent %d, received 0 (throttle too aggressive / broken)" % sent
            if received > 15 or received * 2 >= sent:
                return False, "sent %d, received %d (throttle did not limit)" % (sent, received)
            return True, "sent %d, received %d (limit 2 Hz)" % (sent, received)

        run_case(harness, "max_frequency_throttle", case_throttle)

        # ---- (d) non-whitelisted topic is not forwarded -------------------
        def case_not_whitelisted():
            rec_from_b_other.clear()
            for _ in range(10):
                pub_not_whitelisted.publish(String(data="should-not-forward"))
                time.sleep(0.05)
            time.sleep(1.5)
            leaked = rec_from_b_other.snapshot()
            if leaked:
                return False, "non-whitelisted topic leaked: %r" % (leaked,)
            # Positive control: the same bridges still forward whitelisted data.
            rec_from_a.clear()
            if not send_and_wait(pub_to_b, rec_from_a, "after-negative-control"):
                return False, "positive control failed after negative test"
            return True, "no leak; bridge still forwards a whitelisted topic"

        run_case(harness, "non_whitelisted_topic", case_not_whitelisted)

        # ---- (e) best-effort QoS both directions --------------------------
        def case_best_effort():
            rec_from_a_be.clear()
            if not send_and_wait(pub_to_b_be, rec_from_a_be, "best-effort-A-to-B"):
                return False, "best-effort A->B not received"
            if "best-effort-A-to-B" not in rec_from_a_be.snapshot():
                return False, "best-effort A->B content mismatch"

            rec_from_b_be.clear()
            if not send_and_wait(pub_to_a_be, rec_from_b_be, "best-effort-B-to-A"):
                return False, "best-effort B->A not received"
            if "best-effort-B-to-A" not in rec_from_b_be.snapshot():
                return False, "best-effort B->A content mismatch"
            return True, "best-effort both directions"

        run_case(harness, "best_effort_qos", case_best_effort)

        if not all(b.alive() for b in bridges):
            harness.record("bridges_alive", False, "a bridge exited during the test")
        else:
            harness.record("bridges_alive", True, "both bridges still running")

        return 0 if harness.summary() else 1

    finally:
        if dom_a is not None:
            dom_a.shutdown()
        if dom_b is not None:
            dom_b.shutdown()
        for bridge in bridges:
            bridge.stop()
        shutil.rmtree(tmpdir, ignore_errors=True)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
