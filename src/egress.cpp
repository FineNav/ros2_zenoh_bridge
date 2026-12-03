#include "egress.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <utility>
#include <vector>

#include "wire.hpp"

namespace r2r {

namespace {

// Translate the pure QoS description into rclcpp QoS.
rclcpp::QoS makeRosQos(const QosSpec &spec) {
  rclcpp::QoS qos(rclcpp::KeepLast(static_cast<std::size_t>(std::max(1, spec.depth))));
  qos.reliability(spec.reliable ? rclcpp::ReliabilityPolicy::Reliable
                                : rclcpp::ReliabilityPolicy::BestEffort);
  qos.durability(spec.transient_local ? rclcpp::DurabilityPolicy::TransientLocal
                                      : rclcpp::DurabilityPolicy::Volatile);
  return qos;
}

}  // namespace

EgressRoute::EgressRoute(rclcpp::Node &node, zenoh::Session &session,
                         const route::PublishRule &rule, rclcpp::Logger logger)
    : node_(node),
      rule_(rule),
      zenoh_key_(route::publishKey(rule)),
      logger_(std::move(logger)),
      throttle_(rule.max_frequency) {
  auto options = zenoh::Session::PublisherOptions::create_default();
  publisher_.emplace(session.declare_publisher(zenoh::KeyExpr(zenoh_key_), std::move(options)));

  const auto qos = makeRosQos(rule_.qos);
  // GenericSubscription delivers the raw serialized CDR: no codegen, no decode.
  subscription_ = node_.create_generic_subscription(
      rule_.ros_topic, rule_.ros_type, qos,
      [this](std::shared_ptr<rclcpp::SerializedMessage> message) {
        onRosMessage(std::move(message));
      });

  const std::string throttle_note =
      rule_.max_frequency
          ? ", max_frequency=" + std::to_string(*rule_.max_frequency) + "Hz"
          : ", max_frequency=unlimited";
  RCLCPP_INFO(logger_, "egress: %s (%s) -> %s [reliable=%s, transient_local=%s, depth=%d%s]",
              rule_.ros_topic.c_str(), rule_.ros_type.c_str(), zenoh_key_.c_str(),
              rule_.qos.reliable ? "true" : "false",
              rule_.qos.transient_local ? "true" : "false", rule_.qos.depth,
              throttle_note.c_str());
}

EgressRoute::~EgressRoute() { stop(); }

void EgressRoute::stop() {
  if (!active_.exchange(false)) {
    return;
  }
  subscription_.reset();
  {
    // Release the Zenoh handle while the session is still alive.
    std::lock_guard<std::mutex> lock(publisher_mutex_);
    publisher_.reset();
  }
}

void EgressRoute::onRosMessage(
    const std::shared_ptr<const rclcpp::SerializedMessage> &message) {
  if (!active_.load(std::memory_order_acquire) || !message) {
    return;
  }

  const auto &serialized = message->get_rcl_serialized_message();
  if (serialized.buffer == nullptr || serialized.buffer_length < wire::kMinCdrSize) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *node_.get_clock(), 5000,
                         "egress %s: dropping malformed CDR (%zu bytes)",
                         zenoh_key_.c_str(), serialized.buffer_length);
    return;
  }

  // Average-frequency gate (DESIGN §5.5).
  {
    std::lock_guard<std::mutex> lock(throttle_mutex_);
    if (!throttle_.allow(Throttle::Clock::now())) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
  }

  std::vector<std::uint8_t> payload;
  try {
    payload = wire::encode(rule_.ros_type, serialized.buffer, serialized.buffer_length);
  } catch (const std::exception &e) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *node_.get_clock(), 5000,
                         "egress %s: failed to encode R2R payload: %s",
                         zenoh_key_.c_str(), e.what());
    return;
  }

  try {
    auto put_options = zenoh::Publisher::PutOptions::create_default();
    put_options.encoding = zenoh::Encoding::Predefined::application_octet_stream();
    zenoh::Bytes bytes(std::move(payload));

    std::lock_guard<std::mutex> lock(publisher_mutex_);
    if (!active_.load(std::memory_order_acquire) || !publisher_) {
      return;
    }
    publisher_->put(std::move(bytes), std::move(put_options));
    sent_.fetch_add(1, std::memory_order_relaxed);
  } catch (const std::exception &e) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *node_.get_clock(), 5000,
                         "egress %s: Zenoh put failed: %s",
                         zenoh_key_.c_str(), e.what());
  }
}

}  // namespace r2r
