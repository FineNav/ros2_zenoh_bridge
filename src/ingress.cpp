#include "ingress.hpp"

#include <algorithm>
#include <cstring>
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

IngressRoute::IngressRoute(rclcpp::Node &node, zenoh::Session &session,
                           const route::SubscribeRule &rule, rclcpp::Logger logger)
    : node_(node), rule_(rule), logger_(std::move(logger)) {
  publisher_ = node_.create_generic_publisher(rule_.ros_topic, rule_.ros_type,
                                              makeRosQos(rule_.qos));

  // Exact key expression, as configured (DESIGN §5.2).
  subscriber_.emplace(session.declare_subscriber(
      zenoh::KeyExpr(rule_.zenoh_key),
      [this](const zenoh::Sample &sample) { onZenohSample(sample); },
      zenoh::closures::none));

  RCLCPP_INFO(logger_, "ingress: %s -> %s (%s) [reliable=%s, transient_local=%s, depth=%d]",
              rule_.zenoh_key.c_str(), rule_.ros_topic.c_str(), rule_.ros_type.c_str(),
              rule_.qos.reliable ? "true" : "false",
              rule_.qos.transient_local ? "true" : "false", rule_.qos.depth);
}

IngressRoute::~IngressRoute() { stop(); }

void IngressRoute::stop() {
  if (!active_.exchange(false)) {
    return;
  }
  subscriber_.reset();
  std::lock_guard<std::mutex> lock(publisher_mutex_);
  publisher_.reset();
}

void IngressRoute::onZenohSample(const zenoh::Sample &sample) {
  if (!active_.load(std::memory_order_acquire)) {
    return;
  }

  const std::vector<std::uint8_t> raw = sample.get_payload().as_vector();

  const std::uint8_t *cdr = nullptr;
  std::size_t cdr_size = 0;
  wire::DecodeError error = wire::DecodeError::None;
  if (!wire::decode(raw, rule_.ros_type, &cdr, &cdr_size, &error)) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *node_.get_clock(), 5000,
                         "ingress %s: rejected payload: %s", rule_.zenoh_key.c_str(),
                         wire::toString(error));
    return;
  }

  try {
    // Copy the validated CDR body into an rclcpp serialized message; the
    // GenericPublisher forwards the bytes unchanged (zero transcode).
    rclcpp::SerializedMessage message(cdr_size);
    auto &serialized = message.get_rcl_serialized_message();
    std::memcpy(serialized.buffer, cdr, cdr_size);
    serialized.buffer_length = cdr_size;

    std::lock_guard<std::mutex> lock(publisher_mutex_);
    if (!active_.load(std::memory_order_acquire) || !publisher_) {
      return;
    }
    publisher_->publish(message);
    received_.fetch_add(1, std::memory_order_relaxed);
  } catch (const std::exception &e) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    RCLCPP_WARN_THROTTLE(logger_, *node_.get_clock(), 5000,
                         "ingress %s: ROS publish failed: %s",
                         rule_.zenoh_key.c_str(), e.what());
  }
}

}  // namespace r2r
