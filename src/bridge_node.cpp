#include "bridge_node.hpp"

#include <chrono>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace r2r {

namespace {

// Minimal JSON string quoting for the values handed to Zenoh's JSON5 config
// parser. Endpoint/mode strings are simple, but escape quotes/backslashes so a
// weird user value cannot corrupt the config document.
std::string jsonQuote(const std::string &value) {
  std::string out;
  out.reserve(value.size() + 2);
  out.push_back('"');
  for (const char ch : value) {
    if (ch == '"' || ch == '\\') out.push_back('\\');
    out.push_back(ch);
  }
  out.push_back('"');
  return out;
}

std::string jsonStringArray(const std::vector<std::string> &values) {
  std::string out = "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i != 0) out.push_back(',');
    out += jsonQuote(values[i]);
  }
  out.push_back(']');
  return out;
}

}  // namespace

BridgeNode::BridgeNode(const route::BridgeConfig &config,
                       const rclcpp::NodeOptions &options)
    : rclcpp::Node(config.node_name, options), config_(config) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      connectLocked();
    } catch (const std::exception &e) {
      // Do not abort the process: the retry timer will keep trying so a
      // Zenoh peer that comes up later can still be joined.
      RCLCPP_ERROR(get_logger(),
                   "Zenoh session initialisation failed: %s (retrying every 5s)",
                   e.what());
    }
  }
  retry_timer_ = create_wall_timer(std::chrono::seconds(5), [this] { retryConnect(); });
}

BridgeNode::~BridgeNode() {
  if (retry_timer_) {
    retry_timer_->cancel();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  disconnectLocked();
}

zenoh::Config BridgeNode::buildZenohConfig() const {
  zenoh::Config config = zenoh::Config::create_default();
  const auto insert = [&config](const std::string &key, const std::string &json5) {
    try {
      config.insert_json5(key, json5);
    } catch (const std::exception &e) {
      throw std::runtime_error("Zenoh config '" + key + "' rejected: " + e.what());
    }
  };

  insert("mode", jsonQuote(config_.zenoh.mode));
  if (!config_.zenoh.listen.empty()) {
    insert("listen/endpoints", jsonStringArray(config_.zenoh.listen));
  }
  if (!config_.zenoh.connect.empty()) {
    insert("connect/endpoints", jsonStringArray(config_.zenoh.connect));
  }
  return config;
}

void BridgeNode::connectLocked() {
  if (session_) {
    return;
  }

  auto config = buildZenohConfig();
  auto session = std::make_shared<zenoh::Session>(std::move(config));

  // Build routes before publishing the session. If any route fails, the
  // temporaries are destroyed while `session` (and its Zenoh handles) is still
  // alive, then the exception propagates to the caller.
  std::vector<std::unique_ptr<EgressRoute>> egress;
  std::vector<std::unique_ptr<IngressRoute>> ingress;
  try {
    egress.reserve(config_.publish.size());
    for (const auto &rule : config_.publish) {
      egress.push_back(std::make_unique<EgressRoute>(*this, *session, rule, get_logger()));
    }
    ingress.reserve(config_.subscribe.size());
    for (const auto &rule : config_.subscribe) {
      ingress.push_back(std::make_unique<IngressRoute>(*this, *session, rule, get_logger()));
    }
  } catch (...) {
    ingress.clear();
    egress.clear();
    throw;
  }

  session_ = std::move(session);
  egress_ = std::move(egress);
  ingress_ = std::move(ingress);

  RCLCPP_INFO(get_logger(), "Zenoh session open (mode=%s, %zu egress, %zu ingress)",
              config_.zenoh.mode.c_str(), egress_.size(), ingress_.size());
}

void BridgeNode::disconnectLocked() {
  // Routes own ROS subscriptions and Zenoh publishers/subscribers; drop them
  // before closing the session so no callback outlives the handles.
  egress_.clear();
  ingress_.clear();

  if (session_) {
    try {
      zenoh::ZResult result;
      session_->close(zenoh::Session::SessionCloseOptions::create_default(), &result);
    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "Zenoh session close raised: %s", e.what());
    }
    session_.reset();
  }
}

void BridgeNode::retryConnect() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (session_) {
    return;
  }
  try {
    connectLocked();
  } catch (const std::exception &e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "Zenoh session still unavailable: %s", e.what());
  }
}

bool BridgeNode::reconnect() {
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    disconnectLocked();
    connectLocked();
    return true;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Zenoh reconnect failed: %s", e.what());
    disconnectLocked();
    return false;
  }
}

}  // namespace r2r
