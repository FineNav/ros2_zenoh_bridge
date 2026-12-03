#include "route.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace r2r {
namespace route {

namespace {

[[noreturn]] void fail(const std::string &message) { throw std::runtime_error(message); }

std::string scalarOr(const YAML::Node &node, const char *key, const std::string &fallback) {
  const YAML::Node field = node[key];
  if (!field || field.IsNull()) return fallback;
  if (!field.IsScalar()) fail(std::string("'") + key + "' must be a string");
  return field.as<std::string>();
}

bool boolOr(const YAML::Node &node, const char *key, bool fallback) {
  const YAML::Node field = node[key];
  if (!field || field.IsNull()) return fallback;
  if (!field.IsScalar()) fail(std::string("'") + key + "' must be a boolean");
  return field.as<bool>();
}

int intOr(const YAML::Node &node, const char *key, int fallback) {
  const YAML::Node field = node[key];
  if (!field || field.IsNull()) return fallback;
  if (!field.IsScalar()) fail(std::string("'") + key + "' must be an integer");
  return field.as<int>();
}

std::vector<std::string> stringList(const YAML::Node &node, const char *key,
                                    const std::string &context) {
  const YAML::Node field = node[key];
  if (!field || field.IsNull()) return {};
  if (!field.IsSequence()) fail(context + ": '" + key + "' must be a list of strings");
  std::vector<std::string> out;
  out.reserve(field.size());
  for (const auto &item : field) {
    if (!item.IsScalar()) fail(context + ": '" + key + "' entries must be strings");
    out.push_back(item.as<std::string>());
  }
  return out;
}

// A ROS 2 message type is exactly "package/msg/Type" (3 non-empty components).
void validateRosType(const std::string &type, const std::string &context) {
  const auto first = type.find('/');
  if (first == std::string::npos || first == 0) {
    fail(context + ": ros_type must look like 'pkg/msg/Type', got '" + type + "'");
  }
  const auto second = type.find('/', first + 1);
  if (second == std::string::npos || second == first + 1 || second + 1 >= type.size()) {
    fail(context + ": ros_type must look like 'pkg/msg/Type', got '" + type + "'");
  }
  if (type.find('/', second + 1) != std::string::npos) {
    fail(context + ": ros_type has too many '/': '" + type + "'");
  }
  if (type.substr(first + 1, second - first - 1) != "msg") {
    fail(context + ": only topic ('msg') types are supported in M1, got '" + type + "'");
  }
}

void validateRosTopic(const std::string &topic, const std::string &context) {
  if (topic.empty() || topic.front() != '/') {
    fail(context + ": ros_topic must be an absolute ROS name starting with '/', got '" +
         topic + "'");
  }
  if (trimSlashes(topic).empty()) {
    fail(context + ": ros_topic must not be just '/'");
  }
}

QosSpec parseQos(const YAML::Node &rule, const std::string &context) {
  QosSpec qos;
  const YAML::Node node = rule["qos"];
  if (!node || node.IsNull()) return qos;
  if (!node.IsMap()) fail(context + ": 'qos' must be a mapping");
  qos.reliable = boolOr(node, "reliable", qos.reliable);
  qos.transient_local = boolOr(node, "transient_local", qos.transient_local);
  qos.depth = intOr(node, "depth", qos.depth);
  if (qos.depth < 1) fail(context + ": qos.depth must be >= 1");
  return qos;
}

std::optional<double> parseMaxFrequency(const YAML::Node &rule, const std::string &context) {
  const YAML::Node field = rule["max_frequency"];
  if (!field || field.IsNull()) return std::nullopt;  // absent or explicit null
  if (!field.IsScalar()) fail(context + ": 'max_frequency' must be a number or null");
  const double value = field.as<double>();
  if (!std::isfinite(value) || value <= 0.0) {
    fail(context + ": 'max_frequency' must be a finite number > 0 (use null for unlimited)");
  }
  return value;
}

}  // namespace

std::string trimSlashes(std::string value) {
  const auto first = value.find_first_not_of('/');
  if (first == std::string::npos) return {};
  const auto last = value.find_last_not_of('/');
  return value.substr(first, last - first + 1);
}

std::string publishKey(const PublishRule &rule) {
  const std::string topic = trimSlashes(rule.ros_topic);
  const std::string prefix = trimSlashes(rule.zenoh_key_prefix);
  return prefix.empty() ? topic : prefix + "/" + topic;
}

BridgeConfig loadConfig(const std::string &path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception &e) {
    fail("failed to load config '" + path + "': " + e.what());
  }
  if (!root || !root.IsMap()) {
    fail("config '" + path + "' must be a YAML mapping");
  }

  BridgeConfig config;

  // ---- zenoh: session settings -------------------------------------------
  const YAML::Node zenoh = root["zenoh"];
  if (zenoh && !zenoh.IsNull()) {
    if (!zenoh.IsMap()) fail("'zenoh' must be a mapping");
    config.zenoh.mode = scalarOr(zenoh, "mode", config.zenoh.mode);
    if (config.zenoh.mode != "peer" && config.zenoh.mode != "client" &&
        config.zenoh.mode != "router") {
      fail("zenoh.mode must be one of peer|client|router, got '" + config.zenoh.mode + "'");
    }
    config.zenoh.listen = stringList(zenoh, "listen", "zenoh");
    config.zenoh.connect = stringList(zenoh, "connect", "zenoh");
  }

  // ---- bridge: node name + whitelist rules -------------------------------
  const YAML::Node bridge = root["bridge"];
  if (bridge && !bridge.IsNull()) {
    if (!bridge.IsMap()) fail("'bridge' must be a mapping");
    config.node_name = scalarOr(bridge, "node_name", config.node_name);
  }
  if (config.node_name.empty()) fail("bridge.node_name must not be empty");

  const YAML::Node publish = bridge ? bridge["publish"] : YAML::Node();
  if (publish && !publish.IsNull()) {
    if (!publish.IsSequence()) fail("'bridge.publish' must be a list");
    std::set<std::string> seen_keys;
    int index = 0;
    for (const auto &node : publish) {
      const std::string context = "publish[" + std::to_string(index) + "]";
      if (!node.IsMap()) fail(context + " must be a mapping");

      PublishRule rule;
      rule.ros_topic = scalarOr(node, "ros_topic", "");
      rule.ros_type = scalarOr(node, "ros_type", "");
      rule.zenoh_key_prefix = scalarOr(node, "zenoh_key_prefix", rule.zenoh_key_prefix);
      rule.max_frequency = parseMaxFrequency(node, context);
      rule.qos = parseQos(node, context);

      validateRosTopic(rule.ros_topic, context);
      validateRosType(rule.ros_type, context);
      const std::string key = publishKey(rule);
      if (key.empty()) fail(context + ": resolved Zenoh key is empty");
      if (!seen_keys.insert(key).second) {
        fail(context + ": duplicate egress Zenoh key '" + key + "'");
      }
      config.publish.push_back(std::move(rule));
      ++index;
    }
  }

  const YAML::Node subscribe = bridge ? bridge["subscribe"] : YAML::Node();
  if (subscribe && !subscribe.IsNull()) {
    if (!subscribe.IsSequence()) fail("'bridge.subscribe' must be a list");
    std::set<std::string> seen_keys;
    int index = 0;
    for (const auto &node : subscribe) {
      const std::string context = "subscribe[" + std::to_string(index) + "]";
      if (!node.IsMap()) fail(context + " must be a mapping");

      SubscribeRule rule;
      rule.zenoh_key = scalarOr(node, "zenoh_key", "");
      rule.ros_topic = scalarOr(node, "ros_topic", "");
      rule.ros_type = scalarOr(node, "ros_type", "");
      rule.qos = parseQos(node, context);

      if (rule.zenoh_key.empty()) fail(context + ": zenoh_key must not be empty");
      // Zenoh rejects a leading '/' in key expressions; strip it defensively.
      rule.zenoh_key = trimSlashes(rule.zenoh_key);
      if (rule.zenoh_key.empty()) fail(context + ": zenoh_key must not be just '/'");
      validateRosTopic(rule.ros_topic, context);
      validateRosType(rule.ros_type, context);
      if (!seen_keys.insert(rule.zenoh_key).second) {
        fail(context + ": duplicate ingress Zenoh key '" + rule.zenoh_key + "'");
      }
      config.subscribe.push_back(std::move(rule));
      ++index;
    }
  }

  return config;
}

}  // namespace route
}  // namespace r2r
