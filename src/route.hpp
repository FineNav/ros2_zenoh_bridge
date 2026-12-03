// Routing rules + YAML configuration loading/validation.
//
// This module owns *only* the rule structs and config parsing: no rclcpp, no
// Zenoh. egress/ingress translate these rules into ROS/Zenoh objects.
#ifndef R2R_ROUTE_HPP
#define R2R_ROUTE_HPP

#include <optional>
#include <string>
#include <vector>

#include "qos.hpp"

namespace r2r {
namespace route {

// Zenoh session settings from the top-level `zenoh:` section.
struct ZenohSettings {
  std::string mode{"peer"};                  // peer | client | router
  std::vector<std::string> listen;           // e.g. {"tcp/0.0.0.0:7447"}
  std::vector<std::string> connect;          // e.g. {"tcp/10.0.0.2:7447"}
};

// `publish[]`: local ROS topic -> Zenoh key prefix + trimmed topic name.
struct PublishRule {
  std::string ros_topic;                     // must start with '/'
  std::string ros_type;                      // pkg/msg/Type
  std::string zenoh_key_prefix{"ros2"};      // may be empty -> bare topic name
  std::optional<double> max_frequency;       // Hz; nullopt = unlimited
  QosSpec qos;
};

// `subscribe[]`: exact Zenoh key -> local ROS topic.
struct SubscribeRule {
  std::string zenoh_key;                     // exact key expression
  std::string ros_topic;                     // must start with '/'
  std::string ros_type;                      // pkg/msg/Type
  QosSpec qos;
};

struct BridgeConfig {
  ZenohSettings zenoh;
  std::string node_name{"zenoh_bridge"};
  std::vector<PublishRule> publish;
  std::vector<SubscribeRule> subscribe;
};

// Strip all leading and trailing '/' characters.
std::string trimSlashes(std::string value);

// Zenoh key for an egress rule: "{prefix}/{topic without leading /}", or just
// the trimmed topic when the prefix is empty.
std::string publishKey(const PublishRule &rule);

// Parse and validate a YAML config file. Throws std::runtime_error describing
// the offending rule/section on any invalid input. An empty `publish` and
// `subscribe` list is valid (the bridge simply forwards nothing).
BridgeConfig loadConfig(const std::string &path);

}  // namespace route
}  // namespace r2r

#endif  // R2R_ROUTE_HPP
