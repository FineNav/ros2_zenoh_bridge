// Egress: local ROS topic --GenericSubscription--> R2R header + Zenoh put.
//
// Along with ingress, this is one of only two modules allowed to touch the
// rclcpp Generic* API and the Zenoh API (DESIGN §7).
#ifndef R2R_EGRESS_HPP
#define R2R_EGRESS_HPP

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <zenoh.hxx>

#include "qos.hpp"
#include "route.hpp"

namespace r2r {

class EgressRoute {
 public:
  // `node` and `session` are owned by BridgeNode and outlive this route.
  EgressRoute(rclcpp::Node &node, zenoh::Session &session,
              const route::PublishRule &rule, rclcpp::Logger logger);
  ~EgressRoute();

  EgressRoute(const EgressRoute &) = delete;
  EgressRoute &operator=(const EgressRoute &) = delete;

  // Stop the ROS subscription and drop the Zenoh publisher. Safe to call more
  // than once; the destructor calls it.
  void stop();

  const std::string &zenohKey() const { return zenoh_key_; }
  const route::PublishRule &rule() const { return rule_; }

 private:
  void onRosMessage(const std::shared_ptr<const rclcpp::SerializedMessage> &message);

  rclcpp::Node &node_;
  route::PublishRule rule_;
  std::string zenoh_key_;
  rclcpp::Logger logger_;

  // Zenoh handles are move-only and must be released before the session closes.
  std::optional<zenoh::Publisher> publisher_;
  rclcpp::GenericSubscription::SharedPtr subscription_;

  Throttle throttle_;
  std::mutex throttle_mutex_;
  std::mutex publisher_mutex_;
  std::atomic<bool> active_{true};
  std::atomic<std::uint64_t> sent_{0};
  std::atomic<std::uint64_t> dropped_{0};
};

}  // namespace r2r

#endif  // R2R_EGRESS_HPP
