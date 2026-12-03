// Ingress: Zenoh Subscriber --> validate/strip R2R header --> local
// rclcpp GenericPublisher.
//
// Along with egress, this is one of only two modules allowed to touch the
// rclcpp Generic* API and the Zenoh API (DESIGN §7).
#ifndef R2R_INGRESS_HPP
#define R2R_INGRESS_HPP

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

class IngressRoute {
 public:
  // `node` and `session` are owned by BridgeNode and outlive this route.
  IngressRoute(rclcpp::Node &node, zenoh::Session &session,
               const route::SubscribeRule &rule, rclcpp::Logger logger);
  ~IngressRoute();

  IngressRoute(const IngressRoute &) = delete;
  IngressRoute &operator=(const IngressRoute &) = delete;

  // Stop the Zenoh subscriber and drop the ROS publisher. Safe to call twice.
  void stop();

  const std::string &zenohKey() const { return rule_.zenoh_key; }
  const route::SubscribeRule &rule() const { return rule_; }

 private:
  void onZenohSample(const zenoh::Sample &sample);

  rclcpp::Node &node_;
  route::SubscribeRule rule_;
  rclcpp::Logger logger_;

  rclcpp::GenericPublisher::SharedPtr publisher_;
  std::optional<zenoh::Subscriber<void>> subscriber_;
  std::mutex publisher_mutex_;
  std::atomic<bool> active_{true};
  std::atomic<std::uint64_t> received_{0};
  std::atomic<std::uint64_t> dropped_{0};
};

}  // namespace r2r

#endif  // R2R_INGRESS_HPP
