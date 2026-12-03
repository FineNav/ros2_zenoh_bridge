// BridgeNode: the rclcpp::Node that owns the Zenoh session plus the egress
// and ingress route lists, and performs orchestration / reconnect.
#ifndef R2R_BRIDGE_NODE_HPP
#define R2R_BRIDGE_NODE_HPP

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <zenoh.hxx>

#include "egress.hpp"
#include "ingress.hpp"
#include "route.hpp"

namespace r2r {

class BridgeNode : public rclcpp::Node {
 public:
  BridgeNode(const route::BridgeConfig &config, const rclcpp::NodeOptions &options);
  ~BridgeNode() override;

  BridgeNode(const BridgeNode &) = delete;
  BridgeNode &operator=(const BridgeNode &) = delete;

  // Tear down the current session/routes and open a fresh one. Returns false
  // (after logging) if the new session could not be established.
  bool reconnect();

  const route::BridgeConfig &config() const { return config_; }

 private:
  // Build a zenoh::Config from the parsed `zenoh:` section.
  zenoh::Config buildZenohConfig() const;

  // Open the session and create every route. Throws on failure.
  void connectLocked();
  // Destroy routes (they own Zenoh handles) and close the session.
  void disconnectLocked();

  // Wall timer: retries the initial/reconnect attempt while no session exists.
  void retryConnect();

  route::BridgeConfig config_;

  // Guards session_ / routes_ and session (re)configuration.
  std::mutex mutex_;
  std::shared_ptr<zenoh::Session> session_;
  std::vector<std::unique_ptr<EgressRoute>> egress_;
  std::vector<std::unique_ptr<IngressRoute>> ingress_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

}  // namespace r2r

#endif  // R2R_BRIDGE_NODE_HPP
