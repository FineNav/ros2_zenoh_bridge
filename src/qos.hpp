// Pure QoS description + frequency throttle.
//
// No ROS and no Zenoh types live here. `qos.hpp` only carries the *semantic*
// QoS settings parsed from configuration and an average-rate throttle. The
// ROS-specific rclcpp::QoS construction happens in egress/ingress, keeping this
// module unit-testable with a plain C++17 compiler.
#ifndef R2R_QOS_HPP
#define R2R_QOS_HPP

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>

namespace r2r {

// Mirrors the subset of DDS QoS the bridge maps (DESIGN §5.4).
struct QosSpec {
  bool reliable{true};         // true -> RELIABLE, false -> BEST_EFFORT
  bool transient_local{false}; // true -> TRANSIENT_LOCAL, false -> VOLATILE
  int depth{10};               // KEEP_LAST depth, always >= 1
};

// Average-frequency gate (DESIGN §5.5).
//
// Matches the reference semantics: with a configured limit, a sample is
// admitted only when (sent + 1) / elapsed <= limit. The window resets once the
// elapsed time exceeds max(1/limit, 1s). A nullopt limit means unlimited.
class Throttle {
 public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit Throttle(std::optional<double> max_hz, TimePoint start = Clock::now())
      : limit_(max_hz), start_(start) {}

  // True when this sample may be forwarded.
  bool allow(TimePoint now) {
    if (!limit_.has_value() || !(*limit_ > 0.0)) {
      return true;
    }
    const double limit = *limit_;
    const double elapsed = std::chrono::duration<double>(now - start_).count();

    const bool admitted = elapsed > 0.0 &&
                          (static_cast<double>(sent_) + 1.0) / elapsed <= limit;
    if (admitted) {
      ++sent_;
    }

    // Forget history once we are past one (possibly one-second) window.
    const double period = std::max(1.0 / limit, 1.0);
    if (elapsed > period) {
      start_ = now;
      sent_ = 0;
    }
    return admitted;
  }

  bool unlimited() const { return !limit_.has_value() || !(*limit_ > 0.0); }
  std::optional<double> limit() const { return limit_; }
  TimePoint startTime() const { return start_; }

 private:
  std::optional<double> limit_;
  TimePoint start_;
  std::uint64_t sent_{0};
};

}  // namespace r2r

#endif  // R2R_QOS_HPP
