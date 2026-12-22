#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace dual_franka_gello {

using Json = nlohmann::json;
using Joints = std::array<double, 7>;
using Transform = std::array<double, 16>;

template <typename T, std::size_t Capacity>
class SpscQueue {
 public:
  bool push(const T& value) noexcept {
    const auto head = head_.load(std::memory_order_relaxed);
    const auto next = (head + 1) % Capacity;
    if (next == tail_.load(std::memory_order_acquire)) {
      return false;
    }
    slots_[head] = value;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(T& value) noexcept {
    const auto tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    value = slots_[tail];
    tail_.store((tail + 1) % Capacity, std::memory_order_release);
    return true;
  }

 private:
  std::array<T, Capacity> slots_{};
  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
};

enum class CommandMode { kTrack, kHome, kHomeOpen, kHold };

struct Command {
  Joints target{};
  double gripper_width{};
  double received_s{};
  std::uint64_t sequence{};
  std::uint64_t pair_sequence{};
  CommandMode mode{CommandMode::kHold};
};

struct State {
  Joints q{};
  Joints dq{};
  Joints q_reference{};
  Joints tau_command{};
  Transform O_T_EE{};
  double timestamp_s{};
  std::uint64_t sequence{};
};

struct ControllerConfig {
  Joints lower{};
  Joints upper{};
  Joints max_velocity{};
  Joints max_acceleration{};
  Joints kp{};
  Joints kd{};
  Joints max_torque{};
  double command_timeout_s{0.25};
  double max_reference_lead_rad{0.0};
  double velocity_feedforward{1.0};
  double target_filter_alpha{1.0};
  // Zero preserves the original RoboLab path. Positive values reserve an inner stop margin.
  double boundary_margin_rad{0.0};

  static ControllerConfig from_json(const Json& root) {
    ControllerConfig out;
    const auto& control = root.at("control");
    out.lower = read_joints(control, "joint_lower");
    out.upper = read_joints(control, "joint_upper");
    out.max_velocity = read_positive_joints(control, "max_velocity");
    out.max_acceleration = read_positive_joints(control, "max_acceleration");
    out.kp = read_positive_joints(control, "kp");
    out.kd = read_positive_joints(control, "kd");
    out.max_torque = read_positive_joints(control, "max_torque");
    out.command_timeout_s = positive(control.at("command_timeout_s"), "command_timeout_s");
    out.max_reference_lead_rad =
        control.at("max_reference_lead_rad").get<double>();
    out.velocity_feedforward = control.value("velocity_feedforward", 1.0);
    out.target_filter_alpha = control.value("target_filter_alpha", 1.0);
    out.boundary_margin_rad = control.value("boundary_margin_rad", 0.0);
    if (!std::isfinite(out.boundary_margin_rad) || out.boundary_margin_rad < 0.0)
      throw std::invalid_argument("boundary_margin_rad must be finite and nonnegative");
    if (out.command_timeout_s > 1.0) {
      throw std::invalid_argument("command_timeout_s must be <= 1.0");
    }
    if (!std::isfinite(out.max_reference_lead_rad) || out.max_reference_lead_rad < 0.0 ||
        out.max_reference_lead_rad > 0.3) {
      throw std::invalid_argument("max_reference_lead_rad must be in [0, 0.3]; zero disables it");
    }
    if (!std::isfinite(out.velocity_feedforward) || out.velocity_feedforward < 0.0 ||
        out.velocity_feedforward > 1.0) {
      throw std::invalid_argument("velocity_feedforward must be in [0, 1]");
    }
    if (!std::isfinite(out.target_filter_alpha) || out.target_filter_alpha <= 0.0 ||
        out.target_filter_alpha > 1.0) {
      throw std::invalid_argument("target_filter_alpha must be in (0, 1]");
    }
    for (std::size_t i = 0; i < 7; ++i) {
      if (!std::isfinite(out.lower[i]) || !std::isfinite(out.upper[i]) ||
          out.lower[i] >= out.upper[i] ||
          2.0 * out.boundary_margin_rad >= out.upper[i] - out.lower[i]) {
        throw std::invalid_argument("invalid joint limits");
      }
    }
    return out;
  }

  void check_target(const Joints& target) const {
    for (std::size_t i = 0; i < 7; ++i) {
      if (!std::isfinite(target[i]) || target[i] < lower[i] || target[i] > upper[i]) {
        throw std::invalid_argument("joint target outside configured limits");
      }
    }
  }

 private:
  static double positive(const Json& value, const char* name) {
    const double result = value.get<double>();
    if (!std::isfinite(result) || result <= 0.0) {
      throw std::invalid_argument(std::string(name) + " must be positive and finite");
    }
    return result;
  }

  static Joints read_joints(const Json& value, const char* name) {
    const auto& array = value.at(name);
    if (!array.is_array() || array.size() != 7) {
      throw std::invalid_argument(std::string(name) + " must contain seven values");
    }
    return array.get<Joints>();
  }

  static Joints read_positive_joints(const Json& value, const char* name) {
    auto result = read_joints(value, name);
    for (const double entry : result) {
      if (!std::isfinite(entry) || entry <= 0.0) {
        throw std::invalid_argument(std::string(name) + " must be positive and finite");
      }
    }
    return result;
  }
};

// RoboLab-style joint-space torque follower. It deliberately advances once per
// libfranka callback instead of replaying missed cycles.
class TorqueFollower {
 public:
  TorqueFollower(const ControllerConfig& config, const Joints& initial)
      : config_(config), target_(initial), filtered_(initial), reference_(initial), measured_(initial) {
    config_.check_target(initial);
  }

  void synchronize(const Joints& q, const Joints& dq) noexcept {
    measured_ = q;
    measured_velocity_ = dq;
  }

  void target(const Joints& target, bool home = false) {
    config_.check_target(target);
    if (stopping_) {
      return;
    }
    if (holding_) {
      filtered_ = measured_;
    }
    target_ = target;
    home_ = home;
    holding_ = false;
  }

  void hold() noexcept {
    if (stopping_) {
      return;
    }
    holding_ = true;
    target_ = filtered_ = reference_;
    reference_velocity_.fill(0.0);
    feedforward_velocity_.fill(0.0);
  }

  void stop() noexcept {
    if (!stopping_) {
      hold();
      stopping_ = true;
    }
  }

  bool update() {
    reference_velocity_.fill(0.0);
    if (!holding_ && !stopping_) {
      for (std::size_t i = 0; i < 7; ++i) {
        filtered_[i] = config_.target_filter_alpha * target_[i] +
                       (1.0 - config_.target_filter_alpha) * filtered_[i];
        double pursuit = (home_ || config_.max_reference_lead_rad == 0.0)
                                   ? filtered_[i] : std::clamp(filtered_[i],
                                          measured_[i] - config_.max_reference_lead_rad,
                                          measured_[i] + config_.max_reference_lead_rad);
        const double speed = home_ ? std::min(0.5, config_.max_velocity[i])
                                   : config_.max_velocity[i];
        double negative_speed = speed, positive_speed = speed;
        if (config_.boundary_margin_rad > 0.0) {
          pursuit = std::clamp(pursuit, config_.lower[i] + config_.boundary_margin_rad,
                                       config_.upper[i] - config_.boundary_margin_rad);
          // Both measured and reference position must have room to advance.
          // Directional bounds leave motion away from a nearby boundary available.
          negative_speed = std::min(speed, lower_speed(i, std::min(reference_[i], measured_[i])));
          positive_speed = std::min(speed, upper_speed(i, std::max(reference_[i], measured_[i])));
        }
        const double delta = std::clamp(pursuit - reference_[i],
                                        -negative_speed * 0.001, positive_speed * 0.001);
        reference_[i] += delta;
        reference_velocity_[i] = delta / 0.001;
      }
    }
    for (std::size_t i = 0; i < 7; ++i) {
      if (holding_ || stopping_ || home_) {
        feedforward_velocity_[i] = 0.0;
      } else {
        const double change = config_.max_acceleration[i] * 0.001;
        feedforward_velocity_[i] +=
            std::clamp(reference_velocity_[i] - feedforward_velocity_[i], -change, change);
        if (config_.boundary_margin_rad > 0.0) {
          // The old acceleration ramp must not retain outward feedforward after
          // the available stopping distance has shrunk. This cap takes precedence.
          feedforward_velocity_[i] = std::clamp(feedforward_velocity_[i],
              -lower_speed(i, std::min(reference_[i], measured_[i])),
               upper_speed(i, std::max(reference_[i], measured_[i])));
        }
      }
    }
    config_.check_target(reference_);
    if (!stopping_) {
      return false;
    }
    ++stop_cycles_;
    return stop_cycles_ >= 1000 || settled();
  }

  Joints torques() const noexcept {
    Joints result{};
    for (std::size_t i = 0; i < 7; ++i) {
      // RoboLab home retains its original PD gains and disables velocity feedforward.
      constexpr Joints home_kp{120, 120, 120, 120, 120, 150, 60};
      double value = (home_ ? home_kp[i] : config_.kp[i]) *
                              (reference_[i] - measured_[i]) +
                           (home_ ? 20.0 : config_.kd[i]) *
                               (config_.velocity_feedforward * feedforward_velocity_[i] -
                                measured_velocity_[i]);
      if (config_.boundary_margin_rad > 0.0) {
        // PD equals kd * (effective desired velocity - measured velocity).
        // Limit the combined position-error and feedforward drive, otherwise a
        // stored reference error can defeat the reference-speed slowdown.
        // Do not clamp this envelope to max_velocity: that would impose a new
        // global PD speed limit. sqrt(2*a*d) grows continuously away from the edge.
        const double damping = home_ ? 20.0 : config_.kd[i];
        value = std::clamp(value,
            damping * (-lower_speed(i, measured_[i]) - measured_velocity_[i]),
            damping * ( upper_speed(i, measured_[i]) - measured_velocity_[i]));
      }
      result[i] = std::clamp(value, -config_.max_torque[i], config_.max_torque[i]);
    }
    return result;
  }

  bool hold_ready() const noexcept { return holding_ && !stopping_ && settled(); }
  bool stopping() const noexcept { return stopping_; }
  const Joints& reference() const noexcept { return reference_; }
  const Joints& target() const noexcept { return target_; }
  const Joints& measured() const noexcept { return measured_; }
  const Joints& measured_velocity() const noexcept { return measured_velocity_; }
  const Joints& reference_velocity() const noexcept { return reference_velocity_; }
  const Joints& feedforward_velocity() const noexcept { return feedforward_velocity_; }

 private:
  double lower_speed(std::size_t joint, double q) const noexcept {
    const double distance = q - config_.lower[joint] - config_.boundary_margin_rad;
    return std::sqrt(2.0 * config_.max_acceleration[joint] * std::max(0.0, distance));
  }
  double upper_speed(std::size_t joint, double q) const noexcept {
    const double distance = config_.upper[joint] - config_.boundary_margin_rad - q;
    return std::sqrt(2.0 * config_.max_acceleration[joint] * std::max(0.0, distance));
  }
  bool settled() const noexcept {
    return std::all_of(measured_velocity_.begin(), measured_velocity_.end(),
                       [](double value) { return std::abs(value) <= 0.01; });
  }

  const ControllerConfig& config_;
  Joints target_{};
  Joints filtered_{};
  Joints reference_{};
  Joints measured_{};
  Joints measured_velocity_{};
  Joints reference_velocity_{};
  Joints feedforward_velocity_{};
  bool home_{false};
  bool holding_{true};
  bool stopping_{false};
  std::uint64_t stop_cycles_{0};
};

}  // namespace dual_franka_gello
