#include "control_core.hpp"
#include "callback_trace.hpp"

#include <franka/control_types.h>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/robot.h>

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <system_error>
#include <thread>
#include <unistd.h>

using dual_franka_gello::Command;
using dual_franka_gello::CommandMode;
using dual_franka_gello::ControllerConfig;
using dual_franka_gello::Joints;
using dual_franka_gello::Json;
using dual_franka_gello::SpscQueue;
using dual_franka_gello::State;
using dual_franka_gello::TorqueFollower;

namespace {

volatile std::sig_atomic_t g_interrupted = 0;

void on_signal(int) { g_interrupted = 1; }

double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

template <std::size_t Size>
std::array<double, Size> read_array(const Json& object, const char* name) {
  const auto& value = object.at(name);
  if (!value.is_array() || value.size() != Size) {
    throw std::invalid_argument(std::string(name) + " must contain " + std::to_string(Size) +
                                " values");
  }
  const auto result = value.get<std::array<double, Size>>();
  for (const double entry : result) {
    if (!std::isfinite(entry)) {
      throw std::invalid_argument(std::string(name) + " contains a non-finite value");
    }
  }
  return result;
}

struct HandConfig {
  double max_width{};
  double speed{};
  double force{};
  double epsilon_inner{};
  double epsilon_outer{};
  double deadband{};
  double close_width{};
  bool use_grasp{};
  double retarget_tolerance{0.002};

  static HandConfig from_json(const Json& root) {
    const auto& value = root.at("hand");
    HandConfig out;
    out.max_width = value.at("max_width").get<double>();
    out.speed = value.at("speed").get<double>();
    out.force = value.at("force").get<double>();
    out.epsilon_inner = value.at("epsilon_inner").get<double>();
    out.epsilon_outer = value.at("epsilon_outer").get<double>();
    out.deadband = value.at("command_deadband").get<double>();
    out.close_width = value.at("close_width").get<double>();
    out.retarget_tolerance = value.value("retarget_tolerance", 0.002);
    out.use_grasp = value.value("close_mode", std::string("grasp")) == "grasp";
    for (const auto& [name, entry] :
         std::array<std::pair<const char*, double>, 6>{{{"max_width", out.max_width},
                                                        {"speed", out.speed},
                                                        {"force", out.force},
                                                        {"epsilon_inner", out.epsilon_inner},
                                                        {"epsilon_outer", out.epsilon_outer},
                                                        {"command_deadband", out.deadband}}}) {
      if (!std::isfinite(entry) || entry <= 0.0) {
        throw std::invalid_argument(std::string("hand.") + name + " must be positive");
      }
    }
    if (!std::isfinite(out.close_width) || out.close_width < 0.0 ||
        out.close_width > out.max_width) {
      throw std::invalid_argument("hand.close_width is outside [0, max_width]");
    }
    if (!std::isfinite(out.retarget_tolerance) || out.retarget_tolerance < 0.0 ||
        out.retarget_tolerance > out.max_width) {
      throw std::invalid_argument("hand.retarget_tolerance must be in [0, max_width]");
    }
    const auto mode = value.value("close_mode", std::string("grasp"));
    if (mode != "grasp" && mode != "move") {
      throw std::invalid_argument("hand.close_mode must be grasp or move");
    }
    return out;
  }
};

struct RuntimeConfig {
  Json raw;
  ControllerConfig control;
  HandConfig hand;
  std::array<double, 7> collision_torque{};
  std::array<double, 6> collision_force{};
  std::array<double, 7> joint_impedance{};
  double load_mass{};
  std::array<double, 3> load_center{};
  std::array<double, 9> load_inertia{};
  Joints mock_initial_q{};
  std::uint64_t max_state_sequence_lag{50};
  bool hardware_verified{false};
  bool automatic_error_recovery{false};
  int control_cpu{-1};
  int realtime_priority{0};

  explicit RuntimeConfig(Json value)
      : raw(std::move(value)), control(ControllerConfig::from_json(raw)),
        hand(HandConfig::from_json(raw)) {
    collision_torque = read_array<7>(raw.at("robot"), "collision_torque");
    collision_force = read_array<6>(raw.at("robot"), "collision_force");
    joint_impedance = read_array<7>(raw.at("robot"), "joint_impedance");
    load_mass = raw.at("robot").at("load_mass").get<double>();
    load_center = read_array<3>(raw.at("robot"), "load_center");
    load_inertia = read_array<9>(raw.at("robot"), "load_inertia");
    mock_initial_q = read_array<7>(raw, "mock_initial_q");
    max_state_sequence_lag = raw.value("max_state_sequence_lag", 50U);
    hardware_verified = raw.value("hardware_verified", false);
    automatic_error_recovery = raw.value("automatic_error_recovery", false);
    const auto& realtime = raw.at("realtime");
    control_cpu = realtime.value("control_cpu", -1);
    realtime_priority = realtime.value("priority", 0);
    if (!std::isfinite(load_mass) || load_mass < 0.0) {
      throw std::invalid_argument("robot.load_mass must be finite and non-negative");
    }
    if (max_state_sequence_lag == 0 || max_state_sequence_lag > 1000) {
      throw std::invalid_argument("max_state_sequence_lag must be in [1, 1000]");
    }
    if (control_cpu < -1 || realtime_priority < 0 || realtime_priority > 99) {
      throw std::invalid_argument("invalid realtime CPU or priority");
    }
    control.check_target(mock_initial_q);
  }
};

enum FaultCode : int {
  kNoFault = 0,
  kCommandTimeout = 1,
  kControlFailure = 2,
  kHandFailure = 3,
  kStateQueueOverflow = 4,
};

const char* fault_text(int code) {
  switch (code) {
    case kNoFault:
      return "none";
    case kCommandTimeout:
      return "command timeout; restart the daemon for a new session";
    case kControlFailure:
      return "libfranka/control failure; restart the daemon";
    case kHandFailure:
      return "Franka Hand operation or feedback failed";
    case kStateQueueOverflow:
      return "state consumer stalled";
    default:
      return "unknown fault";
  }
}

struct Shared {
  std::unique_ptr<dual_franka_gello::CallbackTrace<4096>> callback_trace;
  std::atomic<int> control_tid{0};
  std::atomic<int> command_mode{static_cast<int>(CommandMode::kHold)};
  SpscQueue<Command, 16> commands;
  SpscQueue<State, 4096> states;
  std::atomic<bool> stop{false};
  std::atomic<bool> stopped{false};
  std::atomic<bool> ready{false};
  std::atomic<bool> armed{false};
  std::atomic<bool> holding{true};
  std::atomic<bool> arm_hold_ready{false};
  std::atomic<int> fault{kNoFault};
  std::atomic<std::uint64_t> applied_sequence{0};
  std::atomic<std::uint64_t> applied_pair_sequence{0};
  std::atomic<std::uint64_t> hand_sequence{0};
  std::atomic<std::uint64_t> hand_stop_epoch{0};
  std::atomic<std::uint64_t> hand_stop_ack{0};
  std::atomic<double> hand_target_width{0.0};
  std::atomic<double> hand_width{0.0};
  std::atomic<double> hand_max_width{0.0};
  std::atomic<double> hand_state_time{0.0};
  std::atomic<double> hand_dispatch_time{0.0};
  std::atomic<bool> hand_is_grasped{false};
  std::atomic<bool> hand_hold{true};
  std::atomic<std::uint64_t> callback_count{0};
  std::atomic<std::uint64_t> callback_gap_count{0};
  std::atomic<double> max_callback_gap_s{0.0};
  std::atomic<double> command_success_rate{0.0};
  // Host timing is distinct from the robot-reported period above.
  std::atomic<double> last_callback_enter_s{0.0};
  std::atomic<double> max_host_callback_gap_s{0.0};
  std::atomic<double> max_callback_work_s{0.0};
  std::atomic<double> control_exception_s{0.0};
};

bool hold_ready(const Shared& shared) {
  return shared.holding.load() && shared.arm_hold_ready.load() && shared.hand_hold.load() &&
         shared.hand_stop_ack.load() >= shared.hand_stop_epoch.load();
}

class HandBackend {
 public:
  virtual ~HandBackend() = default;
  virtual void set_target(double width) = 0;
  virtual void hold() = 0;
  virtual void shutdown() noexcept = 0;
  virtual bool hold_ready() const noexcept = 0;
  virtual bool faulted() const noexcept = 0;
  virtual double width() const noexcept = 0;
  virtual double max_width() const noexcept = 0;
  virtual bool is_grasped() const noexcept = 0;
  virtual double state_time() const noexcept = 0;
};

// Driver injection lets the actual threaded Hand implementation run in offline tests.
template <typename Gripper>
class RealHandImpl final : public HandBackend {
 public:
  RealHandImpl(const std::string& robot_ip, HandConfig config)
      : config_(config), gripper_(robot_ip), requested_width_(config.max_width) {
    const auto initial = gripper_.readOnce();
    width_ = initial.width;
    max_width_ = initial.max_width;
    is_grasped_ = initial.is_grasped;
    state_time_ = now_s();
    if (!std::isfinite(initial.max_width) || initial.max_width <= 0.0 ||
        initial.max_width + 0.002 < config_.max_width) {
      throw std::runtime_error(
          "Franka Hand max_width is invalid or smaller than the configured width; home it explicitly");
    }
    state_thread_ = std::thread([this] {
      pthread_setname_np(pthread_self(), "dfg-hand-read");
      state_loop();
    });
    command_thread_ = std::thread([this] {
      pthread_setname_np(pthread_self(), "dfg-hand-exec");
      command_loop();
    });
    scheduler_thread_ = std::thread([this] {
      pthread_setname_np(pthread_self(), "dfg-hand-sched");
      scheduler_loop();
    });
  }

  ~RealHandImpl() override { shutdown(); }

  // Producers only publish intent. Device calls belong to the scheduler/executor.
  void set_target(double width) override {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (shutdown_ || faulted_) return;
    width = std::clamp(width, 0.0, config_.max_width);
    // Use the existing 1 mm deadband as the closed-position tolerance. Tiny
    // positive GELLO readings must not alternate move(near zero) and grasp(0).
    if (config_.use_grasp && width <= config_.close_width + config_.deadband) {
      width = config_.close_width;
    }
    const bool changed = holding_ || width != requested_width_;
    if (changed) {
      requested_width_ = width;
      requested_at_ = now_s();
      ++request_generation_;
    }
    holding_ = false;
    if (changed && command_active_ && command_entered_ && !stop_pending_ &&
        can_finish_retracted_target()) {
      deferred_request_generation_ = request_generation_;
      ++timing_.deferred_retractions;
    }
    if (changed) wake_scheduler_locked();
    if (command_active_ && needs_cancel()) {
      if (cancel_requested_at_ == 0.0) cancel_requested_at_ = now_s();
    } else if (!stop_pending_) {
      cancel_requested_at_ = 0.0;
    }
  }

  void hold() override {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (!holding_) {
      holding_ = true;
      stop_pending_ = true;
      if (cancel_requested_at_ == 0.0) cancel_requested_at_ = now_s();
      last_target_valid_ = false;
      wake_scheduler_locked();
    }
  }

  void shutdown() noexcept override {
    if (shutdown_.exchange(true)) return;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      holding_ = true;
      stop_pending_ = true;
      if (cancel_requested_at_ == 0.0) cancel_requested_at_ = now_s();
      wake_scheduler_locked();
    }
    if (scheduler_thread_.joinable()) scheduler_thread_.join();
    command_cv_.notify_all();
    if (command_thread_.joinable()) command_thread_.join();
    if (state_thread_.joinable()) state_thread_.join();
  }

  bool hold_ready() const noexcept override {
    std::lock_guard<std::mutex> lock(command_mutex_);
    return holding_ && !command_active_ && !stop_pending_ && !faulted_;
  }
  bool faulted() const noexcept override { return faulted_.load(); }
  double width() const noexcept override { return width_.load(); }
  double max_width() const noexcept override { return max_width_.load(); }
  bool is_grasped() const noexcept override { return is_grasped_.load(); }
  double state_time() const noexcept override { return state_time_.load(); }

 private:
  bool grasp_mode(double target) const noexcept {
    return config_.use_grasp && target <= config_.close_width;
  }

  // command_mutex_ is held; compare against the actual selected device action.
  bool needs_dispatch() const {
    return !last_target_valid_ || grasp_mode(requested_width_) != last_grasp_ ||
           (!last_grasp_ && std::abs(requested_width_ - last_target_) >= config_.deadband);
  }

  void wake_scheduler_locked() {
    ++wake_generation_;
    scheduler_cv_.notify_one();
  }

  // Permit only a bounded endpoint retreat while the new target is still ahead.
  // Account for feedback age using configured speed, rather than accepting an
  // arbitrarily old position. This estimate is not a guaranteed physical bound.
  bool can_finish_retracted_target() const {
    if (active_grasp_ || grasp_mode(requested_width_) || config_.retarget_tolerance == 0.0)
      return false;
    const double direction = active_target_ - active_start_;
    if (direction == 0.0) return false;
    const double sign = direction > 0.0 ? 1.0 : -1.0;
    const double retreat = sign * (active_target_ - requested_width_);
    const double age = now_s() - state_time_.load();
    const double uncertainty = config_.speed * age;
    const double ahead = sign * (requested_width_ - width_.load());
    return retreat >= config_.deadband && retreat <= config_.retarget_tolerance &&
           age >= 0.0 && std::isfinite(ahead) && uncertainty <= config_.retarget_tolerance &&
           ahead > uncertainty;
  }

  bool needs_cancel() const {
    if (holding_ || shutdown_ || faulted_ || stop_pending_) return true;
    if (grasp_mode(requested_width_) != active_grasp_) return true;
    if (active_grasp_) return false;
    if (deferred_request_generation_ == request_generation_) return false;
    const double delta = requested_width_ - active_target_;
    if (std::abs(delta) < config_.deadband) return false;
    const double direction = active_target_ - active_start_;
    return direction == 0.0 || delta * direction < 0.0;
  }

  void scheduler_loop() noexcept {
    for (;;) {
      std::uint64_t observed_wake = 0;
      try {
        {
          // Completion waits for a stop ACK before classifying a device abort.
          std::lock_guard<std::mutex> operation(stop_mutex_);
          bool stop = false;
          const char* stop_reason = "none";
          double cancel_requested_at = 0.0;
          std::uint64_t stop_generation = 0, stop_request_generation = 0;
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            observed_wake = wake_generation_;
            // A selected action is still retractable until the executor commits
            // to its API call. Preserve the latest intent without touching hardware.
            if (command_active_ && !command_entered_ &&
                (holding_ || shutdown_ || faulted_ || stop_pending_ ||
                 active_request_generation_ != request_generation_)) {
              command_active_ = false;
              dispatch_pending_ = false;
              last_target_valid_ = false;
              if (!stop_pending_) cancel_requested_at_ = 0.0;
            }
            const bool returned = command_active_ && action_returned_.load();
            stop = stop_pending_ || (command_active_ && !returned && needs_cancel());
            // The device call can finish while its executor waits for stop_mutex_.
            // Once both return and stop ACK are known, only local bookkeeping
            // remains; another stop cannot help and would delay completion.
            if (returned && cancelled_generation_ == active_generation_) stop = false;
            stop_reason = shutdown_ ? "shutdown" : faulted_ ? "fault" :
                          holding_ ? "hold" : stop_pending_ ? "cancel_retry" : "retarget";
            if (stop) {
              if (cancel_requested_at_ == 0.0) cancel_requested_at_ = now_s();
              cancel_requested_at = cancel_requested_at_;
              stop_generation = command_active_ ? active_generation_ : 0;
              stop_request_generation = request_generation_;
              stop_pending_ = true;
              last_target_valid_ = false;
            }
          }
          if (stop) {
            std::ostringstream begin;
            begin << std::fixed << std::setprecision(6)
                  << "Franka Hand stop_begin: count=" << stop_count_ + 1
                  << " generation=" << stop_generation
                  << " request_generation=" << stop_request_generation
                  << " reason=" << stop_reason
                  << " cancel_requested_mono_s=" << cancel_requested_at
                  << " executor_mono_s=" << now_s() << '\n';
            std::cerr << begin.str();
            const double started = now_s();
            bool acknowledged = false;
            std::exception_ptr stop_failure;
            try {
              acknowledged = gripper_.stop();
            } catch (...) {
              stop_failure = std::current_exception();
            }
            const double returned_at = now_s();
            ++stop_count_;
            std::ostringstream timing;
            timing << std::fixed << std::setprecision(6)
                   << "Franka Hand stop: count=" << stop_count_
                   << " generation=" << stop_generation
                   << " request_generation=" << stop_request_generation
                   << " reason=" << stop_reason
                   << " cancel_requested_mono_s=" << cancel_requested_at
                   << " api_enter_mono_s=" << started
                   << " api_return_mono_s=" << returned_at
                   << " cancel_to_stop_api_s=" << started - cancel_requested_at
                   << " duration_s=" << returned_at - started
                   << " action_returned=" << action_returned_.load()
                   << " awaiting_return=" << (acknowledged && !action_returned_.load() && stop_generation != 0)
                   << " acknowledged=" << acknowledged
                   << " exception=" << static_cast<bool>(stop_failure) << '\n';
            std::cerr << timing.str();
            if (stop_failure) std::rethrow_exception(stop_failure);
            if (!acknowledged) throw std::runtime_error("Franka Hand did not acknowledge stop");
            std::lock_guard<std::mutex> lock(command_mutex_);
            if (command_active_) cancelled_generation_ = active_generation_;
            // If dispatch raced with stop, keep cancelling until the executor returns.
            // A heartbeat is not needed to retry, and new targets cannot clear this latch.
            stop_pending_ = command_active_;
            if (!stop_pending_) cancel_requested_at_ = 0.0;
          }
          {
            std::lock_guard<std::mutex> lock(command_mutex_);
            if (shutdown_ && !command_active_) break;
            if (!shutdown_ && !faulted_ && !holding_ && !command_active_ &&
                !stop_pending_ && needs_dispatch()) {
              active_target_ = requested_width_;
              active_start_ = width_.load();
              active_grasp_ = grasp_mode(active_target_);
              active_generation_ = ++action_generation_;
              active_request_generation_ = request_generation_;
              active_requested_at_ = requested_at_;
              timing_ = HandTiming{};
              timing_.selected_at = now_s();
              timing_.baseline_width = active_start_;
              timing_.baseline_age = timing_.selected_at - state_time_.load();
              last_target_ = active_target_;
              last_grasp_ = active_grasp_;
              last_target_valid_ = true;
              action_returned_ = false;
              command_entered_ = false;
              deferred_request_generation_ = 0;
              command_active_ = true;
              dispatch_pending_ = true;
              command_cv_.notify_one();
            }
          }
        }
      } catch (const std::exception& error) {
        faulted_ = true;
        std::cerr << "Franka Hand scheduler failure: " << error.what() << '\n';
        // A failed stop must fault control, but the executor may still be inside
        // a blocking action. Keep servicing cancellation during shutdown.
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (shutdown_ && !command_active_) break;
      }
      std::unique_lock<std::mutex> wait_lock(command_mutex_);
      const bool awaiting_return = command_active_ &&
                                  cancelled_generation_ == active_generation_;
      scheduler_cv_.wait_for(wait_lock, std::chrono::milliseconds(10), [&] {
        // New targets cannot turn an acknowledged stop into an immediate retry.
        // Keep the periodic fallback: the public API cannot prove wire-send order.
        return wake_generation_ != observed_wake &&
               (!awaiting_return || action_returned_.load() || !command_active_);
      });
    }
  }

  void state_loop() noexcept {
    try {
      while (!shutdown_) {
        // readOnce waits for device feedback; no extra 50 ms sleep after receipt.
        const double read_started = now_s();
        const auto state = gripper_.readOnce();
        const double received_at = now_s();
        const double sample_gap = received_at - state_time_.load();
        width_ = state.width;
        max_width_ = state.max_width;
        is_grasped_ = state.is_grasped;
        state_time_ = received_at;
        // Record observations only. No logging or device calls under this lock.
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (command_active_ && !action_returned_ && timing_.api_entered_at > 0.0 &&
            received_at >= timing_.api_entered_at) {
          ++timing_.feedback_samples;
          timing_.max_read_wait = std::max(timing_.max_read_wait, received_at - read_started);
          timing_.max_sample_gap = std::max(timing_.max_sample_gap, sample_gap);
          const double direction = active_target_ - timing_.baseline_width;
          const double displacement = state.width - timing_.baseline_width;
          // 0.1 mm is an observation threshold, never a command/takeover gate.
          if (timing_.first_motion_at == 0.0 && std::abs(displacement) >= 0.0001 &&
              displacement * direction > 0.0) {
            timing_.first_motion_at = received_at;
            timing_.first_motion_width = state.width;
          }
        }
      }
    } catch (const std::exception& error) {
      if (!shutdown_) {
        std::cerr << "Franka Hand state failure: " << error.what() << '\n';
        faulted_ = true;
        std::lock_guard<std::mutex> lock(command_mutex_);
        wake_scheduler_locked();
      }
    }
  }

  void command_loop() noexcept {
    try {
      for (;;) {
        double target, requested_at, selected_at;
        bool grasp;
        std::uint64_t generation, request_generation;
        {
          std::unique_lock<std::mutex> lock(command_mutex_);
          command_cv_.wait(lock, [this] { return dispatch_pending_ || shutdown_; });
          if (!dispatch_pending_) break;
          dispatch_pending_ = false;
          target = active_target_;
          grasp = active_grasp_;
          generation = active_generation_;
          request_generation = active_request_generation_;
          requested_at = active_requested_at_;
          selected_at = timing_.selected_at;
        }
        std::ostringstream dispatch;
        dispatch << std::fixed << std::setprecision(6)
                 << "Franka Hand dispatch: generation=" << generation
                 << " request_generation=" << request_generation
                 << " mode=" << (grasp ? "grasp" : "move") << " target=" << target
                 << " intent_mono_s=" << requested_at
                 << " selected_mono_s=" << selected_at
                 << " executor_mono_s=" << now_s() << '\n';
        std::cerr << dispatch.str();
        double started = 0.0;
        bool withdrawn = false;
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          // API entry is a commitment, not a wire-send ACK. Queued actions can
          // still be withdrawn or replaced while dispatch logging is in flight.
          if (!command_active_ || generation != active_generation_) {
            withdrawn = true;
          } else if (holding_ || shutdown_ || faulted_ || stop_pending_ ||
                     request_generation != request_generation_) {
            command_active_ = false;
            dispatch_pending_ = false;
            last_target_valid_ = false;
            if (!stop_pending_) cancel_requested_at_ = 0.0;
            wake_scheduler_locked();
            withdrawn = true;
          } else {
            command_entered_ = true;
            started = now_s();
            timing_.api_entered_at = started;
          }
        }
        if (withdrawn) {
          std::ostringstream event;
          event << "Franka Hand withdrawn: generation=" << generation
                << " request_generation=" << request_generation << " before_api=1\n";
          std::cerr << event.str();
          continue;
        }
        bool success = false;
        std::exception_ptr failure;
        try {
          success = grasp ? gripper_.grasp(target, config_.speed, config_.force,
                                          config_.epsilon_inner, config_.epsilon_outer)
                          : gripper_.move(target, config_.speed);
        } catch (...) {
          failure = std::current_exception();
        }
        const double returned_at = now_s();
        action_returned_ = true;
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          wake_scheduler_locked();
        }
        bool stop_acknowledged = false;
        bool locally_aborted = false;
        HandTiming timing_snapshot;
        double classified_at = 0.0;
        {
          // No next action can start before stop ACK and result classification.
          std::lock_guard<std::mutex> operation(stop_mutex_);
          std::lock_guard<std::mutex> lock(command_mutex_);
          stop_acknowledged = cancelled_generation_ == generation;
          command_active_ = false;
          if (stop_acknowledged) stop_pending_ = false;
          if (!stop_pending_) cancel_requested_at_ = 0.0;
          if (failure) {
            try {
              std::rethrow_exception(failure);
            } catch (const franka::CommandException& error) {
              if (stop_acknowledged && std::string(error.what()) == "libfranka gripper: Command aborted!") {
                locally_aborted = true;
                failure = nullptr;
              }
            } catch (...) {
              // Network and other failures are never explained away by local stop.
            }
          } else if (!success && !stop_acknowledged && !grasp) {
            failure = std::make_exception_ptr(std::runtime_error("Franka Hand move returned false"));
          }
          if (failure) faulted_ = true;
          classified_at = now_s();
          timing_snapshot = timing_;
          wake_scheduler_locked();
          // Feedback may race with publishing action_returned_. Do not attribute
          // an observation received after the captured API return to this action.
          if (timing_snapshot.first_motion_at > returned_at) {
            timing_snapshot.first_motion_at = 0.0;
            timing_snapshot.first_motion_width = 0.0;
          }
        }
        // Logging must not hold the producer mutex or delay publishing a new intent.
        std::ostringstream timing;
        timing << std::fixed << std::setprecision(6)
               << "Franka Hand action: generation=" << generation
               << " request_generation=" << request_generation
               << " mode=" << (grasp ? "grasp" : "move") << " target=" << target
               << " speed_m_s=" << config_.speed
               << " intent_mono_s=" << requested_at
               << " selected_mono_s=" << timing_snapshot.selected_at
               << " api_enter_mono_s=" << started
               << " api_return_mono_s=" << returned_at
               << " classified_mono_s=" << classified_at
               << " intent_to_selected_s=" << timing_snapshot.selected_at - requested_at
               << " selected_to_api_s=" << started - timing_snapshot.selected_at
               << " target_to_start_s=" << started - requested_at
               << " duration_s=" << returned_at - started
               << " completion_wait_s=" << classified_at - returned_at
               << " motion_observed=" << (timing_snapshot.first_motion_at > 0.0)
               << " first_motion_mono_s=" << timing_snapshot.first_motion_at
               << " api_to_first_motion_s=" << (timing_snapshot.first_motion_at > 0.0
                     ? timing_snapshot.first_motion_at - started : -1.0)
               << " first_motion_width=" << timing_snapshot.first_motion_width
               << " baseline_width=" << timing_snapshot.baseline_width
               << " baseline_age_s=" << timing_snapshot.baseline_age
               << " deferred_retractions=" << timing_snapshot.deferred_retractions
               << " feedback_samples=" << timing_snapshot.feedback_samples
               << " max_feedback_read_wait_s=" << timing_snapshot.max_read_wait
               << " max_feedback_gap_s=" << timing_snapshot.max_sample_gap
               << " success=" << success << " stop_acknowledged=" << stop_acknowledged
               << " locally_aborted=" << locally_aborted
               << " feedback_width=" << width_.load()
               << " feedback_age_s=" << now_s() - state_time_.load() << '\n';
        std::cerr << timing.str();
        if (failure) std::rethrow_exception(failure);
        if (!success && !stop_acknowledged && grasp) {
          // An unsuccessful grasp is not a transport exception. Keep grasp latched
          // without appending a move or repeating grasp on closed heartbeats.
          std::cerr << "Franka Hand grasp returned false: object not confirmed within "
                       "configured tolerance; no fallback move\n";
        }
      }
    } catch (const std::exception& error) {
      std::cerr << "Franka Hand command failure: " << error.what() << '\n';
      faulted_ = true;
      std::lock_guard<std::mutex> lock(command_mutex_);
      command_active_ = false;
      wake_scheduler_locked();
    }
  }

  struct HandTiming {
    double selected_at{0.0};
    double api_entered_at{0.0};
    double first_motion_at{0.0};
    double first_motion_width{0.0};
    double baseline_width{0.0};
    double baseline_age{0.0};
    double max_read_wait{0.0};
    double max_sample_gap{0.0};
    std::uint64_t feedback_samples{0};
    std::uint64_t deferred_retractions{0};
  };
  HandTiming timing_;  // Protected by command_mutex_.
  double cancel_requested_at_{0.0};
  const HandConfig config_;
  Gripper gripper_;
  std::atomic<bool> shutdown_{false};
  std::atomic<bool> faulted_{false};
  std::atomic<bool> action_returned_{false};
  std::atomic<double> width_{0.0};
  std::atomic<double> max_width_{0.0};
  std::atomic<double> state_time_{0.0};
  std::atomic<bool> is_grasped_{false};
  mutable std::mutex command_mutex_;
  std::mutex stop_mutex_;
  std::condition_variable command_cv_;
  std::condition_variable scheduler_cv_;
  std::uint64_t wake_generation_{0};
  std::uint64_t deferred_request_generation_{0};
  bool command_entered_{false};
  std::thread command_thread_;
  std::thread state_thread_;
  std::thread scheduler_thread_;
  double requested_width_{};
  double requested_at_{0.0};
  double active_requested_at_{0.0};
  double active_target_{0.0};
  double active_start_{0.0};
  double last_target_{0.0};
  std::uint64_t action_generation_{0};
  std::uint64_t active_request_generation_{0};
  std::uint64_t stop_count_{0};
  bool active_grasp_{false};
  bool last_grasp_{false};
  bool last_target_valid_{false};
  bool dispatch_pending_{false};
  bool stop_pending_{false};
  std::uint64_t request_generation_{0};
  std::uint64_t active_generation_{0};
  std::uint64_t cancelled_generation_{0};
  bool command_active_{false};
  bool holding_{true};
};

using RealHand = RealHandImpl<franka::Gripper>;

class MockHand final : public HandBackend {
 public:
  explicit MockHand(HandConfig config)
      : max_width_(config.max_width), width_(config.max_width), target_(config.max_width) {
    thread_ = std::thread([this] {
      while (!shutdown_) {
        const double current = width_.load();
        const double target = target_.load();
        width_ = current + std::clamp(target - current, -0.001, 0.001);
        state_time_ = now_s();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
  }
  ~MockHand() override { shutdown(); }
  void set_target(double width) override {
    holding_ = false;
    target_ = std::clamp(width, 0.0, max_width_);
  }
  void hold() override {
    holding_ = true;
    target_ = width_.load();
  }
  void shutdown() noexcept override {
    if (!shutdown_.exchange(true) && thread_.joinable()) {
      thread_.join();
    }
  }
  bool hold_ready() const noexcept override { return holding_.load(); }
  bool faulted() const noexcept override { return false; }
  double width() const noexcept override { return width_.load(); }
  double max_width() const noexcept override { return max_width_; }
  bool is_grasped() const noexcept override { return width_.load() < 0.02; }
  double state_time() const noexcept override { return state_time_.load(); }

 private:
  const double max_width_;
  std::atomic<double> width_;
  std::atomic<double> target_;
  std::atomic<double> state_time_{0.0};
  std::atomic<bool> holding_{true};
  std::atomic<bool> shutdown_{false};
  std::thread thread_;
};

void hand_dispatch_loop(Shared& shared, HandBackend& hand) {
  std::uint64_t seen = 0;
  std::uint64_t held_epoch = 0;
  try {
    while (!shared.stop) {
      const auto sequence = shared.hand_sequence.load();
      if (sequence != seen) {
        seen = sequence;
        if (shared.hand_hold) {
          const auto epoch = shared.hand_stop_epoch.load();
          hand.hold();
          held_epoch = epoch;
        } else {
          hand.set_target(shared.hand_target_width.load());
        }
      }
      if (shared.hand_hold && hand.hold_ready()) {
        shared.hand_stop_ack = held_epoch;
      }
      shared.hand_dispatch_time = now_s();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  } catch (const std::exception& error) {
    std::cerr << "Franka Hand dispatcher failure: " << error.what() << '\n';
    shared.fault = kHandFailure;
    shared.stop = true;
  }
  hand.shutdown();
}

// Publish the reader's original timestamp independently of blocking move/stop calls.
// Repeatedly copying a cached sample must never make it appear fresh.
void hand_feedback_loop(Shared& shared, const HandBackend& hand) {
  while (!shared.stop) {
    shared.hand_width = hand.width();
    shared.hand_max_width = hand.max_width();
    shared.hand_is_grasped = hand.is_grasped();
    shared.hand_state_time = hand.state_time();
    if (hand.faulted()) {
      shared.fault = kHandFailure;
      shared.stop = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

void apply_command(Shared& shared, TorqueFollower& follower, const Command& command,
                   double& last_command) {
  shared.command_mode = static_cast<int>(command.mode);
  const bool freeze_hand = command.mode == CommandMode::kHold || command.mode == CommandMode::kHome;
  if (freeze_hand && !shared.hand_hold.load()) {
    shared.hand_stop_epoch = command.sequence;
  }
  if (command.mode == CommandMode::kHold) {
    follower.hold();
    shared.holding = true;
    shared.hand_hold = true;
  } else {
    const bool home = command.mode == CommandMode::kHome || command.mode == CommandMode::kHomeOpen;
    follower.target(command.target, home);
    shared.holding = false;
    shared.hand_hold = freeze_hand;
    shared.hand_target_width = command.gripper_width;
  }
  shared.arm_hold_ready = follower.hold_ready();
  shared.hand_sequence = command.sequence;
  shared.applied_sequence = command.sequence;
  shared.applied_pair_sequence = command.pair_sequence;
  shared.armed = true;
  last_command = command.received_s;
}

void drain_commands(Shared& shared, TorqueFollower& follower, const ControllerConfig& config,
                    double& last_command) {
  Command command;
  while (shared.commands.pop(command)) {
    if (now_s() - command.received_s > config.command_timeout_s) {
      shared.fault = kCommandTimeout;
      shared.stop = true;
      break;
    }
    apply_command(shared, follower, command, last_command);
  }
  if (shared.armed && now_s() - last_command > config.command_timeout_s) {
    shared.fault = kCommandTimeout;
    shared.stop = true;
  }
  if (shared.stop) {
    follower.stop();
  }
}

void update_gap_statistics(Shared& shared, double gap) {
  ++shared.callback_count;
  if (gap > 0.001001) {
    ++shared.callback_gap_count;
  }
  if (gap > shared.max_callback_gap_s.load()) {
    shared.max_callback_gap_s = gap;
  }
}

void record_callback_entry(Shared& shared, double entered_at) {
  const double previous = shared.last_callback_enter_s.load(std::memory_order_relaxed);
  if (previous > 0.0) {
    const double gap = entered_at - previous;
    if (gap > shared.max_host_callback_gap_s.load(std::memory_order_relaxed))
      shared.max_host_callback_gap_s.store(gap, std::memory_order_relaxed);
  }
  shared.last_callback_enter_s.store(entered_at, std::memory_order_relaxed);
}

void record_callback_exit(Shared& shared, double entered_at, double exited_at) {
  const double work = exited_at - entered_at;
  if (work > shared.max_callback_work_s.load(std::memory_order_relaxed))
    shared.max_callback_work_s.store(work, std::memory_order_relaxed);
}

void record_callback_sample(Shared& shared, double entered, double period,
                            std::uint64_t robot_time, std::uint64_t sequence,
                            const TorqueFollower& follower, const Joints& torque) {
  if (!shared.callback_trace) return;
  dual_franka_gello::CallbackSample sample{entered, 0.0, period, shared.command_success_rate.load(),
                              robot_time, sequence, shared.applied_sequence.load(),
                              shared.applied_pair_sequence.load(), shared.hand_sequence.load(),
                              sched_getcpu(), shared.command_mode.load(), shared.hand_hold.load()};
  sample.q = follower.measured();
  sample.dq = follower.measured_velocity();
  sample.target = follower.target();
  sample.reference = follower.reference();
  sample.reference_velocity = follower.reference_velocity();
  sample.feedforward_velocity = follower.feedforward_velocity();
  sample.torque = torque;
  sample.exited_s = now_s();
  shared.callback_trace->push(sample);
}

void write_callback_trace(std::ostream& output, const Shared& shared, bool mock,
                          const ControllerConfig& config) {
  if (!shared.callback_trace) return;
  const auto& trace = *shared.callback_trace;
  output << Json({{"type", "metadata"}, {"schema", 2}, {"mock", mock},
                  {"clock", "CLOCK_MONOTONIC"}, {"pid", getpid()},
                  {"control_tid", shared.control_tid.load()}, {"capacity", 4096},
                  {"command_modes", {{"track", static_cast<int>(CommandMode::kTrack)},
                                     {"home", static_cast<int>(CommandMode::kHome)},
                                     {"home_open", static_cast<int>(CommandMode::kHomeOpen)},
                                     {"hold", static_cast<int>(CommandMode::kHold)}}},
                  {"total_samples", trace.total()}, {"retained_samples", trace.size()},
                  {"fault_code", shared.fault.load()},
                  {"exception_observed_mono_s", shared.control_exception_s.load()},
                  {"boundary_margin_rad", config.boundary_margin_rad},
                  {"joint_lower", config.lower}, {"joint_upper", config.upper},
                  {"max_velocity", config.max_velocity}, {"max_acceleration", config.max_acceleration},
                  {"kp", config.kp}, {"kd", config.kd},
                  {"velocity_feedforward", config.velocity_feedforward}}).dump() << '\n';
  for (std::size_t i = 0; i < trace.size(); ++i) {
    const auto& sample = trace.at(i);
    output << Json({{"type", "callback"}, {"enter_mono_s", sample.entered_s},
                    {"exit_mono_s", sample.exited_s}, {"robot_period_s", sample.robot_period_s},
                    {"robot_time_ms", sample.robot_time_ms}, {"sequence", sample.sequence},
                    {"success_rate", sample.success_rate}, {"cpu", sample.cpu},
                    {"command_sequence", sample.command_sequence},
                    {"pair_sequence", sample.pair_sequence}, {"hand_sequence", sample.hand_sequence},
                    {"command_mode", sample.mode}, {"hand_hold", sample.hand_hold},
                    {"q", sample.q}, {"dq", sample.dq}, {"q_target", sample.target},
                    {"q_reference", sample.reference}, {"dq_reference", sample.reference_velocity},
                    {"dq_feedforward", sample.feedforward_velocity}, {"tau_command", sample.torque}}).dump() << '\n';
  }
  output.flush();
}

// Serialize only after control has exited; never allocate or log in the callback.
Json control_history(const franka::ControlException& error) {
  Json records = Json::array();
  for (const auto& record : error.log) {
    const auto& state = record.state;
    records.push_back({{"robot_time_ms", state.time.toMSec()},
                       {"control_command_success_rate", state.control_command_success_rate},
                       {"robot_mode", static_cast<int>(state.robot_mode)},
                       {"current_errors", static_cast<std::string>(state.current_errors)},
                       {"last_motion_errors", static_cast<std::string>(state.last_motion_errors)},
                       {"q", state.q}, {"dq", state.dq},
                       {"tau_command", record.command.torques.tau_J}});
  }
  return records;
}

Json control_summary(const Shared& shared, bool mock) {
  return {{"mock", mock}, {"reported_mono_s", now_s()},
          {"fault_code", shared.fault.load()},
          {"callback_count", shared.callback_count.load()},
          {"callback_gap_count", shared.callback_gap_count.load()},
          {"max_callback_gap_s", shared.max_callback_gap_s.load()},
          {"max_host_callback_gap_s", shared.max_host_callback_gap_s.load()},
          {"max_callback_work_s", shared.max_callback_work_s.load()},
          {"last_callback_enter_mono_s", shared.last_callback_enter_s.load()},
          {"control_exception_mono_s", shared.control_exception_s.load()},
          {"last_callback_success_rate", shared.command_success_rate.load()}};
}

void configure_realtime_thread(const RuntimeConfig& config) {
  if (config.control_cpu >= 0) {
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(config.control_cpu, &cpus);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpus), &cpus) != 0) {
      throw std::runtime_error("failed to pin the control thread");
    }
  }
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    throw std::runtime_error("mlockall failed; configure memlock permission before hardware control");
  }
  if (config.realtime_priority > 0) {
    sched_param parameters{};
    parameters.sched_priority = config.realtime_priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters) != 0) {
      throw std::runtime_error("failed to enter SCHED_FIFO; configure realtime permission");
    }
  }
}

void require_expected_tool(const Json& expected, const franka::RobotState& state) {
  if (!expected.is_object()) {
    throw std::runtime_error(
        "robot.expected_tool is required when hardware_verified is true; use --print-tool");
  }
  const double mass = expected.at("mass").get<double>();
  if (!std::isfinite(mass) || mass <= 0.0 || std::abs(mass - state.m_ee) > 1e-4) {
    throw std::runtime_error("Desk end-effector mass does not match robot.expected_tool");
  }
  const auto compare = [&](const char* name, const auto& actual, std::size_t size,
                           double tolerance) {
    const auto& wanted = expected.at(name);
    if (!wanted.is_array() || wanted.size() != size) {
      throw std::runtime_error(std::string("invalid robot.expected_tool.") + name);
    }
    for (std::size_t index = 0; index < size; ++index) {
      const double value = wanted.at(index).get<double>();
      if (!std::isfinite(value) || std::abs(value - actual[index]) > tolerance) {
        throw std::runtime_error(std::string("Desk end-effector mismatch: ") + name);
      }
    }
  };
  compare("center_of_mass", state.F_x_Cee, 3, 1e-5);
  compare("inertia", state.I_ee, 9, 1e-6);
  compare("transformation", state.F_T_NE, 16, 1e-5);
  compare("transformation", state.F_T_EE, 16, 1e-5);
}

void mock_control(Shared& shared, const RuntimeConfig& config) {
  Joints q = config.mock_initial_q;
  Joints dq{};
  TorqueFollower follower(config.control, q);
  follower.synchronize(q, dq);
  double last_command = 0.0;
  std::uint64_t sequence = 0;
  auto deadline = std::chrono::steady_clock::now();
  shared.ready = true;
  while (true) {
    const double entered_at = now_s();
    drain_commands(shared, follower, config.control, last_command);
    follower.synchronize(q, dq);
    const bool finished = follower.update();
    for (std::size_t i = 0; i < 7; ++i) {
      const double previous = q[i];
      q[i] += std::clamp(follower.reference()[i] - q[i], -0.0005, 0.0005);
      dq[i] = (q[i] - previous) / 0.001;
    }
    shared.arm_hold_ready = follower.hold_ready();
    State state{q, dq, follower.reference(), follower.torques(), {}, now_s(), ++sequence};
    state.O_T_EE[0] = state.O_T_EE[5] = state.O_T_EE[10] = state.O_T_EE[15] = 1.0;
    if (!shared.states.push(state)) {
      shared.fault = kStateQueueOverflow;
      shared.stop = true;
    }
    update_gap_statistics(shared, 0.001);
    record_callback_sample(shared, entered_at, 0.001, 0, sequence, follower, state.tau_command);
    if (finished) {
      break;
    }
    deadline += std::chrono::milliseconds(1);
    std::this_thread::sleep_until(deadline);
  }
  shared.ready = false;
  shared.stopped = true;
}

void real_control(Shared& shared, const RuntimeConfig& config, const std::string& robot_ip) {
  if (!config.hardware_verified) {
    throw std::runtime_error("hardware_verified is false; fill and verify the hardware configuration");
  }
  franka::Robot robot(robot_ip, franka::RealtimeConfig::kEnforce);
  auto initial = robot.readOnce();
  if (config.automatic_error_recovery &&
      (initial.robot_mode == franka::RobotMode::kReflex ||
       static_cast<bool>(initial.current_errors))) {
    robot.automaticErrorRecovery();
    initial = robot.readOnce();
  }
  if (initial.robot_mode == franka::RobotMode::kReflex ||
      static_cast<bool>(initial.current_errors)) {
    throw std::runtime_error("robot is in Reflex/error state");
  }
  require_expected_tool(config.raw.at("robot").at("expected_tool"), initial);
  robot.setCollisionBehavior(config.collision_torque, config.collision_torque,
                             config.collision_torque, config.collision_torque,
                             config.collision_force, config.collision_force,
                             config.collision_force, config.collision_force);
  robot.setJointImpedance(config.joint_impedance);
  robot.setLoad(config.load_mass, config.load_center, config.load_inertia);
  configure_realtime_thread(config);

  TorqueFollower follower(config.control, initial.q);
  double last_command = 0.0;
  std::uint64_t sequence = 0;
  bool first = true;
  shared.ready = true;
  try {
    robot.control(
      [&](const franka::RobotState& state, franka::Duration period) -> franka::Torques {
        const double entered_at = now_s();
        record_callback_entry(shared, entered_at);
        follower.synchronize(state.q, state.dq);
        const double gap = first ? 0.001 : period.toSec();
        first = false;
        update_gap_statistics(shared, gap);
        shared.command_success_rate = state.control_command_success_rate;
        config.control.check_target(state.q);
        drain_commands(shared, follower, config.control, last_command);
        const bool finished = follower.update();
        shared.arm_hold_ready = follower.hold_ready();
        const auto torque = follower.torques();
        if (!shared.states.push({state.q, state.dq, follower.reference(), torque, state.O_T_EE,
                                 now_s(), ++sequence})) {
          shared.fault = kStateQueueOverflow;
          shared.stop = true;
          follower.stop();
        }
        franka::Torques output(torque);
        record_callback_sample(shared, entered_at, period.toSec(), state.time.toMSec(), sequence, follower, torque);
        record_callback_exit(shared, entered_at, now_s());
        return finished ? franka::MotionFinished(output) : output;
      },
      true, franka::kMaxCutoffFrequency);
  } catch (...) {
    // Publish failure before Robot destruction/connection cleanup can delay the
    // outer catch. Never leave a failed control loop advertised as ready.
    shared.control_exception_s = now_s();
    shared.fault = kControlFailure;
    shared.ready = false;
    shared.stop = true;
    throw;
  }
  shared.ready = false;
  shared.stopped = true;
}

class Server {
 public:
  Server(std::string path, const RuntimeConfig& config, Shared& shared, bool mock)
      : path_(std::move(path)), config_(config), shared_(shared), mock_(mock),
        session_(std::to_string(getpid()) + "-" + std::to_string(now_s())) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (path_.size() >= sizeof(address.sun_path)) {
      throw std::invalid_argument("Unix socket path is too long");
    }
    std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
    try {
      // Keep this lock file in place: unlinking it allows competing lock inodes.
      const auto lock_path = path_ + ".lock";
      lock_fd_ = open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
      if (lock_fd_ < 0) {
        throw std::system_error(errno, std::generic_category(), "open socket lock " + lock_path);
      }
      if (flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
        throw std::system_error(errno, std::generic_category(),
                                "socket already owned by another daemon: " + path_);
      }
      listener_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
      if (listener_ < 0) {
        throw std::system_error(errno, std::generic_category(), "create Unix socket " + path_);
      }
      if (bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        const int bind_error = errno;
        if (bind_error != EADDRINUSE || !remove_stale_socket()) {
          throw std::system_error(bind_error, std::generic_category(),
                                  "bind Unix socket " + path_);
        }
        if (bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
          throw std::system_error(errno, std::generic_category(), "bind Unix socket " + path_);
        }
      }
      if (lstat(path_.c_str(), &bound_identity_) != 0) {
        throw std::system_error(errno, std::generic_category(), "stat bound socket " + path_);
      }
      owns_path_ = true;
      if (chmod(path_.c_str(), 0600) != 0 || listen(listener_, 4) != 0) {
        throw std::system_error(errno, std::generic_category(), "prepare Unix listener " + path_);
      }
    } catch (...) {
      cleanup();
      throw;
    }
  }

  ~Server() { cleanup(); }

  void poll_once() {
    drain_states();
    pollfd descriptor{listener_, POLLIN, 0};
    if (poll(&descriptor, 1, 10) <= 0) {
      return;
    }
    const int client = accept(listener_, nullptr, nullptr);
    if (client < 0) {
      return;
    }
    timeval timeout{0, 100000};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    Json response;
    try {
      std::string bytes;
      char buffer[2048];
      while (bytes.find('\n') == std::string::npos && bytes.size() < 16384) {
        const auto count = recv(client, buffer, sizeof(buffer), 0);
        if (count <= 0) {
          throw std::runtime_error("incomplete request");
        }
        bytes.append(buffer, static_cast<std::size_t>(count));
      }
      if (bytes.size() >= 16384) {
        throw std::invalid_argument("request too large");
      }
      response = handle(Json::parse(bytes.substr(0, bytes.find('\n'))));
    } catch (const std::exception& error) {
      const auto state = state_response();
      response = {{"ok", false}, {"error", error.what()},
                  {"diagnostics", {{"fault", state.at("fault")},
                                   {"state_sequence", state.at("state_sequence")},
                                   {"state_age_s", state.at("state_age_s")},
                                   {"callback_count", state.at("callback_count")},
                                   {"max_callback_gap_s", state.at("max_callback_gap_s")},
                                   {"control_command_success_rate",
                                    state.at("control_command_success_rate")}}}};
    }
    const std::string wire = response.dump() + "\n";
    std::size_t sent = 0;
    while (sent < wire.size()) {
      const auto count = send(client, wire.data() + sent, wire.size() - sent, MSG_NOSIGNAL);
      if (count <= 0) {
        break;
      }
      sent += static_cast<std::size_t>(count);
    }
    close(client);
  }

 private:
  void drain_states() {
    State value;
    while (shared_.states.pop(value)) {
      latest_ = value;
    }
  }

  Json state_response() {
    drain_states();
    const double current = now_s();
    return {{"ok", true},
            {"protocol", 1},
            {"mock", mock_},
            {"session", session_},
            {"claimed", !owner_.empty()},
            {"home_profile_version", 1},
            {"home_open_supported", true},
            {"gripper_open_width", config_.hand.max_width},
            {"gripper_command_deadband", config_.hand.deadband},
            {"ready", shared_.ready.load()},
            {"armed", shared_.armed.load()},
            {"holding", shared_.holding.load()},
            {"hold_ready", hold_ready(shared_)},
            {"stopping", shared_.stop.load()},
            {"stopped", shared_.stopped.load()},
            {"fault_code", shared_.fault.load()},
            {"fault", fault_text(shared_.fault.load())},
            {"q", latest_.q},
            {"dq", latest_.dq},
            {"q_reference", latest_.q_reference},
            {"tau_command", latest_.tau_command},
            {"O_T_EE", latest_.O_T_EE},
            {"state_sequence", latest_.sequence},
            {"state_age_s", latest_.timestamp_s == 0.0 ? 1e9 : current - latest_.timestamp_s},
            {"gripper_width", shared_.hand_width.load()},
            {"gripper_max_width", shared_.hand_max_width.load()},
            {"gripper_is_grasped", shared_.hand_is_grasped.load()},
            {"gripper_age_s", current - shared_.hand_state_time.load()},
            {"gripper_dispatch_age_s", current - shared_.hand_dispatch_time.load()},
            {"applied_sequence", shared_.applied_sequence.load()},
            {"applied_pair_sequence", shared_.applied_pair_sequence.load()},
            {"last_sequence", accepted_sequence_},
            {"callback_count", shared_.callback_count.load()},
            {"last_callback_enter_mono_s", shared_.last_callback_enter_s.load()},
            {"max_host_callback_gap_s", shared_.max_host_callback_gap_s.load()},
            {"max_callback_work_s", shared_.max_callback_work_s.load()},
            {"control_exception_mono_s", shared_.control_exception_s.load()},
            {"callback_gap_count", shared_.callback_gap_count.load()},
            {"max_callback_gap_s", shared_.max_callback_gap_s.load()},
            {"control_command_success_rate", shared_.command_success_rate.load()}};
  }

  Json handle(const Json& request) {
    if (request.at("protocol") != 1) {
      throw std::invalid_argument("unsupported protocol");
    }
    const std::string operation = request.at("op");
    if (operation == "state") {
      return state_response();
    }
    if (request.at("session") != session_) {
      throw std::invalid_argument("wrong daemon session");
    }
    const std::string owner = request.at("controller_id").get<std::string>();
    if (operation == "claim") {
      if (owner.empty() || shared_.stop || shared_.stopped || shared_.fault != kNoFault ||
          !shared_.ready) {
        throw std::runtime_error("daemon is not available for claim");
      }
      if (!owner_.empty() && owner_ != owner) {
        throw std::runtime_error("daemon is already claimed");
      }
      owner_ = owner;
      return {{"ok", true}, {"session", session_}};
    }
    if (owner_.empty() || owner != owner_) {
      throw std::runtime_error("controller does not own this daemon");
    }
    if (operation == "stop") {
      shared_.stop = true;
      return {{"ok", true}};
    }
    if (operation != "command" && operation != "hold") {
      throw std::invalid_argument("unknown operation");
    }
    if (!shared_.ready || shared_.stop || shared_.stopped || shared_.fault != kNoFault) {
      throw std::runtime_error("daemon is stopped or faulted and cannot be re-armed");
    }
    for (const auto* field : {"sequence", "state_sequence", "pair_sequence"}) {
      if (!request.at(field).is_number_unsigned()) {
        throw std::invalid_argument("sequence numbers must be unsigned integers");
      }
    }
    const auto sequence = request.at("sequence").get<std::uint64_t>();
    const auto state_sequence = request.at("state_sequence").get<std::uint64_t>();
    const auto pair_sequence = request.at("pair_sequence").get<std::uint64_t>();
    if (sequence != accepted_sequence_ + 1) {
      throw std::invalid_argument("command sequence is not contiguous");
    }
    drain_states();
    const double state_age_s = now_s() - latest_.timestamp_s;
    const bool future_state = state_sequence > latest_.sequence;
    const bool lagged_state = !future_state &&
                             latest_.sequence - state_sequence > config_.max_state_sequence_lag;
    if (future_state || lagged_state || state_age_s > 0.05) {
      std::ostringstream detail;
      detail << "command references a stale or future state: op=" << operation
             << " requested_state=" << state_sequence << " latest_state=" << latest_.sequence
             << " future=" << future_state << " sequence_lag_exceeded=" << lagged_state
             << " max_sequence_lag=" << config_.max_state_sequence_lag
             << " state_age_s=" << state_age_s << " max_state_age_s=0.05";
      std::cerr << "request rejected at monotonic_s=" << now_s() << ": "
                << detail.str() << '\n';
      throw std::invalid_argument(detail.str());
    }
    Command command;
    command.sequence = sequence;
    command.pair_sequence = pair_sequence;
    command.received_s = now_s();
    if (operation == "command") {
      const auto profile = request.value("motion_profile", std::string("teleop"));
      if (profile != "home" && profile != "home_open" && profile != "teleop") {
        throw std::invalid_argument("unknown motion profile");
      }
      command.mode = profile == "home" ? CommandMode::kHome :
                     profile == "home_open" ? CommandMode::kHomeOpen : CommandMode::kTrack;
      if (last_mode_ == CommandMode::kHold &&
          (!hold_ready(shared_) || shared_.applied_sequence.load() < first_hold_sequence_)) {
        throw std::invalid_argument("wait until arm and gripper are held before resuming");
      }
      if ((command.mode == CommandMode::kHome || command.mode == CommandMode::kHomeOpen) &&
          last_mode_ == CommandMode::kTrack) {
        throw std::invalid_argument("home profile requires a completed hold first");
      }
      if (!request.at("q_target").is_array() || request.at("q_target").size() != 7) {
        throw std::invalid_argument("q_target must have seven elements");
      }
      command.target = request.at("q_target").get<Joints>();
      config_.control.check_target(command.target);
      command.gripper_width = request.at("gripper_width").get<double>();
      if (!std::isfinite(command.gripper_width) || command.gripper_width < 0.0 ||
          command.gripper_width > config_.hand.max_width) {
        throw std::invalid_argument("gripper_width is outside configured limits");
      }
    } else {
      command.mode = CommandMode::kHold;
      command.gripper_width = shared_.hand_width.load();
    }
    if (!shared_.commands.push(command)) {
      throw std::runtime_error("command queue is full");
    }
    if (command.mode == CommandMode::kHold && last_mode_ != CommandMode::kHold) {
      first_hold_sequence_ = sequence;
    }
    last_mode_ = command.mode;
    accepted_sequence_ = sequence;
    return {{"ok", true}, {"sequence", sequence}, {"pair_sequence", pair_sequence}};
  }

  bool remove_stale_socket() {
    struct stat before{};
    if (lstat(path_.c_str(), &before) != 0 || !S_ISSOCK(before.st_mode) ||
        before.st_uid != geteuid()) {
      return false;
    }
    // Also protect older daemons without our lock, including bound sockets that
    // have not called listen yet. Do not connect to or disturb an active server.
    std::ifstream sockets("/proc/net/unix");
    if (!sockets) {
      return false;
    }
    std::string line;
    std::getline(sockets, line);  // Header.
    while (std::getline(sockets, line)) {
      std::istringstream row(line);
      std::string field;
      for (int index = 0; index < 7; ++index) {
        row >> field;
      }
      std::string registered_path;
      std::getline(row >> std::ws, registered_path);
      struct stat registered{};
      if (registered_path == path_ ||
          (lstat(registered_path.c_str(), &registered) == 0 &&
           registered.st_dev == before.st_dev && registered.st_ino == before.st_ino)) {
        return false;
      }
    }
    if (sockets.bad()) {
      return false;
    }
    struct stat current{};
    if (lstat(path_.c_str(), &current) != 0 || current.st_dev != before.st_dev ||
        current.st_ino != before.st_ino) {
      return false;
    }
    if (unlink(path_.c_str()) != 0) {
      throw std::system_error(errno, std::generic_category(), "remove stale socket " + path_);
    }
    std::cerr << "removed stale Unix socket: " << path_ << '\n';
    return true;
  }

  void cleanup() noexcept {
    if (owns_path_) {
      struct stat current{};
      if (lstat(path_.c_str(), &current) == 0 && current.st_dev == bound_identity_.st_dev &&
          current.st_ino == bound_identity_.st_ino) {
        unlink(path_.c_str());
      }
    }
    if (listener_ >= 0) {
      close(listener_);
    }
    if (lock_fd_ >= 0) {
      close(lock_fd_);
    }
  }

  int lock_fd_{-1};
  bool owns_path_{false};
  struct stat bound_identity_{};
  int listener_{-1};
  std::string path_;
  const RuntimeConfig& config_;
  Shared& shared_;
  bool mock_{};
  std::string session_;
  std::string owner_;
  State latest_{};
  std::uint64_t accepted_sequence_{0};
  CommandMode last_mode_{CommandMode::kHold};
  std::uint64_t first_hold_sequence_{0};
};

Json read_json(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("cannot read config: " + path);
  }
  return Json::parse(stream);
}

void print_tool(const std::string& robot_ip) {
  franka::Robot robot(robot_ip, franka::RealtimeConfig::kIgnore);
  const auto state = robot.readOnce();
  std::cout << Json{{"m_ee", state.m_ee},
                    {"expected_tool",
                     {{"mass", state.m_ee},
                      {"center_of_mass", state.F_x_Cee},
                      {"inertia", state.I_ee},
                      {"transformation", state.F_T_NE}}},
                    {"active_transformation", state.F_T_EE}}
                   .dump(2)
            << '\n';
}

void home_hand(const std::string& robot_ip) {
  franka::Gripper hand(robot_ip);
  if (!hand.homing()) {
    throw std::runtime_error("Franka Hand homing failed");
  }
  const auto state = hand.readOnce();
  std::cout << Json{{"ok", true}, {"width", state.width}, {"max_width", state.max_width}}.dump(2)
            << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  try {
    std::string config_path;
    std::string socket_path;
    std::string robot_ip;
    std::string timing_log_path;
    bool mock = false;
    bool print_tool_only = false;
    bool home_hand_only = false;
    double hand_speed_override = 0.0;
    for (int index = 1; index < argc; ++index) {
      const std::string argument = argv[index];
      if (argument == "--config" && index + 1 < argc) {
        config_path = argv[++index];
      } else if (argument == "--socket" && index + 1 < argc) {
        socket_path = argv[++index];
      } else if (argument == "--robot" && index + 1 < argc) {
        robot_ip = argv[++index];
      } else if (argument == "--timing-log" && index + 1 < argc) {
        timing_log_path = argv[++index];
      } else if (argument == "--hand-speed" && index + 1 < argc) {
        const std::string value = argv[++index];
        std::size_t used = 0;
        hand_speed_override = std::stod(value, &used);
        if (used != value.size() || !std::isfinite(hand_speed_override) || hand_speed_override <= 0.0)
          throw std::invalid_argument("--hand-speed must be finite and positive (m/s)");
      } else if (argument == "--mock") {
        mock = true;
      } else if (argument == "--print-tool") {
        print_tool_only = true;
      } else if (argument == "--home-hand") {
        home_hand_only = true;
      } else {
        throw std::invalid_argument(
            "usage: dual_franka_arm_daemon --config FILE --socket PATH --robot IP [--mock] [--hand-speed M_PER_S] [--timing-log FILE] "
            "or --robot IP --print-tool/--home-hand");
      }
    }
    if (print_tool_only || home_hand_only) {
      if (robot_ip.empty() || print_tool_only == home_hand_only) {
        throw std::invalid_argument("select exactly one admin operation and provide --robot IP");
      }
      if (print_tool_only) {
        print_tool(robot_ip);
      } else {
        home_hand(robot_ip);
      }
      return 0;
    }
    if (config_path.empty() || socket_path.empty() || (!mock && robot_ip.empty())) {
      throw std::invalid_argument("--config and --socket are required; real mode also needs --robot");
    }

    Json raw_config = read_json(config_path);
    if (hand_speed_override > 0.0) raw_config["hand"]["speed"] = hand_speed_override;
    RuntimeConfig config(std::move(raw_config));
    std::cerr << "Franka Hand config: speed_m_s=" << config.hand.speed
              << " retarget_tolerance_m=" << config.hand.retarget_tolerance << '\n';
    std::cerr << "Joint boundary braking: margin_rad=" << config.control.boundary_margin_rad
              << " enabled=" << (config.control.boundary_margin_rad > 0.0) << '\n';
    Shared shared;
    std::ofstream timing_log;
    if (!timing_log_path.empty()) {
      timing_log.open(timing_log_path);
      if (!timing_log) throw std::runtime_error("cannot open timing log: " + timing_log_path);
      shared.callback_trace = std::make_unique<dual_franka_gello::CallbackTrace<4096>>();
    }
    Server server(socket_path, config, shared, mock);
    std::unique_ptr<HandBackend> hand =
        mock ? std::unique_ptr<HandBackend>(std::make_unique<MockHand>(config.hand))
             : std::unique_ptr<HandBackend>(std::make_unique<RealHand>(robot_ip, config.hand));
    shared.hand_width = hand->width();
    shared.hand_max_width = hand->max_width();
    shared.hand_state_time = hand->state_time();
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::signal(SIGPIPE, SIG_IGN);

    std::thread hand_feedback([&] { hand_feedback_loop(shared, *hand); });
    std::thread hand_dispatch([&] { hand_dispatch_loop(shared, *hand); });
    std::thread control([&] {
      pthread_setname_np(pthread_self(), "dfg-control");
      shared.control_tid = static_cast<int>(syscall(SYS_gettid));
      try {
        if (mock) {
          mock_control(shared, config);
        } else {
          real_control(shared, config, robot_ip);
        }
      } catch (const std::exception& error) {
        shared.fault = kControlFailure;
        shared.stop = true;
        shared.ready = false;
        shared.stopped = true;
        const double reported_at = now_s();
        std::ostringstream diagnostic;
        diagnostic << std::fixed << std::setprecision(6)
                  << "control failure: " << error.what()
                  << "\ncontrol diagnostics: monotonic_s=" << reported_at
                  << " control_exception_mono_s=" << shared.control_exception_s.load()
                  << " last_callback_enter_mono_s=" << shared.last_callback_enter_s.load()
                  << " max_host_callback_gap_s=" << shared.max_host_callback_gap_s.load()
                  << " max_callback_work_s=" << shared.max_callback_work_s.load()
                  << " callback_count=" << shared.callback_count.load()
                  << " max_callback_gap_s=" << shared.max_callback_gap_s.load()
                  << " last_callback_success_rate=" << shared.command_success_rate.load()
                  << '\n';
        std::cerr << diagnostic.str();
        if (const auto* failure = dynamic_cast<const franka::ControlException*>(&error)) {
          std::cerr << "control exception records: " << control_history(*failure).dump() << '\n';
        }
      }
      std::cerr << "control session summary: " << control_summary(shared, mock).dump() << '\n';
    });

    std::cout << "arm daemon listening at " << socket_path << " mock=" << std::boolalpha << mock
              << std::endl;
    while (!g_interrupted && !shared.stopped) {
      server.poll_once();
    }
    shared.stop = true;
    if (control.joinable()) {
      control.join();
    }
    // The joining thread has ordinary priority; no disk work in the RT thread.
    if (timing_log.is_open()) {
      write_callback_trace(timing_log, shared, mock, config.control);
      if (!timing_log) std::cerr << "callback trace write failed: " << timing_log_path << '\n';
    }
    if (hand_dispatch.joinable()) {
      hand_dispatch.join();
    }
    if (hand_feedback.joinable()) {
      hand_feedback.join();
    }
    return shared.fault == kNoFault ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
