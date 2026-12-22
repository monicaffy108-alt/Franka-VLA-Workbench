// Copyright 2026 The RPent Authors. Apache-2.0.
#pragma once
#include "core.hpp"

namespace pi05 {
inline constexpr const char* kDroidActionContract = "droid_measured_anchor_binary_gripper_v4";
enum class TaskStatus { Idle, Running, Holding, Succeeded, Cancelled, Failed };
inline const char* task_status_name(TaskStatus status) {
  switch (status) {
    case TaskStatus::Idle: return "idle";
    case TaskStatus::Running: return "running";
    case TaskStatus::Holding: return "holding";
    case TaskStatus::Succeeded: return "succeeded";
    case TaskStatus::Cancelled: return "cancelled";
    default: return "failed";
  }
}

struct TaskReport {
  std::uint64_t sequence{0}, steps{0};
  TaskStatus status{TaskStatus::Idle};
  double translation_error{0}, rotation_error{0}, gripper_error{0}, joint_error{0};
  bool policy_waiting{false}; std::uint64_t policy_session{0}, reference_limited_steps{0};
  Joints policy_reference{}, policy_measured{}, policy_requested_delta{};

};

// One immutable record per attempted policy row. A full telemetry queue drops
// diagnostics only; it never gates motion or performs IO in the RT callback.
struct PolicyStepReport {
  std::uint64_t sequence{0}, step{0};
  double timestamp_s{0};
  std::array<double, 8> action{};
  Joints measured{}, velocity{}, requested_delta{}, raw_target{}, target{}, low_level_reference_before{};
  std::array<bool, 7> lead_limited{}, joint_limit_violation{};
  bool accepted{false};
};

// Owned exclusively by the control callback. Fixed-size storage; no socket IO,
// JSON, allocation or locks. Heartbeats are supplied by the external owner only.
class TaskExecutor {
  Command task_{};
  bool active_{false}, finishing_{false};
  TaskStatus result_{TaskStatus::Succeeded};
  bool reference_valid_{false}, policy_waiting_{false};
  std::uint64_t policy_session_{0}, reference_limited_steps_{0};
  Joints policy_reference_{}, policy_measured_{}, policy_delta_{};
  double policy_wait_until_{0};

  std::size_t index_{0};
  double finish_at_{0};
  double started_{0}, next_{0}, settled_{0}, progress_at_{0}, best_{0};
 public:
  template<class Shared, class Controller>
  void hold(Shared& s, Controller& motion) {
    reference_valid_ = policy_waiting_ = false; policy_session_ = 0;
    motion.hold(); s.holding = true; s.arm_held = motion.hold_ready();
    const auto epoch = s.grip_sequence.load() + 1;
    s.grip_stop_epoch = epoch; s.grip_hold = true; s.grip_sequence = epoch;
  }
  template<class Shared, class Controller>
  void apply(Shared& s, Controller& motion, const Joints& q, double width, bool home) {
    motion.target(q, home); s.holding = false; s.arm_held = false;
    // Home freezes the gripper, just as the legacy home profile does.
    if (!home) {
      const bool changed = s.grip_hold.load() || s.grip_sequence.load() == 0 ||
                           s.grip_target.load() != width;
      s.grip_hold = false; s.grip_target = width;
      if (changed) s.grip_sequence.fetch_add(1);
    }
  }
  template<class Shared, class Controller>
  void tick(Shared& s, Controller& motion, const Config& cfg,
            const Joints& measured, const Joints& dq, const Transform& pose, double now) {
    auto publish = [&] {
      s.task_reports.push({s.task_sequence.load(), s.task_steps.load(), s.task_status.load(),
                          s.translation_error.load(), s.rotation_error.load(), s.gripper_error.load(), s.joint_error.load(),
                          policy_waiting_, policy_session_, reference_limited_steps_,
                          policy_reference_, policy_measured_, policy_delta_});
    };
    auto fail = [&](int fault) {
      if (s.fault.load() == 0) s.fault = fault;
      s.stop = true; s.task_status = TaskStatus::Failed;
      active_ = finishing_ = reference_valid_ = policy_waiting_ = false; policy_session_ = 0;
    };
    // Even an idle claimed session expires. State reads and task execution do
    // not renew this deadline; an expired session cannot be revived.
    if (now - s.owner_heartbeat.load() > cfg.session_timeout) fail(5);
    if (now - s.gripper_time.load() > cfg.gripper_timeout) fail(6);
    if (s.stop.load()) { if (active_ || finishing_) fail(2); motion.stop(); publish(); return; }
    if (policy_waiting_ && now >= policy_wait_until_) fail(7);
    if (s.stop.load()) { motion.stop(); publish(); return; }
    Command incoming;
    while (s.commands.pop(incoming)) {
      if (now - incoming.received_s > cfg.command_timeout) { fail(1); break; }
      if (incoming.mode != CommandMode::Hold && incoming.step_count != 0) {
        const bool continuing = policy_waiting_ && incoming.policy_session != 0 &&
                                incoming.policy_session == policy_session_;
        if (!continuing) reference_valid_ = false;
      } else if (incoming.mode != CommandMode::Hold) {
        reference_valid_ = false;
      }
      policy_waiting_ = false; policy_session_ = incoming.policy_session;
      task_ = incoming; s.task_replaceable = task_.replaceable; s.task_sequence = incoming.sequence;
      s.applied_sequence = incoming.sequence; s.armed = true;
      active_ = finishing_ = false; settled_ = 0;
      if (incoming.mode == CommandMode::Hold) {
        hold(s, motion); finishing_ = true; finish_at_ = now; result_ = TaskStatus::Cancelled;
        s.task_status = TaskStatus::Holding;
      } else {
        s.translation_error = 0; s.rotation_error = 0; s.gripper_error = 0; s.joint_error = 0;
        active_ = true; started_ = progress_at_ = now; next_ = now;
        best_ = std::numeric_limits<double>::infinity(); index_ = 0;
        s.task_steps = 0; reference_limited_steps_ = 0; s.task_status = TaskStatus::Running;
        if (task_.step_count == 0)
          apply(s, motion, task_.target, task_.width, task_.mode == CommandMode::Home);
      }
    }
    if (active_) {
      if (now - started_ > task_.timeout_s) { fail(7); }
      else if (task_.duration_s > 0) {
        if (now - started_ >= task_.duration_s) {
          hold(s, motion); active_ = false; finishing_ = true; finish_at_ = now;
          result_ = TaskStatus::Succeeded; s.task_status = TaskStatus::Holding;
        }
      }
      else if (task_.step_count != 0) {
        if (now >= next_) {
          if (index_ == task_.step_count) {
            active_ = false; finishing_ = true; finish_at_ = now;
            result_ = TaskStatus::Succeeded; s.task_status = TaskStatus::Holding;
            if (task_.policy_session != 0) {
              // Normal synchronous re-observation is not a gripper stop. The
              // next row re-anchors to measured joints; keep the wait deadline.
              motion.hold(); s.holding = true; s.arm_held = motion.hold_ready();
              policy_waiting_ = true; policy_wait_until_ = now + task_.policy_wait_timeout_s;
            } else {
              hold(s, motion);
            }
          } else if (now - next_ > task_.period_s) {
            fail(8); // Never replay a burst of missed policy actions.
          } else {
            const auto& row = task_.actions[index_];
            Joints target; bool limited = false, valid = true;
            PolicyStepReport trace;
            trace.sequence = task_.sequence; trace.step = index_ + 1; trace.timestamp_s = now;
            trace.action = row; trace.measured = measured; trace.velocity = dq;
            trace.low_level_reference_before = motion.position();
            policy_measured_ = measured;
            for (std::size_t i = 0; i < 7; ++i) {
              // Sample the current measured joints once for each new row.
              // Keep the DROID unit decode and existing lead/joint protections.
              policy_delta_[i] = std::clamp(row[i], -1., 1.) * .2;
              const double requested = measured[i] + policy_delta_[i];
              const double lead = std::min(task_.reference_lead_rad, cfg.tracking[i]);
              target[i] = std::clamp(requested, measured[i]-lead, measured[i]+lead);
              trace.requested_delta[i] = policy_delta_[i]; trace.raw_target[i] = requested;
              trace.target[i] = target[i];
              trace.lead_limited[i] = std::abs(target[i]-requested) > 1e-10;
              trace.joint_limit_violation[i] = !std::isfinite(target[i]) || target[i] < cfg.lower[i] || target[i] > cfg.upper[i];
              limited = limited || trace.lead_limited[i];
              valid = valid && !trace.joint_limit_violation[i];
            }
            trace.accepted = valid;
            if (!s.policy_steps.push(trace)) s.policy_steps_dropped.fetch_add(1);
            if (!valid) { fail(4); }
            else {
              policy_reference_ = target; reference_valid_ = true;
              if (limited) ++reference_limited_steps_;
              const double width = row[7] > .5 ? 0. : cfg.gripper_max;
              apply(s, motion, target, width, false);
              ++index_; s.task_steps = index_; next_ = started_ + index_ * task_.period_s;
            }
          }
        }
      } else {
        double error = 0, speed = 0, joint_error = 0;
        for (std::size_t i = 0; i < 7; ++i) {
          joint_error = std::max(joint_error, std::abs(task_.target[i] - measured[i]));
          error = joint_error / task_.joint_tolerance;
          speed = std::max(speed, std::abs(dq[i]));
        }
        s.joint_error = joint_error;
        if (task_.cartesian) {
          double distance = 0, trace = 0;
          for (int i = 0; i < 3; ++i) {
            distance += std::pow(pose[12+i] - task_.pose[12+i], 2);
            for (int j = 0; j < 3; ++j) trace += pose[4*i+j] * task_.pose[4*i+j];
          }
          const double translation = std::sqrt(distance);
          const double rotation = std::acos(std::clamp((trace - 1.) / 2., -1., 1.));
          s.translation_error = translation; s.rotation_error = rotation;
          error = std::max(translation / task_.translation_tolerance,
                           rotation / task_.rotation_tolerance);
        }
        const double grip_error = std::abs(s.width.load() - task_.width);
        s.gripper_error = grip_error;
        if (task_.mode != CommandMode::Home)
          error = std::max(error, grip_error / task_.gripper_tolerance);
        if (error < best_ - .1) { best_ = error; progress_at_ = now; }
        if (error <= 1. && speed <= .01) {
          if (settled_ == 0) settled_ = now;
          if (now - settled_ >= .05) {
            hold(s, motion); active_ = false; finishing_ = true; finish_at_ = now;
            result_ = TaskStatus::Succeeded; s.task_status = TaskStatus::Holding;
          }
        } else {
          settled_ = 0;
          if (now - progress_at_ > task_.progress_timeout_s) fail(9);
        }
      }
    }
    // Feedback may move between policy ticks. Remove excess lead without
    // applying another delta; during waiting only rebind memory, not motion.
    if (reference_valid_ && !s.stop.load()) {
      Joints bounded = policy_reference_; bool changed = false;
      for (std::size_t i = 0; i < 7; ++i) {
        const double lead = std::min(task_.reference_lead_rad, cfg.tracking[i]);
        bounded[i] = std::clamp(bounded[i], measured[i]-lead, measured[i]+lead);
        if (bounded[i] < cfg.lower[i] || bounded[i] > cfg.upper[i]) { fail(4); break; }
        changed = changed || bounded[i] != policy_reference_[i];
      }
      if (!s.stop.load()) {
        policy_reference_ = bounded;
        if (changed && active_) motion.target(policy_reference_, false);
      }
    }
    if (finishing_ && now - finish_at_ > 2.) fail(7);
    if (finishing_ && !s.stop.load() && motion.hold_ready() &&
        (policy_waiting_ || (s.grip_hold.load() &&
         s.grip_stop_ack.load() >= s.grip_stop_epoch.load()))) {
      finishing_ = false; s.task_status = result_;
    }
    if (s.stop.load()) motion.stop();
    publish();
  }
};
} // namespace pi05
