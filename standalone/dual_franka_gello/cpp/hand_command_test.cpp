// Copyright 2026 The RPent Authors.
// SPDX-License-Identifier: Apache-2.0
// Exercise the production threaded hand backend with a blocking driver double.
// No RealHand<franka::Gripper> is constructed and no robot connection is opened.
#define main unused_arm_daemon_main
#include "arm_daemon.cpp"
#undef main

#include <future>
#include <map>
#include <vector>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

template <typename Predicate>
void await(Predicate predicate, const char* message) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!predicate()) {
    if (std::chrono::steady_clock::now() >= deadline) throw std::runtime_error(message);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

struct DriverState {
  std::mutex mutex;
  std::condition_variable changed;
  std::vector<double> targets;
  std::vector<bool> grasps;
  std::vector<double> speeds;
  double width{0.08};
  unsigned stops{0};
  bool moving{false};
  bool pause_dispatch{false};
  bool dispatch_entered{false};
  bool released{false};
  bool delay_stop_ack{false};
  bool stop_entered{false};
  bool stop_succeeds{true};
  unsigned failed_stops_remaining{0};
  std::atomic<bool> feedback_fails{false};
  bool feedback_paused{false};
  enum class Result { Success, Aborted, Failed, Network, False } result{Result::Success};
  Result cancellation_result{Result::Aborted};
};

class FakeGripper {
 public:
  static inline DriverState* current{};
  explicit FakeGripper(const std::string&) : state_(*current) {}
  franka::GripperState readOnce() {
    // Model the device-paced blocking read rather than a busy feedback loop.
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::unique_lock<std::mutex> lock(state_.mutex);
    state_.changed.wait(lock, [&] { return !state_.feedback_paused; });
    if (state_.feedback_fails) throw franka::NetworkException("feedback unavailable");
    franka::GripperState result{};
    result.width = state_.width;
    result.max_width = 0.08;
    return result;
  }
  bool move(double width, double speed) { return action(width, false, speed); }
  bool grasp(double width, double speed, double, double, double) { return action(width, true, speed); }
  bool stop() {
    std::unique_lock<std::mutex> lock(state_.mutex);
    state_.stop_entered = true;
    ++state_.stops;
    if (state_.failed_stops_remaining > 0) {
      --state_.failed_stops_remaining;
      return false;
    }
    if (state_.moving) {
      state_.released = true;
      state_.result = state_.cancellation_result;
    }
    state_.changed.notify_all();
    state_.changed.wait(lock, [&] { return !state_.delay_stop_ack; });
    return state_.stop_succeeds;
  }
 private:
  bool action(double width, bool grasp, double speed) {
    std::unique_lock<std::mutex> lock(state_.mutex);
    state_.dispatch_entered = true;
    state_.changed.notify_all();
    state_.changed.wait(lock, [&] { return !state_.pause_dispatch; });
    require(!state_.moving, "overlapping device actions");
    state_.targets.push_back(width);
    state_.grasps.push_back(grasp);
    state_.speeds.push_back(speed);
    state_.moving = true;
    state_.released = false;
    if (!state_.changed.wait_for(lock, std::chrono::seconds(3), [&] { return state_.released; })) {
      throw std::runtime_error("fake operation timed out");
    }
    state_.moving = false;
    switch (state_.result) {
      case DriverState::Result::Aborted:
        throw franka::CommandException("libfranka gripper: Command aborted!");
      case DriverState::Result::Failed:
        throw franka::CommandException("libfranka gripper: Command failed!");
      case DriverState::Result::Network:
        throw franka::NetworkException("command connection lost");
      case DriverState::Result::False:
        return false;
      default:
        state_.width = width;
        return true;
    }
  }
  DriverState& state_;
};

HandConfig config() {
  return HandConfig{0.08, 0.08, 20., 0.005, 0.005, 0.001, 0.0, true};
}

void wait_actions(DriverState& driver, std::size_t count) {
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.targets.size() >= count && driver.moving;
  }, "expected gripper action did not start");
}

void finish(DriverState& driver, DriverState::Result result) {
  std::lock_guard<std::mutex> lock(driver.mutex);
  driver.result = result;
  driver.released = true;
  driver.changed.notify_all();
}

// Capture complete log writes from the scheduler and executor concurrently.
class TimingCapture : public std::streambuf {
 public:
  TimingCapture() : previous_(std::cerr.rdbuf(this)) {}
  ~TimingCapture() override { std::cerr.rdbuf(previous_); }
  std::string text;
 protected:
  std::streamsize xsputn(const char* data, std::streamsize size) override {
    std::lock_guard<std::mutex> lock(mutex_);
    text.append(data, static_cast<std::size_t>(size));
    return size;
  }
  int overflow(int ch) override {
    if (ch != traits_type::eof()) {
      const char c = static_cast<char>(ch);
      xsputn(&c, 1);
    }
    return traits_type::not_eof(ch);
  }
 private:
  std::mutex mutex_;
  std::streambuf* previous_;
};

void test_timing_observations_and_cancellation() {
  DriverState driver;
  FakeGripper::current = &driver;
  TimingCapture capture;
  {
    RealHandImpl<FakeGripper> hand("fake", config());
    hand.set_target(0.04);
    wait_actions(driver, 1);
    {
      std::lock_guard<std::mutex> lock(driver.mutex);
      driver.width = 0.07;
    }
    await([&] { return hand.width() == 0.07; }, "motion feedback not published");
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    hand.hold();
    await([&] { return hand.hold_ready(); }, "timed hold not completed");
    hand.set_target(0.07);  // Already there: no movement observation is expected.
    wait_actions(driver, 2);
    finish(driver, DriverState::Result::Success);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    hand.hold();
    await([&] { return hand.hold_ready(); }, "second timed hold not completed");
  }
  std::istringstream lines(capture.text);
  std::string line;
  unsigned actions = 0, stops = 0, dispatches = 0;
  while (std::getline(lines, line)) {
    if (line.find("Franka Hand dispatch:") == 0) ++dispatches;
    const bool action = line.find("Franka Hand action:") == 0;
    const bool stop = line.find("Franka Hand stop:") == 0;
    if (!action && !stop) continue;
    std::map<std::string, double> values;
    std::istringstream fields(line);
    std::string field;
    while (fields >> field) {
      const auto equals = field.find('=');
      if (equals == std::string::npos) continue;
      try { values[field.substr(0, equals)] = std::stod(field.substr(equals + 1)); }
      catch (const std::invalid_argument&) {}
    }
    require(values.at("api_return_mono_s") >= values.at("api_enter_mono_s"),
            "API timestamps reversed");
    if (action) {
      ++actions;
      require(values.at("selected_mono_s") >= values.at("intent_mono_s"), "intent ordering");
      require(values.at("api_enter_mono_s") >= values.at("selected_mono_s"), "dispatch ordering");
      require(values.at("classified_mono_s") >= values.at("api_return_mono_s"), "completion ordering");
      require(values.at("intent_to_selected_s") >= 0 && values.at("selected_to_api_s") >= 0,
              "negative wait");
      if (actions == 1) {
        require(values.at("motion_observed") == 1, "motion observation missing");
        require(values.at("api_to_first_motion_s") >= 0, "motion precedes API");
        require(values.at("first_motion_mono_s") <= values.at("api_return_mono_s"), "late motion attributed");
        require(values.at("feedback_samples") > 0, "feedback count missing");
        require(values.at("stop_acknowledged") == 1, "stop correlation missing");
      } else {
        require(values.at("motion_observed") == 0 && values.at("api_to_first_motion_s") == -1,
                "no movement must not be reported as zero latency");
      }
    } else {
      ++stops;
      require(values.at("api_enter_mono_s") >= values.at("cancel_requested_mono_s"), "stop ordering");
      require(values.at("cancel_to_stop_api_s") >= 0, "negative stop wait");
    }
  }
  require(actions == 2 && dispatches == 2 && stops >= 2, "timing events missing");
}

void test_small_retraction_finishes_then_uses_latest(bool opening) {
  DriverState driver;
  const auto mapped = [opening](double w) { return opening ? 0.08 - w : w; };
  driver.width = mapped(0.08);
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(mapped(0.04));
  wait_actions(driver, 1);
  hand.set_target(mapped(0.0415));
  hand.set_target(mapped(0.0419));
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.width = mapped(0.0405);  // Permitted small overrun of the newer target.
  }
  await([&] { return hand.width() == mapped(0.0405); }, "updated feedback missing");
  hand.set_target(mapped(0.0419));  // Heartbeat must not revoke the accepted retreat.
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  bool coalesced;
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    coalesced = driver.stops == 0 && driver.targets.size() == 1;
  }
  finish(driver, DriverState::Result::Success);
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(coalesced, "bounded forward retraction issued an unnecessary stop");
    require(driver.targets.back() == mapped(0.0419), "post-completion correction was not latest");
  }
  hand.hold();
  await([&] { return hand.hold_ready(); }, "retarget optimization delayed HOLD");
}

void test_hold_cancels_deferred_retraction() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  hand.set_target(0.0415);
  hand.hold();
  await([&] { return hand.hold_ready(); }, "deferred retreat suppressed HOLD");
  std::lock_guard<std::mutex> lock(driver.mutex);
  require(driver.stops >= 1 && driver.targets.size() == 1 && !driver.moving,
          "HOLD waited for deferred target or dispatched it");
}

// Each case must cancel even though a small forward retraction normally coalesces.
void test_retraction_cancellation_cases(int mode) {
  DriverState driver;
  FakeGripper::current = &driver;
  auto cfg = config();
  if (mode == 3) cfg.retarget_tolerance = 0.0;
  RealHandImpl<FakeGripper> hand("fake", cfg);
  hand.set_target(0.04);
  wait_actions(driver, 1);
  if (mode == 0) {  // Target is behind the current measured closing position.
    {
      std::lock_guard<std::mutex> lock(driver.mutex);
      driver.width = 0.041;
    }
    await([&] { return hand.width() == 0.041; }, "reverse-case feedback missing");
  } else if (mode == 1) {
    {
      std::lock_guard<std::mutex> lock(driver.mutex);
      driver.feedback_paused = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
  } else if (mode == 2 || mode == 4) {
    hand.set_target(0.0415);
  }
  hand.set_target(mode == 2 ? 0.0425 : mode == 4 ? 0.0 : 0.0415);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.feedback_paused = false;
    driver.changed.notify_all();
  }
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.stops >= 1, "reverse/stale/large/disabled/mode-change failed to cancel");
    require(driver.targets.size() == 2, "cancellation started overlapping extra actions");
  }
  hand.shutdown();
}

class PausedDispatchLog : public std::streambuf {
 public:
  PausedDispatchLog() : previous_(std::cerr.rdbuf(this)) {}
  ~PausedDispatchLog() override { std::cerr.rdbuf(previous_); }
  std::atomic<bool> paused{false};
  void release() { std::lock_guard<std::mutex> lock(mutex_); released_ = true; changed_.notify_all(); }
 protected:
  std::streamsize xsputn(const char* data, std::streamsize size) override {
    if (std::string(data, size).find("Franka Hand dispatch:") == 0 && !paused.exchange(true)) {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [&] { return released_; });
    }
    return previous_->sputn(data, size);
  }
  int overflow(int ch) override { return previous_->sputc(static_cast<char>(ch)); }
 private:
  std::streambuf* previous_;
  std::mutex mutex_;
  std::condition_variable changed_;
  bool released_{false};
};

void test_queued_action_withdrawn_before_api(bool hold) {
  DriverState driver;
  FakeGripper::current = &driver;
  PausedDispatchLog log;
  RealHandImpl<FakeGripper> hand("fake", config());
  try {
    hand.set_target(0.04);
    await([&] { return log.paused.load(); }, "executor did not reach queued stage");
    if (hold) hand.hold();
    else hand.set_target(0.06);
    if (hold) await([&] { return hand.hold_ready(); }, "queued HOLD failed to settle");
    log.release();
    if (hold) {
      hand.shutdown();
      std::lock_guard<std::mutex> lock(driver.mutex);
      require(driver.targets.empty(), "withdrawn action entered API after HOLD");
    } else {
      wait_actions(driver, 1);
      {
        std::lock_guard<std::mutex> lock(driver.mutex);
        require(driver.targets.front() == 0.06 && driver.stops == 0,
                "queued retarget sent old command or unnecessary stop");
      }
      hand.shutdown();
    }
  } catch (...) {
    log.release();
    throw;
  }
}

void test_hand_speed_reaches_move_and_grasp() {
  DriverState driver;
  FakeGripper::current = &driver;
  auto cfg = config();
  cfg.speed = 0.06;
  RealHandImpl<FakeGripper> hand("fake", cfg);
  hand.set_target(0.04);
  wait_actions(driver, 1);
  finish(driver, DriverState::Result::Success);
  hand.set_target(0.0);
  wait_actions(driver, 2);
  hand.shutdown();
  std::lock_guard<std::mutex> lock(driver.mutex);
  require(driver.speeds.size() == 2 && driver.speeds[0] == 0.06 && driver.speeds[1] == 0.06,
          "configured speed did not reach both move and grasp");
}

void test_retarget_and_hold(double initial_width) {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(initial_width);
  wait_actions(driver, 1);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.delay_stop_ack = true;
  }
  auto replacement = std::async(std::launch::async, [&] { hand.set_target(0.06); });
  bool stopped_before_ack = false;
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    stopped_before_ack = driver.stop_entered && !driver.moving;
    return stopped_before_ack;
  }, "cancelled action did not return before delayed stop ACK");
  const bool producer_returned = replacement.wait_for(std::chrono::milliseconds(100)) ==
                                 std::future_status::ready;
  // These updates must be accepted while stop is blocked, then coalesced.
  hand.set_target(0.07);
  hand.set_target(0.065);
  bool premature_command;
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    premature_command = driver.targets.size() != 1;
    driver.delay_stop_ack = false;
    driver.changed.notify_all();
  }
  replacement.get();
  require(producer_returned, "set_target blocked on a device stop");
  require(!premature_command, "new target started before old stop acknowledged");
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.back() == 0.065, "restart used a target cached before stop");
    require(driver.stops == 1, "completed old action received another stop after its ACK");
  }
  require(!hand.faulted(), "locally cancelled move/grasp must not fault");
  hand.hold();
  await([&] { return hand.hold_ready(); }, "hold did not complete after cancellation");
  require(!hand.faulted(), "hold cancellation must not fault");
  hand.set_target(0.04);
  wait_actions(driver, 3);
  hand.shutdown();
  require(!hand.faulted(), "shutdown cancellation must not fault");
}

void test_external_error(DriverState::Result result) {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  finish(driver, result);
  await([&] { return hand.faulted(); }, "unsolicited command failure was swallowed");
}

void test_cancel_does_not_hide_other_errors(DriverState::Result result) {
  DriverState driver;
  driver.cancellation_result = result;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  hand.set_target(0.06);
  await([&] { return hand.faulted(); }, "new target hid a non-abort exception");
  std::lock_guard<std::mutex> lock(driver.mutex);
  require(driver.targets.size() == 1, "driver continued after real command failure");
}

void test_feedback_failure() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  driver.feedback_fails = true;
  await([&] { return hand.faulted(); }, "feedback failure was swallowed");
}

void test_stop_failure() {
  DriverState driver;
  driver.stop_succeeds = false;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  hand.set_target(0.06);
  await([&] { return hand.faulted(); }, "failed stop acknowledgement was not published");
  require(!hand.hold_ready(), "failed stop reported hold ready");
}
// Exercise the entire reader -> shared state path while a real backend stop blocks.
// mode: 0 = fresh packets, 1 = stalled reader, 2 = failed reader.
void test_feedback_publication_during_stop(int mode) {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  Shared shared;
  std::thread feedback([&] { hand_feedback_loop(shared, hand); });
  std::thread dispatcher([&] { hand_dispatch_loop(shared, hand); });
  const auto cleanup = [&] {
    shared.stop = true;
    {
      std::lock_guard<std::mutex> lock(driver.mutex);
      driver.delay_stop_ack = false;
      driver.feedback_paused = false;
      driver.changed.notify_all();
    }
    dispatcher.join();
    feedback.join();
  };
  try {
    await([&] { return shared.hand_state_time.load() > 0; }, "no initial shared feedback");
    shared.hand_hold = false;
    shared.hand_target_width = 0.04;
    shared.hand_sequence = 1;
    wait_actions(driver, 1);
    {
      std::lock_guard<std::mutex> lock(driver.mutex);
      driver.delay_stop_ack = true;
    }
    shared.hand_target_width = 0.06;
    shared.hand_sequence = 2;
    await([&] {
      std::lock_guard<std::mutex> lock(driver.mutex);
      return driver.stop_entered;
    }, "dispatcher did not enter blocked stop");

    if (mode == 2) {
      driver.feedback_fails = true;
      await([&] { return shared.fault.load() == kHandFailure; },
            "reader failure not published while dispatcher blocked");
      require(shared.stop, "reader failure must stop the arm");
    } else {
      if (mode == 1) {
        std::lock_guard<std::mutex> lock(driver.mutex);
        driver.feedback_paused = true;
      }
      // Allow an in-flight read to finish, then measure beyond the actual 0.5 s limit.
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const double original = shared.hand_state_time.load();
      const double deadline = now_s() + 0.60;
      bool always_fresh = true;
      while (now_s() < deadline) {
        always_fresh = always_fresh && now_s() - shared.hand_state_time.load() < 0.5;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if (mode == 0) {
        require(always_fresh && shared.hand_state_time.load() > original,
                "fresh reader feedback became stale behind blocked dispatcher");
      } else {
        require(shared.hand_state_time.load() == original,
                "publisher refreshed the timestamp of cached feedback");
        require(now_s() - shared.hand_state_time.load() > 0.5,
                "genuine reader stall did not remain visible as stale");
      }
      require(shared.fault.load() == kNoFault, "unexpected backend fault");
    }
  } catch (...) {
    cleanup();
    throw;
  }
  cleanup();
}

void test_stop_before_blocking_action_dispatch() {
  DriverState driver;
  driver.pause_dispatch = true;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.dispatch_entered;
  }, "worker did not select its action");
  // First stop arrives before the fake device starts moving.
  hand.set_target(0.06);
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.stop_entered;
  }, "stop did not precede delayed dispatch");
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.pause_dispatch = false;
    driver.changed.notify_all();
  }
  wait_actions(driver, 1);
  // The cancellation scheduler must retry without any target heartbeat.
  wait_actions(driver, 2);
  require(!hand.faulted(), "start/stop race faulted the Hand backend");
  hand.hold();
  await([&] { return hand.hold_ready(); }, "Hand did not settle after dispatch race");
  hand.shutdown();
}


void test_near_closed_jitter_remains_one_grasp() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  // Recorded right-hand target just before the failed grasp (metres).
  hand.set_target(2.0923e-06);
  wait_actions(driver, 1);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.grasps.back() && driver.targets.back() == 0.0,
            "near-zero target was sent as a move rather than canonical closed grasp");
  }
  for (double target : {0.0, 1.15877e-06, 0.0005, 0.001, 0.0}) {
    hand.set_target(target);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.size() == 1 && driver.stops == 0,
            "closed-range jitter cancelled or restarted grasp");
  }
  finish(driver, DriverState::Result::Success);
  for (double target : {2.0923e-06, 0.0, 0.0005}) {
    hand.set_target(target);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.size() == 1 && driver.stops == 0,
            "completed grasp was retried by closed-range jitter");
  }
  hand.set_target(0.02);
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(!driver.grasps.back(), "opening did not leave grasp mode");
  }
  hand.shutdown();
}

void test_same_direction_coalesces_without_stop(bool opening) {
  DriverState driver;
  const auto target = [opening](double width) { return opening ? 0.08 - width : width; };
  driver.width = target(0.08);
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(target(0.06));
  wait_actions(driver, 1);
  hand.set_target(target(0.05));
  hand.set_target(target(0.04));
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.stops == 0 && driver.targets.size() == 1,
            "same-direction extension stopped the current action");
  }
  finish(driver, DriverState::Result::Success);
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.back() == target(0.04) && driver.stops == 0,
            "completion did not dispatch the latest extension directly");
  }
  hand.shutdown();
}

void test_deadband_uses_dispatched_target() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.06);
  wait_actions(driver, 1);
  finish(driver, DriverState::Result::Success);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  hand.set_target(0.0596);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  hand.set_target(0.0592);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.size() == 1, "sub-deadband jitter was dispatched");
  }
  hand.set_target(0.0588);
  wait_actions(driver, 2);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.back() == 0.0588 && driver.stops == 0,
            "small accumulated updates were compared to cached intent");
  }
  hand.shutdown();
}

void test_mode_change_bypasses_deadband_and_false_grasp_has_no_fallback() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.00125);
  wait_actions(driver, 1);
  hand.set_target(0.00075);  // Only 0.5 mm, but enters the 1 mm closed region.
  wait_actions(driver, 2);
  finish(driver, DriverState::Result::False);
  for (int i = 0; i < 8; ++i) {
    hand.set_target(0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  require(!hand.faulted(), "unsuccessful grasp should report its result without a fallback move");
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.targets.size() == 2, "closed heartbeat retried grasp or appended move");
  }
  hand.set_target(0.00125);  // Leaving the closed region resumes move.
  wait_actions(driver, 3);
  hand.shutdown();
}

void test_hold_heartbeats_stop_once_and_resume_same_target() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  hand.hold();
  await([&] { return hand.hold_ready(); }, "hold did not settle");
  unsigned stops;
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    stops = driver.stops;
  }
  for (int i = 0; i < 8; ++i) {
    hand.hold();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    require(driver.stops == stops, "held heartbeat repeated the stop task");
  }
  hand.set_target(0.04);
  wait_actions(driver, 2);
  hand.shutdown();
}

void test_hold_waits_for_stop_ack_and_completion() {
  DriverState driver;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.delay_stop_ack = true;
  }
  hand.hold();
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.stop_entered && !driver.moving;
  }, "hold did not cancel the old action");
  const bool premature = hand.hold_ready();
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.delay_stop_ack = false;
    driver.changed.notify_all();
  }
  require(!premature, "HOLD acknowledged before device stop ACK");
  await([&] { return hand.hold_ready(); }, "hold did not complete after stop ACK");
  hand.shutdown();
}

void test_shutdown_cancels_action_dispatched_after_stop() {
  DriverState driver;
  driver.pause_dispatch = true;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.dispatch_entered;
  }, "shutdown test did not select action");
  auto stopping = std::async(std::launch::async, [&] { hand.shutdown(); });
  await([&] {
    std::lock_guard<std::mutex> lock(driver.mutex);
    return driver.stop_entered;
  }, "shutdown did not stop pending action");
  {
    std::lock_guard<std::mutex> lock(driver.mutex);
    driver.pause_dispatch = false;
    driver.changed.notify_all();
  }
  require(stopping.wait_for(std::chrono::seconds(2)) == std::future_status::ready,
          "shutdown failed to cancel late dispatch");
  stopping.get();
  require(!hand.faulted(), "shutdown cancellation was reported as fault");
}

void test_failed_stop_keeps_servicing_cancellation() {
  DriverState driver;
  driver.failed_stops_remaining = 1;
  FakeGripper::current = &driver;
  RealHandImpl<FakeGripper> hand("fake", config());
  hand.set_target(0.04);
  wait_actions(driver, 1);
  hand.set_target(0.06);
  await([&] { return hand.faulted(); }, "failed stop was not reported");
  hand.shutdown();
  std::lock_guard<std::mutex> lock(driver.mutex);
  require(!driver.moving && driver.stops >= 2, "failed stop abandoned the blocking action");
  require(driver.targets.size() == 1, "fault allowed another target to start");
}

class DelayedHoldHand final : public HandBackend {
 public:
  std::mutex mutex;
  std::condition_variable changed;
  unsigned calls{0}, released{0};
  void set_target(double) override {}
  void hold() override {
    std::unique_lock<std::mutex> lock(mutex);
    const auto call = ++calls;
    changed.notify_all();
    changed.wait(lock, [&] { return released >= call; });
  }
  void shutdown() noexcept override {}
  bool hold_ready() const noexcept override { return true; }
  bool faulted() const noexcept override { return false; }
  double width() const noexcept override { return .08; }
  double max_width() const noexcept override { return .08; }
  bool is_grasped() const noexcept override { return false; }
  double state_time() const noexcept override { return now_s(); }
};

void test_hold_ack_does_not_cover_undispatched_epoch() {
  Shared shared;
  DelayedHoldHand hand;
  shared.hand_hold = true;
  shared.hand_stop_epoch = 1;
  shared.hand_sequence = 1;
  std::thread dispatcher([&] { hand_dispatch_loop(shared, hand); });
  auto cleanup = [&] {
    shared.stop = true;
    {
      std::lock_guard<std::mutex> lock(hand.mutex);
      hand.released = 100;
      hand.changed.notify_all();
    }
    dispatcher.join();
  };
  try {
    await([&] {
      std::lock_guard<std::mutex> lock(hand.mutex);
      return hand.calls == 1;
    }, "first hold not dispatched");
    shared.hand_stop_epoch = 2;
    shared.hand_sequence = 2;
    {
      std::lock_guard<std::mutex> lock(hand.mutex);
      hand.released = 1;
      hand.changed.notify_all();
    }
    await([&] {
      std::lock_guard<std::mutex> lock(hand.mutex);
      return hand.calls == 2;
    }, "second hold not dispatched");
    require(shared.hand_stop_ack == 1, "old hold ACK covered an uncompleted epoch");
  } catch (...) {
    cleanup();
    throw;
  }
  cleanup();
}

void test_control_history_preserves_robot_samples() {
  std::vector<franka::Record> samples(2);
  samples[0].state.time = franka::Duration(1000);
  samples[0].state.control_command_success_rate = 0.75;
  samples[0].state.robot_mode = franka::RobotMode::kMove;
  samples[0].state.dq[3] = 0.125;
  samples[0].command.torques.tau_J[3] = 2.0;
  samples[1].state.time = franka::Duration(1003);
  samples[1].state.control_command_success_rate = 0.0;
  samples[1].state.robot_mode = franka::RobotMode::kReflex;
  const auto history = control_history(franka::ControlException("test", samples));
  require(history.size() == 2, "exception history lost samples");
  require(history[0]["robot_time_ms"] == 1000 && history[1]["robot_time_ms"] == 1003,
          "robot timestamps were replaced by host time");
  require(history[0]["control_command_success_rate"] == 0.75 &&
          history[1]["control_command_success_rate"] == 0.0,
          "exception history must preserve raw rates, including terminal zero");
  require(history[0]["dq"][3] == 0.125 && history[0]["tau_command"][3] == 2.0,
          "state/command association was lost");
  require(history[1]["robot_mode"] == static_cast<int>(franka::RobotMode::kReflex),
          "reflex transition was lost");
  require(control_history(franka::ControlException("empty")).empty(),
          "empty control history fabricated samples");
}

void test_host_timing_distinguishes_wait_from_callback_work() {
  Shared shared;
  record_callback_entry(shared, 10.0);
  record_callback_exit(shared, 10.0, 10.0001);
  record_callback_entry(shared, 10.060);
  record_callback_exit(shared, 10.060, 10.0602);
  // A later short interval must not erase the recorded interruption.
  record_callback_entry(shared, 10.061);
  record_callback_exit(shared, 10.061, 10.0611);
  require(std::abs(shared.max_host_callback_gap_s - 0.060) < 1e-9,
          "host callback interruption was not retained");
  require(std::abs(shared.max_callback_work_s - 0.0002) < 1e-9,
          "waiting time was misreported as callback computation");
  require(shared.last_callback_enter_s == 10.061, "callback entry timestamp missing");
  require(shared.max_callback_gap_s == 0.0,
          "host timing must not overwrite robot-period diagnostics");
}

void test_home_open_keeps_home_arm_profile() {
  ControllerConfig cfg;
  cfg.lower.fill(-2.0);
  cfg.upper.fill(2.0);
  cfg.max_velocity.fill(0.7);
  TorqueFollower follower(cfg, Joints{});
  Shared shared;
  double last = 0.0;
  Command command;
  command.target[6] = 0.1;
  command.gripper_width = 0.08;
  command.sequence = 1;
  command.mode = CommandMode::kHome;
  apply_command(shared, follower, command, last);
  require(shared.hand_hold, "arm return must freeze the Hand");
  command.sequence = 2;
  command.mode = CommandMode::kHomeOpen;
  apply_command(shared, follower, command, last);
  follower.update();
  require(!shared.hand_hold && shared.hand_target_width == 0.08,
          "home-open did not release the Hand to its open target");
  require(std::abs(follower.reference()[6] - 0.0005) < 1e-9,
          "home-open changed the arm to the teleop motion profile");
  command.sequence = 3;
  command.mode = CommandMode::kHold;
  apply_command(shared, follower, command, last);
  require(shared.hand_hold && shared.hand_stop_epoch == 3,
          "ending home-open must establish a fresh Hand hold epoch");
}

void test_hold_epoch_survives_heartbeats() {
  ControllerConfig cfg;
  cfg.lower.fill(-2.0);
  cfg.upper.fill(2.0);
  TorqueFollower follower(cfg, Joints{});
  Shared shared;
  double last = 0;
  Command cmd;
  cmd.mode = CommandMode::kTrack;
  cmd.sequence = 1;
  apply_command(shared, follower, cmd, last);
  cmd.mode = CommandMode::kHold;
  cmd.sequence = 2;
  apply_command(shared, follower, cmd, last);
  require(shared.hand_stop_epoch == 2, "track-to-hold must request a Hand stop");
  shared.hand_stop_ack = 2;
  for (std::uint64_t i = 3; i < 50; ++i) {
    cmd.sequence = i;
    apply_command(shared, follower, cmd, last);
    require(hold_ready(shared), "hold heartbeat invalidated completed Hand stop");
  }
  cmd.mode = CommandMode::kHome;
  cmd.sequence = 50;
  apply_command(shared, follower, cmd, last);
  require(shared.hand_stop_epoch == 2, "home re-requested an already completed stop");
  cmd.mode = CommandMode::kTrack;
  cmd.sequence = 51;
  apply_command(shared, follower, cmd, last);
  cmd.mode = CommandMode::kHold;
  cmd.sequence = 52;
  apply_command(shared, follower, cmd, last);
  require(shared.hand_stop_epoch == 52 && !hold_ready(shared),
          "new hold reused a previous stop acknowledgement");
}

}  // namespace

int main() {
  try {
    test_home_open_keeps_home_arm_profile();
    test_control_history_preserves_robot_samples();
    test_host_timing_distinguishes_wait_from_callback_work();
    test_small_retraction_finishes_then_uses_latest(false);
    test_small_retraction_finishes_then_uses_latest(true);
    for (int mode = 0; mode < 5; ++mode) test_retraction_cancellation_cases(mode);
    test_queued_action_withdrawn_before_api(false);
    test_queued_action_withdrawn_before_api(true);
    test_hand_speed_reaches_move_and_grasp();
    test_hold_cancels_deferred_retraction();
    test_timing_observations_and_cancellation();
    test_near_closed_jitter_remains_one_grasp();
    test_same_direction_coalesces_without_stop(false);
    test_same_direction_coalesces_without_stop(true);
    test_deadband_uses_dispatched_target();
    test_mode_change_bypasses_deadband_and_false_grasp_has_no_fallback();
    test_hold_heartbeats_stop_once_and_resume_same_target();
    test_hold_waits_for_stop_ack_and_completion();
    test_shutdown_cancels_action_dispatched_after_stop();
    test_failed_stop_keeps_servicing_cancellation();
    test_stop_before_blocking_action_dispatch();
    test_hold_epoch_survives_heartbeats();
    test_hold_ack_does_not_cover_undispatched_epoch();
    test_retarget_and_hold(0.04);
    test_retarget_and_hold(0.0);  // Blocking grasp follows the same cancellation path.
    test_external_error(DriverState::Result::Aborted);
    test_external_error(DriverState::Result::Failed);
    test_external_error(DriverState::Result::Network);
    test_external_error(DriverState::Result::False);
    test_cancel_does_not_hide_other_errors(DriverState::Result::Failed);
    test_cancel_does_not_hide_other_errors(DriverState::Result::Network);
    test_feedback_failure();
    test_stop_failure();
    test_feedback_publication_during_stop(0);
    test_feedback_publication_during_stop(1);
    test_feedback_publication_during_stop(2);
    std::cout << "hand_command_test: 40 scenarios passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
