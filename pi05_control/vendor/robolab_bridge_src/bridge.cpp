// Local Unix-socket bridge. Run beside the robot on a PREEMPT_RT Linux host.
// Only this C++ process owns the FCI connection. Explicit bridge startup may
// recover a prior Reflex state; homing remains an operator command.
#include "core.hpp"
#include "task_executor.hpp"
#include "robolab_motion.hpp"
#include <type_traits>
#include "tool_configuration.hpp"
#include "thread_placement.hpp"
#include "network_priority.hpp"
#include <chrono>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#ifdef PI05_MOCK_KINEMATICS
#include "cartesian_control/jacobian_calculator.h"
#endif
#ifdef PI05_WITH_FRANKA
#include <franka/robot.h>
#include <franka/model.h>
#include <franka/exception.h>
#include <franka/log.h>
#include "fault_history.hpp"
#include "robotiq_gripper.h"
#include <algorithm>
#include <franka/control_types.h>
#endif

using namespace pi05;
namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
struct Shared {
  std::atomic<bool> task_mode{false}, task_replaceable{false};
  std::atomic<double> owner_heartbeat{0};
  std::atomic<std::uint64_t> heartbeat_sequence{0}, task_sequence{0}, task_steps{0};
  std::atomic<TaskStatus> task_status{TaskStatus::Idle};
  std::atomic<double> translation_error{0}, rotation_error{0}, gripper_error{0}, joint_error{0};
  SpscQueue<Command, 8> commands;
  SpscQueue<TaskReport, 4096> task_reports;
  SpscQueue<PolicyStepReport, 256> policy_steps;
  std::atomic<std::uint64_t> policy_steps_dropped{0};
  SpscQueue<State, 4096> states;
  std::atomic<bool> stop{false}, stopped{false}, ready{false}, armed{false};
  std::atomic<int> fault{0};
  std::atomic<double> width{0}, gripper_time{0}, grip_target{0};
  std::atomic<std::uint64_t> grip_sequence{0};
  std::atomic<bool> holding{false}, arm_held{false}, grip_hold{false};
  std::atomic<std::uint64_t> grip_stop_epoch{0}, grip_stop_ack{0}, applied_sequence{0};
  std::atomic<std::uint64_t> callback_count{0}, callback_gap_count{0};
  std::atomic<double> max_callback_gap_s{0}, command_success_rate{0};
};
bool hold_ready(const Shared& s) {
  return s.holding && s.arm_held && s.grip_hold &&
      s.grip_stop_ack.load() >= s.grip_stop_epoch.load();
}
static_assert(std::atomic<double>::is_always_lock_free, "RT bridge requires lock-free doubles");
static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "RT bridge requires lock-free counters");

// Called from the RT loop, with fixed-size messages only.
template<class Controller>
bool update_commands(Shared& s, Controller& motion, double& last_command, const Config& cfg) {
  Command command;
  while (s.commands.pop(command)) {
    // Dequeued commands have their original arrival time; stalled processing
    // must never turn an old command into a fresh watchdog heartbeat.
    if (now_s() - command.received_s > cfg.command_timeout) {
      s.fault = 1; s.stop = true;
    }
    if (!s.stop.load()) {
      if (command.mode == CommandMode::Hold) motion.hold();
      else motion.target(command.target, command.mode == CommandMode::Home);
      s.holding = command.mode == CommandMode::Hold;
      s.arm_held = motion.hold_ready();
      last_command = command.received_s;
      s.armed = true;
      const bool freeze_gripper = command.mode != CommandMode::Track;
      if (freeze_gripper && !s.grip_hold.load()) s.grip_stop_epoch = command.sequence;
      s.grip_hold = freeze_gripper;
      s.grip_target.store(command.width);
      s.grip_sequence.store(command.sequence);
      s.applied_sequence = command.sequence;
    }
  }
  if (s.armed && now_s() - last_command > cfg.command_timeout) { s.fault = 1; s.stop = true; }
  if (s.stop) motion.stop();
  return s.stop;
}

template<class Controller>
void mock_control_impl(Shared& s, const Config& cfg) {
  Joints q{};
  for (std::size_t i = 0; i < 7; ++i) q[i] = (cfg.lower[i] + cfg.upper[i]) / 2;
  Controller motion(cfg, q);
  double last = 0;
  TaskExecutor executor;
  std::uint64_t count = 0;
  auto deadline = std::chrono::steady_clock::now();
  s.width = cfg.gripper_max; s.gripper_time = now_s();
  Transform pose{}; pose[0] = pose[5] = pose[10] = pose[15] = 1.;
  Jacobian jacobian{};
#ifdef PI05_MOCK_KINEMATICS
  robo_lab::JacobianCalculator kinematics;
  kinematics.set_franka_default_dh();
  const auto update_kinematics = [&] {
    const std::vector<double> joints(motion.position().begin(), motion.position().end());
    const auto transform = kinematics.compute_ee_transform(joints);
    const auto derivatives = kinematics.compute_jacobian(joints);
    std::copy_n(transform.data(), pose.size(), pose.begin());
    std::copy_n(derivatives.data(), jacobian.size(), jacobian.begin());
  };
  update_kinematics();
#endif
  while (!s.stopped) {
    if constexpr(std::is_same_v<Controller,RobolabMotion>)
      motion.synchronize(motion.position(),motion.velocity());
    if (s.task_mode) executor.tick(s, motion, cfg, motion.position(), motion.velocity(), pose, now_s());
    else update_commands(s, motion, last, cfg);
    const bool finished = motion.update();
    s.arm_held = motion.hold_ready();
    if (s.grip_hold) s.grip_stop_ack = s.grip_stop_epoch.load();
    else if (s.armed && !s.stop) s.width = s.grip_target.load();
    s.gripper_time = now_s();
#ifdef PI05_MOCK_KINEMATICS
    update_kinematics();
#endif
    s.states.push({motion.position(), motion.velocity(), pose, jacobian, motion.position(), {}, {}, {}, now_s(), ++count});
    s.ready = true;
    if (finished) break;
    deadline += std::chrono::milliseconds(1);
    std::this_thread::sleep_until(deadline);
  }
  s.stopped = true;
}

void mock_control(Shared& s, const Config& cfg) {
  if(cfg.raw.value("teleop_controller",std::string())=="robolab_torque") mock_control_impl<RobolabMotion>(s,cfg);
  else mock_control_impl<Motion>(s,cfg);
}

std::string fault_text(int code);

#ifdef PI05_WITH_FRANKA
void real_control(Shared& s, const Config& cfg, const std::string& ip) {
  if (!cfg.raw.value("hardware_verified", false))
    throw std::runtime_error("complete payload, gripper and tool calibration before real control");
  if (cfg.raw.at("gripper_type") != "robotiq_2f85")
    throw std::runtime_error("this fork requires Robotiq 2F-85");
  const int open_pos=cfg.raw.at("robotiq_open_position").get<int>();
  const int closed_pos=cfg.raw.at("robotiq_closed_position").get<int>();
  if (open_pos<0 || closed_pos>255 || open_pos>=closed_pos)
    throw std::runtime_error("invalid calibrated Robotiq position endpoints");
  if (cfg.gripper_speed>255 || cfg.gripper_force>255 ||
      std::floor(cfg.gripper_speed)!=cfg.gripper_speed || std::floor(cfg.gripper_force)!=cfg.gripper_force)
    throw std::runtime_error("Robotiq speed/force are integer register values 1..255");
  // Verify administrator-prepared networking before FCI/recovery/gripper setup.
  NetworkPriority network_priority(ip);
  // Verify control permission before opening FCI as well. Restore immediately
  // so workers created during initialization do not inherit realtime priority.
  { ScopedControlPriority permission_check; }
  franka::Robot robot(ip, franka::RealtimeConfig::kEnforce);
  auto startup_state = robot.readOnce();
  if (startup_state.robot_mode == franka::RobotMode::kReflex ||
      static_cast<bool>(startup_state.current_errors)) {
    std::cout << "Franka startup state requires automatic error recovery: mode="
              << startup_state.robot_mode << ", errors="
              << static_cast<std::string>(startup_state.current_errors) << std::endl;
    robot.automaticErrorRecovery();
    startup_state = robot.readOnce();
    if (startup_state.robot_mode == franka::RobotMode::kReflex ||
        static_cast<bool>(startup_state.current_errors))
      throw std::runtime_error("Franka remained in Reflex/error state after automatic recovery");
    std::cout << "Franka automatic error recovery completed; mode="
              << startup_state.robot_mode << std::endl;
  }
  const franka::Model model = robot.loadModel();
  const auto tool_state = startup_state;
  require_desk_tool(cfg.raw.at("expected_desk_tool"),
                   {{"mass", tool_state.m_ee}, {"centerOfMass", tool_state.F_x_Cee},
                    {"inertia", tool_state.I_ee}, {"transformation", tool_state.F_T_NE},
                    {"activeTransformation", tool_state.F_T_EE}});
  robot.setCollisionBehavior(cfg.torque, cfg.torque, cfg.torque, cfg.torque,
                             cfg.force, cfg.force, cfg.force, cfg.force);
  robot.setJointImpedance(cfg.impedance);
  // Additional held payload only; the gripper belongs in Desk's m_ee model.
  robot.setLoad(cfg.raw.at("load_mass").get<double>(),
                cfg.raw.at("load_center").get<std::array<double, 3>>(),
                cfg.raw.at("load_inertia").get<std::array<double, 9>>());
  robotiq::Robotiq2FGripper gripper(cfg.raw.at("gripper_device").get<std::string>());
  if (!gripper.connect() || !gripper.activate()) throw std::runtime_error("Robotiq activation failed");
  const auto read_width = [&](bool require_stopped = false) {
    const auto gs=gripper.get_status();
    if (!gs.activated || gs.status!=3 || gs.fault!=0)
      throw std::runtime_error("Robotiq not ready/fault");
    if (require_stopped && gs.goto_requested)
      throw std::runtime_error("Robotiq did not confirm hold stop");
    return std::clamp(cfg.gripper_max*(closed_pos-double(gs.position))/(closed_pos-open_pos),0.,cfg.gripper_max);
  };
  s.width=read_width(); s.gripper_time=now_s();
  // A single worker owns all Modbus transactions. No concurrent reader/mover/stopper.
  // Moves are non-blocking register writes; the worker checks stop between transactions.
  std::thread worker([&] {
    try {
      std::uint64_t seen=0;
      double previous=s.width.load();
      while (!s.stop) {
        const auto seq=s.grip_sequence.load();
        if(seq!=seen) {
          seen=seq; const double width=s.grip_target.load();
          if (s.grip_hold) {
            const auto epoch = s.grip_stop_epoch.load();
            if (s.grip_stop_ack.load() < epoch) {
              if (!gripper.stop()) throw std::runtime_error("Robotiq hold stop failed");
              s.width = read_width(true);
              s.gripper_time = now_s();
              s.grip_stop_ack = epoch;
              previous = -1.; // the next explicit follow command must resume a stopped move
            }
          } else if(std::abs(width-previous)>=cfg.deadband) {
            const auto pos=static_cast<uint8_t>(std::lround(
                closed_pos-width/cfg.gripper_max*(closed_pos-open_pos)));
            if(!gripper.move(pos,static_cast<uint8_t>(cfg.gripper_speed),
                             static_cast<uint8_t>(cfg.gripper_force)))
              throw std::runtime_error("Robotiq write failed");
            previous=width;
          }
        }
        s.width=read_width();s.gripper_time=now_s();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    } catch(const std::exception& e) {
      std::cerr << e.what() << std::endl;s.fault=3;s.stop=true;
    }
    if(!gripper.stop()) s.fault=3;
  });
  const auto cleanup=[&] {s.stop=true;if(worker.joinable())worker.join();};
  try {
    const int control_cpu = pin_control_thread_from_env();
    lock_control_memory();
    ScopedControlPriority control_priority;
    const auto realtime = verify_realtime_wakeup_jitter();
    if (control_cpu >= 0) {
      std::cout << "Franka control CPU=" << control_cpu
                << "; SCHED_FIFO=" << maximum_fifo_priority()
                << "; memory locked; realtime preflight max="
                << realtime.max_lateness_us << "us p99="
                << realtime.p99_lateness_us
                << "us; non-RT workers retain launcher affinity" << std::endl;
    }
    if(cfg.raw.value("teleop_controller",std::string())=="robolab_torque") {
      const auto initial=robot.readOnce();
      RobolabMotion motion(cfg,initial.q);
      double last=0;std::uint64_t count=0;bool first=true; TaskExecutor executor;
      robot.control([&](const franka::RobotState& state,franka::Duration period)->franka::Torques {
        const auto jacobian = model.zeroJacobian(franka::Frame::kEndEffector, state);
        ++count;
        s.ready=true;
        motion.synchronize(state.q,state.dq);
        const double gap=first?.001:period.toSec();first=false;
        ++s.callback_count;if(gap>.001001)++s.callback_gap_count;
        if(gap>s.max_callback_gap_s)s.max_callback_gap_s=gap;
        s.command_success_rate=state.control_command_success_rate;
        cfg.check_position(state.q);
        if(cfg.tracking_error_exceeded(state.q,motion.position())){s.fault=4;s.stop=true;}
        if (s.task_mode) executor.tick(s, motion, cfg, state.q, state.dq, state.O_T_EE, now_s());
        else update_commands(s,motion,last,cfg);
        const bool finished=motion.update(gap);s.arm_held=motion.hold_ready();
        const auto torque_command = motion.torques();
        // Fixed-size diagnostic copy only: no JSON, disk IO, or control-law change.
        s.states.push({state.q, state.dq, state.O_T_EE, jacobian,
                       motion.position(), torque_command, state.tau_J_d,
                       state.tau_ext_hat_filtered, now_s(), count});
        franka::Torques output(torque_command);
        return finished?franka::MotionFinished(output):output;
      },true,franka::kMaxCutoffFrequency);
    } else {
    TaskExecutor executor;
    std::unique_ptr<Motion> motion;
    double last = 0;
    std::uint64_t count = 0;
    // Allocate trajectory objects before entering the RT callback.
    const auto initial = robot.readOnce();
    motion = std::make_unique<Motion>(cfg, initial.q_d, initial.dq_d, initial.ddq_d);
    bool first = true;
    robot.control([&](const franka::RobotState& state, franka::Duration period) -> franka::JointPositions {
      const auto jacobian = model.zeroJacobian(franka::Frame::kEndEffector, state);
      s.states.push({state.q, state.dq, state.O_T_EE, jacobian, motion->position(), {}, state.tau_J_d, state.tau_ext_hat_filtered, now_s(), ++count});
      s.ready = true;
      motion->synchronize(state.q_d, state.dq_d, state.ddq_d);
      if (first) { first = false; return franka::JointPositions(state.q_d); }
      const double gap = period.toSec();
      ++s.callback_count;
      if (gap > .001001) ++s.callback_gap_count;
      if (gap > s.max_callback_gap_s.load()) s.max_callback_gap_s = gap;
      s.command_success_rate = state.control_command_success_rate;
      cfg.check_position(state.q);
      if(cfg.tracking_error_exceeded(state.q,state.q_d)) {s.fault=4;s.stop=true;}
      if (s.task_mode) executor.tick(s, *motion, cfg, state.q, state.dq, state.O_T_EE, now_s());
      else update_commands(s, *motion, last, cfg);
      const bool finished = motion->update(period.toSec());
      s.arm_held = motion->hold_ready();
      franka::JointPositions output(motion->position());
      return finished ? franka::MotionFinished(output) : output;
    }, franka::ControllerMode::kJointImpedance, true, franka::kMaxCutoffFrequency);
    }
    cleanup();
  } catch (...) {
    // Publish the control fault BEFORE potentially blocking Modbus shutdown.
    // Otherwise the client sees stale arm state while the real cause is hidden.
    s.fault=2;s.ready=false;s.stop=true;
    cleanup();throw;
  }
  if (s.fault.load() != 0)
    std::cerr << "control stopped: " << fault_text(s.fault.load()) << '\n';
  s.stopped = true;
}
#endif

std::string fault_text(int code) {
  switch (code) {
    case 0: return "";
    case 1: return "command watchdog expired; restart the bridge for a new trial";
    case 3: return "gripper operation/feedback failed";
    case 4: return "joint tracking error exceeded limit";
    case 5: return "owner session heartbeat expired; restart bridge to re-arm";
    case 6: return "gripper feedback expired";
    case 7: return "task execution deadline exceeded";
    case 8: return "action block scheduling deadline missed";
    case 9: return "task made no measurable progress";
    case 10: return "arm feedback expired";
    default: return "libfranka/trajectory exception; see bridge stderr";
  }
}

class Server {
  int listener_{-1};
  const std::string path_, session_;
  const Config& cfg_;
  Shared& shared_;
  const bool mock_;
  State latest_{};
  TaskReport latest_task_{};
  std::uint64_t policy_trace_sequence_{0};
  json policy_trace_steps_ = json::array();
  std::uint64_t accepted_{0};
  std::uint64_t first_hold_sequence_{0};
  CommandMode last_mode_{CommandMode::Track};
  std::string owner_;
 public:
  Server(const std::string& path, const Config& cfg, Shared& shared, bool mock)
      : path_(path), session_(std::to_string(getpid()) + "-" + std::to_string(now_s())),
        cfg_(cfg), shared_(shared), mock_(mock) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (path.size() >= sizeof(address.sun_path)) throw std::invalid_argument("socket path is too long");
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    listener_ = socket(AF_UNIX, SOCK_STREAM, 0);
    if (listener_ < 0) throw std::runtime_error("socket creation failed");
    // Never unlink an existing socket or other file on startup.
    if (bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
      close(listener_); listener_ = -1;
      throw std::runtime_error("socket bind failed (path may already exist)");
    }
    if (chmod(path.c_str(), 0600) != 0 || listen(listener_, 4) != 0) {
      close(listener_); unlink(path.c_str()); listener_ = -1;
      throw std::runtime_error("socket permissions/listen failed");
    }
  }
  ~Server() { if (listener_ >= 0) { close(listener_); unlink(path_.c_str()); } }
  void drain() {
    State sample; while (shared_.states.pop(sample)) latest_ = sample;
    TaskReport task; while (shared_.task_reports.pop(task)) latest_task_ = task;
    PolicyStepReport step;
    while (shared_.policy_steps.pop(step)) {
      if (step.sequence != policy_trace_sequence_) {
        policy_trace_sequence_ = step.sequence;
        policy_trace_steps_ = json::array();
      }
      policy_trace_steps_.push_back({
        {"step", step.step}, {"timestamp_s", step.timestamp_s}, {"action", step.action},
        {"measured_q", step.measured}, {"measured_dq", step.velocity},
        {"decoded_delta", step.requested_delta}, {"raw_target", step.raw_target},
        {"bounded_target", step.target}, {"low_level_reference_before", step.low_level_reference_before},
        {"lead_limited", step.lead_limited}, {"joint_limit_violation", step.joint_limit_violation},
        {"accepted", step.accepted}});
    }
    if (shared_.task_mode && shared_.ready && !shared_.stop &&
        now_s() - latest_.timestamp_s > cfg_.state_timeout) {
      shared_.fault = 10; shared_.stop = true;
    }
  }
  json handle(const json& request) {
    drain();
    if (request.at("protocol") != 1) throw std::invalid_argument("unsupported protocol");
    const std::string op = request.at("op");
    if (op == "state") {
      const double gripper_time = shared_.gripper_time.load();
      // Read each hold flag once so the reported aggregate matches its parts.
      // These cross-thread flags are not an atomic snapshot of latest_.dq.
      const bool holding = shared_.holding.load();
      const bool arm_held = shared_.arm_held.load();
      const bool grip_hold = shared_.grip_hold.load();
      const auto grip_stop_epoch = shared_.grip_stop_epoch.load();
      const auto grip_stop_ack = shared_.grip_stop_ack.load();
      const bool reported_hold_ready = holding && arm_held && grip_hold &&
          grip_stop_ack >= grip_stop_epoch;
      return {{"ok", true}, {"protocol", 1}, {"mock", mock_}, {"session", session_},
      {"ready", shared_.ready.load()}, {"armed", shared_.armed.load()}, {"stopped", shared_.stopped.load()}, {"stopping", shared_.stop.load()},
      {"claimed", !owner_.empty()},
      {"session_control_version", 1}, {"task_control_version", 1}, {"droid_action_contract", kDroidActionContract}, {"max_action_steps", Command{}.actions.size()}, {"holding", holding},
      {"execution_mode", shared_.task_mode ? "tasks" : "stream"},
      {"session_loss_policy", "stop"}, {"session_timeout_s", cfg_.session_timeout},
      {"task", {{"sequence", latest_task_.sequence},
                {"status", task_status_name(shared_.fault != 0 || shared_.stop ? TaskStatus::Failed : latest_task_.status)},
                {"actions_executed", latest_task_.steps},
                {"translation_error_m", latest_task_.translation_error},
                {"rotation_error_rad", latest_task_.rotation_error},
                {"max_joint_error_rad", latest_task_.joint_error},
                {"gripper_error_m", latest_task_.gripper_error},
                {"policy_waiting", latest_task_.policy_waiting},
                {"policy_session", latest_task_.policy_session},
                {"reference_limited_steps", latest_task_.reference_limited_steps},
                {"policy_reference", latest_task_.policy_reference},
                {"policy_measured", latest_task_.policy_measured},
                {"policy_requested_delta", latest_task_.policy_requested_delta},
                {"policy_trace", {{"sequence", policy_trace_sequence_}, {"timestamp_clock", "host_monotonic_seconds"},
                                  {"dropped_total", shared_.policy_steps_dropped.load()},
                                  {"steps", policy_trace_steps_}}}}},
      {"hold_ready", reported_hold_ready}, {"arm_held", arm_held},
      {"grip_hold", grip_hold}, {"grip_stop_epoch", grip_stop_epoch},
      {"grip_stop_ack", grip_stop_ack},
      {"applied_sequence", shared_.applied_sequence.load()},
      {"fault", fault_text(shared_.fault.load())}, {"q", latest_.q}, {"dq", latest_.dq},
      {"O_T_EE", latest_.O_T_EE}, {"O_J_EE", latest_.O_J_EE},
      {"q_reference", latest_.q_reference}, {"tau_command", latest_.tau_command},
      {"tau_J_d", latest_.tau_J_d}, {"tau_ext_hat_filtered", latest_.tau_ext_hat_filtered},
      {"state_sequence", latest_.sequence}, {"state_age_s", now_s() - latest_.timestamp_s},
      {"state_bridge_receive_s", latest_.timestamp_s}, {"gripper_bridge_read_s", gripper_time},
      {"timestamp_clock", "host_monotonic_seconds"},
      {"gripper_width", shared_.width.load()}, {"gripper_age_s", now_s() - gripper_time},
      {"callback_count", shared_.callback_count.load()},
      {"callback_gap_count", shared_.callback_gap_count.load()},
      {"max_callback_gap_s", shared_.max_callback_gap_s.load()},
      {"control_command_success_rate", shared_.command_success_rate.load()},
      {"last_sequence", accepted_}, {"calibration", cfg_.raw}};
    }
    if (request.at("session") != session_) throw std::invalid_argument("wrong bridge session");
    const auto owner = request.at("controller_id").get<std::string>();
    if (op == "claim") {
      if (owner.size() != 32 || shared_.stop || shared_.stopped || !shared_.ready || shared_.fault != 0)
        throw std::invalid_argument("invalid claim or unavailable bridge");
      if (!owner_.empty() && owner_ != owner) throw std::invalid_argument("bridge already claimed");
      const auto execution = request.value("execution_mode", std::string("stream"));
      if (execution != "tasks" && execution != "stream") throw std::invalid_argument("unknown execution mode");
      if (!owner_.empty()) throw std::invalid_argument("bridge is already claimed");
      owner_ = owner;
      shared_.owner_heartbeat = now_s();
      shared_.task_mode = execution == "tasks";
      return {{"ok", true}};
    }
    if (owner_.empty() || owner != owner_) throw std::invalid_argument("controller does not own this bridge");
    if (op == "stop") { shared_.stop = true; return {{"ok", true}}; }
    if (op == "heartbeat") {
      if (!shared_.task_mode || shared_.stop || shared_.stopped ||
          now_s() - shared_.owner_heartbeat.load() > cfg_.session_timeout)
        throw std::runtime_error("session expired or not in task mode");
      const auto& counter = request.at("heartbeat_sequence");
      if (!counter.is_number_unsigned() || counter.get<std::uint64_t>() != shared_.heartbeat_sequence.load() + 1)
        throw std::invalid_argument("out-of-order heartbeat");
      shared_.heartbeat_sequence = counter.get<std::uint64_t>();
      shared_.owner_heartbeat = now_s();
      return {{"ok", true}};
    }
    if (op != "command" && op != "hold" && op != "task" && op != "cancel") throw std::invalid_argument("unknown operation");
    if (!shared_.ready || shared_.stop || shared_.stopped || shared_.fault != 0)
      throw std::runtime_error("bridge is stopped/unready; commands cannot re-arm it");
    if (!request.at("sequence").is_number_unsigned() || !request.at("state_sequence").is_number_unsigned())
      throw std::invalid_argument("sequence numbers must be unsigned integers");
    const auto seq = request.at("sequence").get<std::uint64_t>();
    const auto state_seq = request.at("state_sequence").get<std::uint64_t>();
    if (seq != accepted_ + 1) throw std::invalid_argument("duplicate/out-of-order command");
    if (state_seq > latest_.sequence || latest_.sequence - state_seq > cfg_.state_lag ||
        now_s() - latest_.timestamp_s > cfg_.state_timeout)
      throw std::invalid_argument("stale robot state");
    if (shared_.task_mode != (op == "task" || op == "cancel"))
      throw std::invalid_argument("operation does not match claimed execution mode");
    const auto profile = request.value("motion_profile", std::string("teleop"));
    if (profile != "teleop" && profile != "home") throw std::invalid_argument("unknown motion profile");
    const auto mode = (op == "hold" || op == "cancel") ? CommandMode::Hold :
        (profile == "home" ? CommandMode::Home : CommandMode::Track);
    if (mode != CommandMode::Hold && last_mode_ == CommandMode::Hold &&
        (!hold_ready(shared_) || shared_.applied_sequence.load() < first_hold_sequence_))
      throw std::invalid_argument("wait until arm and gripper are held before resuming");
    if (mode == CommandMode::Home && last_mode_ == CommandMode::Track && !hold_ready(shared_))
      throw std::invalid_argument("home profile requires a completed hold first");
    Joints target = latest_.q;
    double width = shared_.width.load();
    const bool chunk = op == "task" && request.contains("actions");
    if (mode != CommandMode::Hold && !chunk) {
    if (!request.at("q_target").is_array() || request.at("q_target").size() != 7)
      throw std::invalid_argument("q_target must have seven elements");
    target = request.at("q_target").get<Joints>();
    cfg_.check_position(target);
    if(cfg_.raw.value("teleop_controller",std::string())!="robolab_torque")
    for (std::size_t i = 0; i < 7; ++i)
      if (std::abs(target[i] - latest_.q[i]) > cfg_.delta[i] + cfg_.velocity[i] * cfg_.state_timeout)
        throw std::invalid_argument("target exceeds the per-command joint delta limit");
    width = request.at("gripper_width");
    if (!std::isfinite(width) || width < 0 || width > cfg_.gripper_max)
      throw std::invalid_argument("invalid gripper width");
    }
    const double enqueued = now_s();
    Command command{target, enqueued, width, seq, mode};
    if (op == "task") {
      const auto status = latest_task_.status;
      const bool replace = request.value("replaceable", false);
      if (accepted_ != latest_task_.sequence ||
          ((status == TaskStatus::Running || status == TaskStatus::Holding) &&
           !(replace && shared_.task_replaceable && status == TaskStatus::Running)))
        throw std::runtime_error("another task is active; cancel and wait for hold first");
      auto bounded = [&](const char* key, double fallback, double maximum) {
        double value = Config::positive(request.value(key, fallback), key);
        if (value > maximum) throw std::invalid_argument(std::string(key) + " exceeds limit");
        return value;
      };
      if (replace) {
        if (chunk || mode == CommandMode::Home || request.contains("target_pose"))
          throw std::invalid_argument("only bounded joint targets are replaceable");
        command.replaceable = true;
        command.duration_s = bounded("duration_s", .2, .5);
      }
      command.timeout_s = bounded("timeout_s", 15., 120.);
      command.progress_timeout_s = bounded("progress_timeout_s", 3., 120.);
      command.joint_tolerance = bounded("joint_tolerance", .03, .1);
      command.gripper_tolerance = bounded("gripper_tolerance", .003, .01);
      if (latest_task_.policy_waiting && !chunk)
        throw std::invalid_argument("cancel policy wait before non-policy motion");
      if (chunk) {
        if (request.contains("policy_session") && !request.at("policy_session").is_number_unsigned())
          throw std::invalid_argument("policy_session must be unsigned");
        command.policy_session = request.value("policy_session", std::uint64_t{0});
        if (latest_task_.policy_waiting && command.policy_session != latest_task_.policy_session)
          throw std::invalid_argument("policy session mismatch; cancel before new session");
        command.reference_lead_rad = bounded("reference_lead_rad", .05, .05);
        command.policy_wait_timeout_s = bounded("policy_wait_timeout_s", 5., 30.);
        const auto& actions = request.at("actions");
        if (mode != CommandMode::Track || !actions.is_array() || actions.empty() || actions.size() > command.actions.size())
          throw std::invalid_argument("action block requires 1..15 DROID rows");
        command.step_count = actions.size();
        for (std::size_t i = 0; i < actions.size(); ++i) {
          if (!actions[i].is_array() || actions[i].size() != 8) throw std::invalid_argument("DROID row requires eight values");
          command.actions[i] = actions[i].get<std::array<double, 8>>();
          for (double x : command.actions[i]) if (!std::isfinite(x)) throw std::invalid_argument("non-finite action");
        }
      }
      if (request.contains("target_pose")) {
        if (chunk) throw std::invalid_argument("action block cannot specify target_pose");
        command.pose = request.at("target_pose").get<Transform>();
        for (double x : command.pose) if (!std::isfinite(x)) throw std::invalid_argument("invalid target pose");
        for (int i = 0; i < 4; ++i)
          if (std::abs(command.pose[4*i+3] - (i == 3 ? 1. : 0.)) > 1e-8)
            throw std::invalid_argument("invalid homogeneous pose");
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
          double dot = 0;
          for (int k = 0; k < 3; ++k) dot += command.pose[4*i+k] * command.pose[4*j+k];
          if (std::abs(dot - (i == j ? 1. : 0.)) > 1e-7) throw std::invalid_argument("invalid pose rotation");
        }
        const auto& p = command.pose;
        const double det = p[0]*(p[5]*p[10]-p[9]*p[6])-p[4]*(p[1]*p[10]-p[9]*p[2])+p[8]*(p[1]*p[6]-p[5]*p[2]);
        if (std::abs(det - 1.) > 1e-7) throw std::invalid_argument("invalid rotation determinant");
        command.cartesian = true;
        command.translation_tolerance = bounded("translation_tolerance", .005, .02);
        command.rotation_tolerance = bounded("rotation_tolerance", .03, .1);
      }
    }
    if (!shared_.commands.push(command)) throw std::runtime_error("command mailbox is full");
    if (mode == CommandMode::Hold && last_mode_ != CommandMode::Hold) first_hold_sequence_ = seq;
    last_mode_ = mode;
    accepted_ = seq;
    return {{"ok", true}, {"sequence", seq}, {"command_enqueue_s", enqueued}};
  }
  void poll_once() {
    drain();
    pollfd descriptor{listener_, POLLIN, 0};
    if (poll(&descriptor, 1, 10) <= 0) return;
    const int client = accept(listener_, nullptr, nullptr);
    if (client < 0) return;
    timeval timeout{0, 50000};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    json reply;
    try {
      std::string bytes;
      char buffer[1024];
      while (bytes.find('\n') == std::string::npos && bytes.size() < 8192) {
        const auto count = recv(client, buffer, sizeof(buffer), 0);
        if (count <= 0) throw std::runtime_error("incomplete request or read timeout");
        bytes.append(buffer, static_cast<std::size_t>(count));
      }
      if (bytes.size() >= 8192) throw std::invalid_argument("request too large");
      reply = handle(json::parse(bytes.substr(0, bytes.find('\n'))));
    } catch (const std::exception& e) { reply = {{"ok", false}, {"error", e.what()}}; }
    const auto data = reply.dump() + "\n";
    std::size_t written = 0;
    while (written < data.size()) {
      const auto count = send(client, data.data() + written, data.size() - written, 0);
      if (count <= 0) break;
      written += static_cast<std::size_t>(count);
    }
    close(client);
  }
};
}  // namespace

int main(int argc, char** argv) {
  try {
    // Read-only admin discovery/check, before config parsing or any hardware IO.
    if (argc == 3 && (std::string(argv[1]) == "--network-status" ||
                      std::string(argv[1]) == "--check-network")) {
      const auto network = discover_network_threads(argv[2]);
      if (std::string(argv[1]) == "--check-network") {
        NetworkPriorityLock lock("/run/lock/rpent-fci-network.lock");
        require_network_priority(network);
        return 0;
      }
      json threads = json::array(), irqs = json::array();
      for (const auto& thread : network.threads) {
        const auto scheduling = thread_scheduling(thread.tid);
        threads.push_back({{"tid", thread.tid}, {"name", thread.name}, {"start", thread.start},
                           {"policy", scheduling.policy}, {"priority", scheduling.priority}});
      }
      for (const auto& irq : network.irq_cpus) irqs.push_back({{"irq", irq.first}, {"cpu", irq.second}});
      std::cout << json{{"interface", network.interface}, {"irqs", irqs}, {"threads", threads},
                        {"boot_id", read_text("/proc/sys/kernel/random/boot_id")},
                        {"target_priority", maximum_fifo_priority()}}.dump() << '\n';
      return 0;
    }
    // Offline capability check: no config, socket, worker, gripper, or FCI IO.
    if (argc == 2 && std::string(argv[1]) == "--capabilities") {
#ifdef PI05_WITH_FRANKA
      constexpr bool hardware = true;
#else
      constexpr bool hardware = false;
#endif
      std::cout << json{{"protocol", 1}, {"task_control_version", 1}, {"droid_action_contract", kDroidActionContract}, {"max_action_steps", Command{}.actions.size()},
                        {"hardware_backend", hardware},
                        {"realtime_priority", maximum_fifo_priority()},
                        {"network_priority_required", true}}.dump() << '\n';
      return 0;
    }
    std::string config_path, socket_path = "/tmp/pi05-franka.sock", robot_ip, fault_log_path;
    bool mock = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--mock") mock = true;
      else if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
      else if (arg == "--socket" && i + 1 < argc) socket_path = argv[++i];
      else if (arg == "--robot" && i + 1 < argc) robot_ip = argv[++i];
      else if (arg == "--fault-log" && i + 1 < argc) fault_log_path = argv[++i];
      else throw std::invalid_argument("usage: pi05_franka_bridge --config CALIBRATION.json --robot IP [--socket PATH] [--fault-log PATH] [--mock]");
    }
    if (config_path.empty() || (!mock && robot_ip.empty()) || (mock && !robot_ip.empty()))
      throw std::invalid_argument("supply --config and either --robot IP or explicitly --mock");
#ifndef PI05_WITH_FRANKA
    if (!mock) throw std::runtime_error("built without libfranka; only explicit --mock is available");
#endif
    std::ifstream file(config_path);
    if (!file) throw std::runtime_error("cannot read calibration file");
    const Config cfg(json::parse(file));
    Shared shared;
    Server server(socket_path, cfg, shared, mock);
    std::signal(SIGINT, on_signal); std::signal(SIGTERM, on_signal); std::signal(SIGPIPE, SIG_IGN);
    std::thread control([&] {
      try {
        if (mock) mock_control(shared, cfg);
#ifdef PI05_WITH_FRANKA
        else real_control(shared, cfg, robot_ip);
#endif
      } catch (const std::exception& e) {
        shared.task_status = TaskStatus::Failed;
        shared.fault = 2; shared.stop = true; shared.stopped = true;
        std::cerr << "control stopped: " << e.what() << '\n';
#ifdef PI05_WITH_FRANKA
        // Serialize libfranka's existing exception history only after control exits.
        // No disk IO or extra allocations are added to the real-time callback.
        if (const auto* control_error = dynamic_cast<const franka::ControlException*>(&e)) {
          if (!fault_log_path.empty()) try {
            std::ofstream fault_log(fault_log_path);
            fault_log.exceptions(std::ios::failbit | std::ios::badbit);
            fault_log << franka::logToCSV(control_error->log);
            fault_log.close();
            // libfranka 0.9 CSV omits Cartesian wrench: save it explicitly too.
            std::ofstream wrench_log(fault_log_path + ".wrench.json");
            wrench_log.exceptions(std::ios::failbit | std::ios::badbit);
            wrench_log << fault_wrench_history(control_error->log).dump(2) << '\n';
            wrench_log.close();
            std::cerr << "Franka fault history: " << fault_log_path
                      << " (" << control_error->log.size() << " samples)\n";
          } catch (const std::exception& log_error) {
            std::cerr << "Could not save Franka fault history: " << log_error.what() << '\n';
          }
        }
#endif
      }
    });
    std::cout << "bridge listening at " << socket_path << " mock=" << mock << std::endl;
    try { while (!interrupted) server.poll_once(); }
    catch (...) { shared.stop = true; control.join(); throw; }
    shared.stop = true;
    control.join();
    return shared.fault == 0 ? 0 : 1;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 2; }
}
