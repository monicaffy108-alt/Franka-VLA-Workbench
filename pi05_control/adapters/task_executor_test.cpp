// Copyright 2026 The RPent Authors. Apache-2.0.
#include "task_executor.hpp"
#include <fstream>
#include <cassert>
#include <iostream>
using namespace pi05;
struct Shared {
  SpscQueue<Command, 8> commands;
  SpscQueue<TaskReport, 4096> task_reports;
  SpscQueue<PolicyStepReport, 256> policy_steps;
  std::atomic<std::uint64_t> policy_steps_dropped{0};
  std::atomic<bool> stop{false}, armed{false}, holding{false}, arm_held{false}, grip_hold{false}, task_replaceable{false};
  std::atomic<int> fault{0};
  std::atomic<double> owner_heartbeat{1}, gripper_time{1}, width{.085}, grip_target{.085};
  std::atomic<std::uint64_t> grip_sequence{0}, grip_stop_epoch{0}, grip_stop_ack{0}, task_sequence{0}, applied_sequence{0}, task_steps{0};
  std::atomic<TaskStatus> task_status{TaskStatus::Idle};
  std::atomic<double> translation_error{0}, rotation_error{0}, gripper_error{0}, joint_error{0};
};
struct Controller {
  Joints target_q{}; bool held{false}, stopped{false}; int targets{0};
  void target(const Joints& q, bool) { target_q = q; held = false; ++targets; }
  void hold() { held = true; }
  void stop() { stopped = true; }
  bool hold_ready() { return held; }
  const Joints& position() const { return target_q; }
};
struct Trial {
  Shared shared; Controller motion; TaskExecutor executor; Config cfg;
  Joints q{}, dq{}; Transform pose{};
  explicit Trial(const json& raw) : cfg(raw) {
    for (int i=0;i<7;++i) q[i]=(cfg.lower[i]+cfg.upper[i])/2;
    pose[0]=pose[5]=pose[10]=pose[15]=1.;
  }
  void tick(double now, bool owner=true, bool gripper=true) {
    if (owner) shared.owner_heartbeat=now;
    if (gripper) shared.gripper_time=now;
    executor.tick(shared,motion,cfg,q,dq,pose,now);
    if(shared.grip_hold) shared.grip_stop_ack=shared.grip_stop_epoch.load();
  }
  Command goal() { Command c; c.target=q; c.width=.085; c.sequence=1; c.received_s=1.; return c; }
};
int main(int argc,char** argv) {
  assert(argc==2); std::ifstream file(argv[1]); json config=json::parse(file);
  {
    Trial t(config); auto c=t.goal(); t.shared.commands.push(c);
    t.tick(1.); t.tick(1.06); t.tick(1.07);
    assert(t.motion.targets==1 && t.shared.task_status==TaskStatus::Succeeded);
    assert(t.shared.holding && !t.shared.stop);
    t.tick(2.1,false); assert(t.shared.fault==5 && t.motion.stopped);
  }
  {
    Trial t(config); auto c=t.goal(); c.step_count=15;
    for(auto& row:c.actions) { row.fill(.5); row[7]=.25; }
    t.shared.commands.push(c); t.tick(1.);
    assert(std::abs(t.motion.target_q[0]-t.q[0]-std::min(.05,t.cfg.tracking[0]))<1e-12);
    assert(std::abs(t.shared.grip_target-t.cfg.gripper_max)<1e-12);
    for(int i=1;i<15;++i) { t.q[0]+=.001; t.tick(1.+i/15.+.00001); }
    assert(t.motion.targets==15 && t.shared.task_steps==15);
    t.tick(1.+15./15.+.00001); t.tick(2.02);
    assert(t.shared.task_status==TaskStatus::Succeeded && t.shared.holding);
  }
  // Policy targets retain their reference scale regardless of controller slew limits.
  for (double limit : {.03, .3, .4, 4.}) {
    auto raw=config; raw["max_velocity"]=Joints{limit,limit,limit,limit,limit,limit,limit};
    Trial t(raw); auto c=t.goal(); c.step_count=15;
    c.actions[0]={.1,-.1,.5,-.5,1.,-1.,2.,.25};
    t.shared.commands.push(c); t.tick(1.);
    for (std::size_t i=0;i<7;++i)
      assert(std::abs(t.motion.target_q[i]-t.q[i]-std::clamp(c.actions[0][i]*.2,-std::min(.05,t.cfg.tracking[i]),std::min(.05,t.cfg.tracking[i])))<1e-12);
    assert(std::abs(t.shared.grip_target-t.cfg.gripper_max)<1e-12);
    c.sequence=2; c.actions[0][0]=1.;
    Trial bounded(raw); bounded.q[0]=bounded.cfg.upper[0]-.001;
    bounded.shared.commands.push(c); bounded.tick(1.);
    assert(bounded.shared.fault==4 && bounded.motion.stopped && bounded.motion.targets==0);
  }
  // Each new row samples measured q; callbacks never reapply that row's delta.
  // Cross-block ownership and gripper continuation do not carry target residual.
  {
    Trial t(config); auto c=t.goal(); c.step_count=2; c.policy_session=7;
    c.actions[0].fill(.1); c.actions[1].fill(.1); c.actions[0][7]=c.actions[1][7]=.9;
    t.shared.commands.push(c); t.tick(1.);
    const auto initial=t.q; const auto first=t.motion.target_q;
    const auto grip_seq=t.shared.grip_sequence.load();
    t.q[0]+=.005;
    t.tick(1.01); assert(t.motion.target_q==first && t.motion.targets==1);
    t.tick(1.+1./15.+.00001);
    assert(std::abs(t.motion.target_q[0]-initial[0]-.025)<1e-12);
    assert(std::abs(t.motion.target_q[1]-initial[1]-.02)<1e-12);
    assert(t.shared.grip_sequence==grip_seq && t.shared.grip_target==0.);
    PolicyStepReport first_trace, second_trace;
    assert(t.shared.policy_steps.pop(first_trace) && t.shared.policy_steps.pop(second_trace));
    assert(first_trace.step==1 && second_trace.step==2 && second_trace.measured==t.q);
    assert(second_trace.low_level_reference_before==first);
    assert(std::abs(second_trace.raw_target[0]-initial[0]-.025)<1e-12);
    t.tick(1.+2./15.+.00001); t.tick(1.15);
    assert(t.shared.task_status==TaskStatus::Succeeded && !t.shared.grip_hold);
    assert(t.shared.grip_stop_epoch==0);
    c.received_s=1.2; c.sequence=2; c.step_count=1;
    t.q[0]-=.003;
    t.shared.commands.push(c); t.tick(1.2);
    assert(std::abs(t.motion.target_q[0]-initial[0]-.022)<1e-12);
    assert(t.shared.grip_sequence==grip_seq);
    c.mode=CommandMode::Hold; c.received_s=1.21; c.sequence=3;
    t.shared.commands.push(c); t.tick(1.21); t.tick(1.22);
    assert(t.shared.grip_hold && t.shared.task_status==TaskStatus::Cancelled);
    c.mode=CommandMode::Track; c.received_s=1.23; c.sequence=4; c.policy_session=8;
    t.shared.commands.push(c); t.tick(1.23);
    assert(std::abs(t.motion.target_q[0]-t.q[0]-.02)<1e-12);
  }
  // Stationary feedback cannot accumulate; zero clears the old target residual.
  {
    Trial t(config); auto c=t.goal(); c.step_count=15; c.policy_session=9;
    for(auto& row:c.actions) {row.fill(.1);row[7]=.5;}
    c.actions[10].fill(0.); c.actions[11].fill(-.05); c.actions[12].fill(1.);
    t.shared.commands.push(c); t.tick(1.);
    for(int i=1;i<=9;++i) {
      t.tick(1.+i/15.+.00001);
      assert(std::abs(t.motion.target_q[0]-t.q[0]-.02)<1e-12);
    }
    t.tick(1.+10./15.+.00001); assert(t.motion.target_q==t.q);
    assert(t.shared.grip_target==t.cfg.gripper_max);
    t.tick(1.+11./15.+.00001);
    assert(std::abs(t.motion.target_q[0]-t.q[0]+.01)<1e-12);
    const auto old=t.motion.target_q; t.q[0]-=.1; t.tick(1.+11./15.+.001);
    assert(t.motion.target_q[0]<=t.q[0]+.05+1e-12);
    assert(t.motion.target_q[1]==old[1]);
    t.tick(1.+12./15.+.00001);
    assert(std::abs(t.motion.target_q[0]-t.q[0]-.05)<1e-12);
  }
  // Saved J4 regression: old reference would cross the limit, measured anchor does not.
  {
    Trial t(config); auto c=t.goal(); c.step_count=2;
    t.q[3]=-3.0498046260992226;
    c.actions[0][3]=(-3.066290496380612-t.q[3])/.2;
    c.actions[1][3]=-.028487760573625565;
    t.shared.commands.push(c); t.tick(1.); t.tick(1.+1./15.+.00001);
    assert(!t.shared.stop && t.shared.task_steps==2);
    assert(std::abs(t.motion.target_q[3]+3.0555021782139478)<1e-12);
    PolicyStepReport trace; assert(t.shared.policy_steps.pop(trace));
    assert(t.shared.policy_steps.pop(trace) && trace.accepted);
    assert(!trace.joint_limit_violation[3]);
  }
  // Existing joint guard still rejects the same action when the measurement is nearer the limit.
  {
    Trial t(config); t.q[3]=-3.07; auto c=t.goal(); c.step_count=1;
    c.actions[0][3]=-.028487760573625565;
    t.shared.commands.push(c); t.tick(1.);
    assert(t.shared.fault==4 && t.shared.task_steps==0);
    PolicyStepReport trace; assert(t.shared.policy_steps.pop(trace));
    assert(!trace.accepted && trace.joint_limit_violation[3]);
  }
  // Diagnostic backpressure never becomes a new motion gate.
  {
    Trial t(config); PolicyStepReport filler;
    while(t.shared.policy_steps.push(filler)) {}
    auto c=t.goal(); c.step_count=1; c.actions[0][0]=.05;
    t.shared.commands.push(c); t.tick(1.);
    assert(t.shared.policy_steps_dropped==1 && t.shared.task_steps==1 && !t.shared.stop);
  }
  // A live caller heartbeat does not extend a stalled policy's wait deadline.
  {
    Trial t(config); auto c=t.goal(); c.step_count=1; c.policy_session=1; c.policy_wait_timeout_s=.2;
    t.shared.commands.push(c); t.tick(1.); t.tick(1.07); t.tick(1.08);
    assert(t.shared.task_status==TaskStatus::Succeeded);
    t.tick(1.28); assert(t.shared.fault==7 && t.motion.stopped);
    c.sequence=2;c.received_s=1.29;t.shared.commands.push(c);t.tick(1.29);
    assert(t.motion.targets==1);
  }
  {
    Trial t(config); auto c=t.goal(); c.step_count=8; t.shared.commands.push(c);
    t.tick(1.); t.tick(1.3); assert(t.shared.fault==8 && t.motion.targets==1);
  }
  {
    Trial t(config); auto c=t.goal(); c.step_count=8; t.shared.commands.push(c); t.tick(1.);
    c.mode=CommandMode::Hold; c.received_s=1.01; c.sequence=2;
    t.shared.commands.push(c); t.tick(1.01); t.tick(1.02);
    assert(t.shared.task_status==TaskStatus::Cancelled && t.motion.targets==1);
    assert(t.shared.task_sequence==2 && t.shared.holding);
  }
  {
    Trial t(config); auto c=t.goal(); c.target[0]+=.02; c.joint_tolerance=.001;
    c.progress_timeout_s=.1; t.shared.commands.push(c); t.tick(1.); t.tick(1.11);
    assert(t.shared.fault==9 && t.motion.stopped);
  }
  {
    Trial t(config); auto c=t.goal(); c.step_count=8; c.timeout_s=.05;
    t.shared.commands.push(c); t.tick(1.); t.tick(1.06);
    assert(t.shared.fault==7);
  }
  {
    Trial t(config); t.tick(1.6,true,false); assert(t.shared.fault==6);
  }
  {
    Trial t(config); auto c=t.goal(); c.replaceable=true; c.duration_s=.2;
    t.shared.commands.push(c); t.tick(1.); t.tick(1.21); t.tick(1.22);
    assert(t.shared.task_status==TaskStatus::Succeeded && t.shared.holding);
  }
  {
    Trial t(config); auto c=t.goal(); c.cartesian=true; c.pose=t.pose; c.pose[12]=.02;
    c.translation_tolerance=.001; c.progress_timeout_s=.1;
    t.shared.commands.push(c); t.tick(1.); t.tick(1.11);
    assert(t.shared.fault==9 && t.shared.translation_error==.02);
  }
  {
    Trial t(config); auto c=t.goal(); c.received_s=0.; t.shared.commands.push(c); t.tick(1.);
    assert(t.shared.fault==1 && t.motion.targets==0);
  }
  {
    // A completed arm move cannot report success while the gripper is moving.
    Trial t(config); auto c=t.goal(); t.shared.commands.push(c); t.tick(1.);
    t.shared.width=.04; t.tick(1.06);
    assert(t.shared.task_status==TaskStatus::Running);
    t.shared.width=.085; t.tick(1.07); t.tick(1.13);
    assert(t.shared.task_status==TaskStatus::Holding);
    t.tick(1.14); assert(t.shared.task_status==TaskStatus::Succeeded);
  }
  {
    // A pose inside tolerance while still moving is not arrival.
    Trial t(config); auto c=t.goal(); c.mode=CommandMode::Home;
    t.shared.commands.push(c); t.dq[0]=.02; t.tick(1.); t.tick(1.1);
    assert(t.shared.task_status==TaskStatus::Running);
    t.dq[0]=0.; t.tick(1.11); t.tick(1.17); t.tick(1.18);
    assert(t.shared.task_status==TaskStatus::Succeeded);
    assert(t.shared.joint_error==0.);
  }
  {
    // A callback that remains alive cannot renew its owner's lease.
    Trial t(config); t.tick(2.1,false);
    auto c=t.goal(); c.received_s=2.2; t.shared.commands.push(c);
    t.tick(2.2); assert(t.shared.stop && t.motion.targets==0);
  }
  std::cout << "task executor lifecycle checks passed\n";
}
