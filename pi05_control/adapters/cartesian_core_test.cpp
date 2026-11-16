// Copyright 2026 The RPent Authors. Apache-2.0.
#include "cartesian_control/cartesian_controller.h"
#include <iostream>
#include <stdexcept>
#include <cmath>
void require(bool condition, const char* message) {
  if(!condition)throw std::runtime_error(message);
}
int main() {
 try {
  robo_lab::JacobianCalculator fk;fk.set_franka_default_dh();
  std::vector<double> q{0,-.6,0,-2.5,0,1.89,0};
  Eigen::Matrix4d tool=Eigen::Matrix4d::Identity();tool(2,3)=.074;
  auto J=fk.compute_jacobian(q,tool);const double eps=1e-7;
  for(int i=0;i<7;++i) {
    auto up=q,down=q;up[i]+=eps;down[i]-=eps;
    Eigen::Vector3d v=(fk.compute_ee_transform(up,tool).block<3,1>(0,3)-fk.compute_ee_transform(down,tool).block<3,1>(0,3))/(2*eps);
    require((v-J.block<3,1>(0,i)).norm()<1e-7,"Jacobian finite-difference mismatch");
  }
  robo_lab::CartesianController ctrl;ctrl.set_tool_offset(tool);ctrl.set_damping(.08);
  ctrl.set_joint_limits({-2.8973,-1.7628,-2.8973,-3.0718,-2.8973,-.0175,-2.8973},{2.8973,1.7628,2.8973,-.0698,2.8973,3.7525,2.8973});
  ctrl.set_max_dq_per_step(std::vector<double>(7,.03));
  require(!ctrl.apply_dpose({.001,0,0,0,0,0},nullptr),"unseeded controller accepted delta");
  ctrl.seed_target(q);auto start=ctrl.compute_ee_pose(q);
  require(ctrl.apply_dpose({.001,0,0,0,0,0},nullptr),"seeded delta rejected");auto first=ctrl.q_target();
  ctrl.apply_dpose({0,0,0,0,0,0},nullptr);require(ctrl.q_target()==first,"zero delta changed latched goal");
  ctrl.apply_dpose({.001,0,0,0,0,0},nullptr);auto end=ctrl.compute_ee_pose(ctrl.q_target());
  require(end.position.x()-start.position.x()>.0015,"target did not integrate Cartesian increments");
  for(int i=0;i<7;++i)require(std::abs(ctrl.q_target()[i]-first[i])<=.03,"per-step joint cap exceeded");
  std::cout<<"Original RoboLab kinematics and latched target checks passed\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
