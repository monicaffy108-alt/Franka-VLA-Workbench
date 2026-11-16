// Copyright 2026 The RPent Authors. Apache-2.0.
// Pure planning wrapper around the unchanged RoboLab Cartesian controller.
#include "cartesian_control/cartesian_controller.h"
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>
#include <cmath>
using json=nlohmann::json;
using Matrix=Eigen::Matrix4d;
Matrix matrix(const json& value) {
  auto v=value.get<std::vector<double>>();
  if(v.size()!=16) throw std::invalid_argument("transform needs 16 column-major values");
  Matrix result=Eigen::Map<Matrix>(v.data());
  if(!result.allFinite() || !result.row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-8) ||
     !(result.block<3,3>(0,0).transpose()*result.block<3,3>(0,0)).isApprox(Eigen::Matrix3d::Identity(),1e-7) ||
     std::abs(result.block<3,3>(0,0).determinant()-1)>1e-7)
    throw std::invalid_argument("invalid rigid transform");
  return result;
}
int main() {
 try {
  json request;std::cin>>request;
  auto q=request.at("q_seed").get<std::vector<double>>();
  auto lo=request.at("joint_lower").get<std::vector<double>>();
  auto hi=request.at("joint_upper").get<std::vector<double>>();
  auto caps=request.at("max_dq").get<std::vector<double>>();
  if(q.size()!=7||lo.size()!=7||hi.size()!=7||caps.size()!=7) throw std::invalid_argument("seven joints required");
  for(int i=0;i<7;++i) if(!std::isfinite(q[i])||!std::isfinite(lo[i])||!std::isfinite(hi[i])||!std::isfinite(caps[i])||lo[i]>=hi[i]||q[i]<lo[i]||q[i]>hi[i]||caps[i]<=0) throw std::invalid_argument("invalid joint configuration");
  double damping=request.at("damping");
  if(!std::isfinite(damping)||damping<=0)throw std::invalid_argument("invalid damping");
  Matrix observed=matrix(request.at("seed_pose")), goal=matrix(request.at("target_pose"));
  robo_lab::JacobianCalculator kinematics;kinematics.set_franka_default_dh();
  Matrix tool=kinematics.compute_ee_transform(q).inverse()*observed;
  auto rawJ=request.at("seed_jacobian").get<std::vector<double>>();
  if(rawJ.size()!=42)throw std::invalid_argument("Jacobian needs 42 values");
  Eigen::Matrix<double,6,7> J=Eigen::Map<Eigen::Matrix<double,6,7>>(rawJ.data());
  double mismatch=(kinematics.compute_jacobian(q,tool)-J).cwiseAbs().maxCoeff();
  if(!J.allFinite()||mismatch>1e-5)throw std::runtime_error("RoboLab/FCI seed Jacobian mismatch");
  robo_lab::CartesianController ctrl;ctrl.set_damping(damping);ctrl.set_tool_offset(tool);ctrl.set_joint_limits(lo,hi);ctrl.set_max_dq_per_step(caps);ctrl.seed_target(q);
  int steps=0;double pe=0,re=0;json poses=json::array();
  for(;steps<500;++steps) {
   auto pose=ctrl.compute_ee_pose(ctrl.q_target());
   Matrix sample=Matrix::Identity();sample.block<3,3>(0,0)=pose.orientation.toRotationMatrix();sample.block<3,1>(0,3)=pose.position;
   poses.push_back(std::vector<double>(sample.data(),sample.data()+16));
   for(int i=0;i<7;++i) if(std::abs(ctrl.q_target()[i]-q[i])>.05)throw std::runtime_error("Cartesian plan exceeds 0.05 rad seed envelope");
   Eigen::Vector3d dp=goal.block<3,1>(0,3)-pose.position;
   Eigen::AngleAxisd aa(Eigen::Quaterniond(goal.block<3,3>(0,0))*pose.orientation.conjugate());
   Eigen::Vector3d dr=aa.axis()*aa.angle();pe=dp.norm();re=dr.norm();
   if(pe<1e-5&&re<1e-4)break;
   if(pe>.001)dp*=.001/pe;
   if(re>.01)dr*=.01/re;
   std::array<double,6> delta{dp.x(),dp.y(),dp.z(),dr.x(),dr.y(),dr.z()};
   if(!ctrl.apply_dpose(delta,nullptr))throw std::runtime_error("controller not seeded");
  }
  if(steps==500)throw std::runtime_error("RoboLab Cartesian planner did not converge");
  std::cout<<json{{"ok",true},{"q_target",ctrl.q_target()},{"model_translation_error_m",pe},{"model_rotation_error_rad",re},{"steps",steps},{"planned_poses",poses},{"seed_jacobian_max_error",mismatch}}.dump()<<'\n';
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
