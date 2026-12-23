#include "rcs/Kinematics.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/mjcf.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace rcs {
namespace common {

Pin::Pin(
    const std::string& path, const std::string& frame_id, bool urdf,
    const std::optional<VectorXd>& nullspace_q,
    const std::optional<VectorXd>& nullspace_gain, bool enforce_limits,
    const std::optional<std::string>& base_frame,
    const std::optional<Eigen::Matrix<double, 2, Eigen::Dynamic>>& joint_limits)
    : model() {
  if (urdf) {
    pinocchio::urdf::buildModel(path, this->model);
  } else {
    pinocchio::mjcf::buildModel(path, this->model);
  }
  this->data = pinocchio::Data(this->model);
  if (!model.existFrame(frame_id)) {
    throw std::runtime_error(frame_id +
                             " frame id could not be found in the provided " +
                             (urdf ? "URDF" : "MJCF"));
  }
  this->FRAME_ID = model.getFrameId(frame_id);
  this->q_neutral = pinocchio::neutral(this->model);

  // q0 and the solution hold only the joints from base frame (or root) to the
  // frame; all other joints stay at neutral
  const pinocchio::JointIndex tip_joint =
      model.frames[this->FRAME_ID].parentJoint;
  const std::vector<pinocchio::JointIndex>& tip_support =
      model.supports[tip_joint];
  pinocchio::JointIndex base_joint = 0;
  if (base_frame.has_value()) {
    if (!model.existFrame(base_frame.value())) {
      throw std::runtime_error(base_frame.value() +
                               " base frame could not be found in the model");
    }
    const pinocchio::FrameIndex base_id = model.getFrameId(base_frame.value());
    base_joint = model.frames[base_id].parentJoint;
    if (std::find(tip_support.begin(), tip_support.end(), base_joint) ==
        tip_support.end()) {
      throw std::runtime_error(base_frame.value() +
                               " base frame is not on the kinematic chain to " +
                               frame_id);
    }
    // joints moving the base are off the chain, so the base pose is constant
    pinocchio::framesForwardKinematics(this->model, this->data,
                                       this->q_neutral);
    const pinocchio::SE3& oMb = this->data.oMf[base_id];
    this->base_pose = Pose(oMb.rotation(), oMb.translation());
  }
  // supports is root to tip, the chain is everything after the base joint
  auto it = std::find(tip_support.begin(), tip_support.end(), base_joint);
  for (++it; it != tip_support.end(); ++it) {
    const pinocchio::JointIndex j = *it;
    for (int k = 0; k < model.nqs[j]; k++) {
      this->chain_q.push_back(model.idx_qs[j] + k);
    }
    for (int k = 0; k < model.nvs[j]; k++) {
      this->chain_v.push_back(model.idx_vs[j] + k);
    }
  }
  if (this->chain_q.empty()) {
    throw std::runtime_error("no joint moves " + frame_id +
                             (base_frame.has_value()
                                  ? " relative to " + base_frame.value()
                                  : std::string()));
  }

  this->q_lower = this->model.lowerPositionLimit;
  this->q_upper = this->model.upperPositionLimit;
  if (joint_limits.has_value()) {
    this->check_chain_size("joint_limits", joint_limits.value().cols());
    for (Eigen::Index i = 0; i < this->chain_size(); i++) {
      this->q_lower[this->chain_q[i]] = joint_limits.value()(0, i);
      this->q_upper[this->chain_q[i]] = joint_limits.value()(1, i);
    }
  }
  const double inf = std::numeric_limits<double>::infinity();
  for (Eigen::Index i = 0; i < this->q_lower.size(); i++) {
    if (!std::isfinite(this->q_lower[i]) || !std::isfinite(this->q_upper[i]) ||
        this->q_lower[i] >= this->q_upper[i]) {
      this->q_lower[i] = -inf;
      this->q_upper[i] = inf;
    }
  }
  this->enforce_limits = enforce_limits;

  if (nullspace_q.has_value() != nullspace_gain.has_value()) {
    throw std::invalid_argument(
        "nullspace_q and nullspace_gain must be given together");
  }
  if (nullspace_q.has_value()) {
    this->nullspace_q = this->to_model(nullspace_q.value(), "nullspace_q");
    const VectorXd& gain = nullspace_gain.value();
    const auto n_v = static_cast<Eigen::Index>(this->chain_v.size());
    if (gain.size() != n_v) {
      throw std::invalid_argument(
          "nullspace_gain has " + std::to_string(gain.size()) +
          " entries but the kinematic chain to the frame has " +
          std::to_string(n_v) + " joints");
    }
    if (!gain.allFinite() || (gain.array() < 0.0).any() ||
        !(gain.array() > 0.0).any()) {
      throw std::invalid_argument(
          "nullspace_gain must be finite and non-negative with at least one "
          "positive entry");
    }
    // a posture step larger than the remaining distance overshoots
    this->nullspace_gain = VectorXd::Zero(this->model.nv);
    for (Eigen::Index i = 0; i < n_v; i++) {
      this->nullspace_gain.value()[this->chain_v[i]] =
          std::min(gain[i], 1.0 / this->DT);
    }
  }
}

std::optional<VectorXd> Pin::inverse(const Pose& pose, const VectorXd& q0,
                                     const Pose& tcp_offset) {
  rcs::common::Pose new_pose = this->base_pose * pose * tcp_offset.inverse();
  const pinocchio::SE3 oMdes(new_pose.rotation_m(), new_pose.translation());
  VectorXd q_seed = this->to_model(q0);
  if (this->nullspace_q.has_value()) {
    VectorXd q = q_seed;
    if (this->solve(oMdes, q, true)) {
      return this->to_chain(q);
    }
  }
  if (this->solve(oMdes, q_seed, false)) {
    return this->to_chain(q_seed);
  }
  return std::nullopt;
}

bool Pin::solve(const pinocchio::SE3& oMdes, VectorXd& q, bool nullspace) {
  pinocchio::Data::Matrix6x J(6, model.nv);
  J.setZero();
  Vector6d err;
  Eigen::VectorXd v(model.nv);
  for (int i = 0;; i++) {
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    const pinocchio::SE3 iMd = data.oMf[this->FRAME_ID].actInv(oMdes);
    err = pinocchio::log6(iMd).toVector();
    const bool posture_pending = nullspace && i == 0;
    if (err.norm() < this->eps && !posture_pending) {
      return true;
    }
    if (i >= this->IT_MAX) {
      return false;
    }
    pinocchio::computeFrameJacobian(model, data, q, this->FRAME_ID, J);
    pinocchio::Data::Matrix6 Jlog;
    pinocchio::Jlog6(iMd.inverse(), Jlog);
    J = -Jlog * J;
    pinocchio::Data::Matrix6 JJt;
    JJt.noalias() = J * J.transpose();
    JJt.diagonal().array() += this->damp;

    if (nullspace) {
      Eigen::MatrixXd Jpinv =
          J.transpose() *
          JJt.ldlt().solve(pinocchio::Data::Matrix6::Identity());
      v.noalias() = -Jpinv * err;

      VectorXd dq_ns(model.nv);
      pinocchio::difference(model, q, this->nullspace_q.value(), dq_ns);
      const Eigen::MatrixXd N =
          Eigen::MatrixXd::Identity(model.nv, model.nv) - Jpinv * J;
      v.noalias() += N * this->nullspace_gain.value().cwiseProduct(dq_ns);
    } else {
      v.noalias() = -J.transpose() * JJt.ldlt().solve(err);
    }

    q = pinocchio::integrate(model, q, v * this->DT);
    if (this->enforce_limits) {
      q = q.cwiseMax(this->q_lower).cwiseMin(this->q_upper);
    }
  }
}

Eigen::Index Pin::chain_size() const {
  return static_cast<Eigen::Index>(this->chain_q.size());
}

void Pin::check_chain_size(const std::string& name, Eigen::Index n) const {
  if (n != this->chain_size()) {
    throw std::invalid_argument(name + " has " + std::to_string(n) +
                                " entries but the kinematic chain to the "
                                "frame has " +
                                std::to_string(this->chain_size()) + " joints");
  }
}

VectorXd Pin::to_model(const VectorXd& q0, const std::string& name) const {
  this->check_chain_size(name, q0.size());
  VectorXd q = this->q_neutral;
  for (Eigen::Index i = 0; i < q0.size(); i++) {
    q[this->chain_q[i]] = q0[i];
  }
  return q;
}

VectorXd Pin::to_chain(const VectorXd& q) const {
  VectorXd q0(this->chain_size());
  for (Eigen::Index i = 0; i < q0.size(); i++) {
    q0[i] = q[this->chain_q[i]];
  }
  return q0;
}

Pose Pin::forward(const VectorXd& q0, const Pose& tcp_offset) {
  // pose is assumed to be in the robots coordinate frame
  const VectorXd q = this->to_model(q0);
  pinocchio::framesForwardKinematics(model, data, q);
  rcs::common::Pose pose(data.oMf[this->FRAME_ID].rotation(),
                         data.oMf[this->FRAME_ID].translation());

  // apply the tcp offset
  return this->base_pose.inverse() * pose * tcp_offset;
}

}  // namespace common
}  // namespace rcs