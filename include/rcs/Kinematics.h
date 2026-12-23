#ifndef RCS_IK_H
#define RCS_IK_H

#include <Eigen/Eigen>
#include <Eigen/Geometry>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Pose.h"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "utils.h"

namespace rcs {
namespace common {

class Kinematics {
 public:
  virtual ~Kinematics() {};
  virtual std::optional<VectorXd> inverse(
      const Pose& pose, const VectorXd& q0,
      const Pose& tcp_offset = Pose::Identity()) = 0;
  virtual Pose forward(const VectorXd& q0, const Pose& tcp_offset) = 0;
};

class Pin : public Kinematics {
 private:
  const double eps = 1e-4;
  const int IT_MAX = 1000;
  const double DT = 1e-1;
  const double damp = 1e-6;
  int FRAME_ID;
  Pose base_pose;

  pinocchio::Model model;
  pinocchio::Data data;

  VectorXd q_lower;
  VectorXd q_upper;
  bool enforce_limits;

  // posture task over the full model, set only if it is enabled: target
  // configuration and per joint gain in velocity space, 0 off the chain
  std::optional<VectorXd> nullspace_q;
  std::optional<VectorXd> nullspace_gain;

  bool solve(const pinocchio::SE3& oMdes, VectorXd& q, bool nullspace);
  // q and v indices of the joints that move the frame, base to tip
  std::vector<Eigen::Index> chain_q;
  std::vector<Eigen::Index> chain_v;
  VectorXd q_neutral;

  Eigen::Index chain_size() const;
  void check_chain_size(const std::string& name, Eigen::Index n) const;
  VectorXd to_model(const VectorXd& q0, const std::string& name = "q0") const;
  VectorXd to_chain(const VectorXd& q) const;

 public:
  Pin(const std::string& path, const std::string& frame_id, bool urdf,
      const std::optional<VectorXd>& nullspace_q = std::nullopt,
      const std::optional<VectorXd>& nullspace_gain = std::nullopt,
      bool enforce_limits = true,
      const std::optional<std::string>& base_frame = std::nullopt,
      const std::optional<Eigen::Matrix<double, 2, Eigen::Dynamic>>&
          joint_limits = std::nullopt);
  std::optional<VectorXd> inverse(
      const Pose& pose, const VectorXd& q0,
      const Pose& tcp_offset = Pose::Identity()) override;
  Pose forward(const VectorXd& q0, const Pose& tcp_offset) override;
};
}  // namespace common
}  // namespace rcs

#endif  // RCS_IK_H