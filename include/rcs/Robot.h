#ifndef RCS_ROBOT_H
#define RCS_ROBOT_H

#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "ControllerConfig.h"
#include "EndEffector.h"
#include "Kinematics.h"
#include "Pose.h"
#include "utils.h"

namespace rcs {
namespace common {

enum RobotPlatform { SIMULATION = 0, HARDWARE };

template <typename Derived>
struct TypeBase {
  std::string id;

  // Each subclass gets its own unique static registry of type ids.
  static std::set<std::string>& registry() {
    static std::set<std::string> _registry;
    return _registry;
  }

  // empty id, not registered: a config whose type is not set yet
  TypeBase() = default;

  // Constructor automatically registers the instance
  TypeBase(std::string id_) : id(std::move(id_)) { registry().insert(id); }

  // Returns all registered instances of this specific type
  static std::vector<Derived> get_all() {
    std::vector<Derived> all;
    all.reserve(registry().size());
    for (const auto& id : registry()) {
      all.emplace_back(id);
    }
    return all;
  }

  bool operator==(const TypeBase& other) const { return id == other.id; }
};
struct RobotType : public TypeBase<RobotType> {
  using TypeBase::TypeBase;  // Inherit the constructor

  static const RobotType FR3;
  static const RobotType Panda;
  static const RobotType XArm7;
  static const RobotType UR5e;
  static const RobotType SO101;
  static const RobotType Yam;
  static const RobotType Rizon4S;
  static const RobotType ElRobot;
};
inline const RobotType RobotType::FR3{"FR3"};
inline const RobotType RobotType::Panda{"Panda"};
inline const RobotType RobotType::XArm7{"XArm7"};
inline const RobotType RobotType::UR5e{"UR5e"};
inline const RobotType RobotType::SO101{"SO101"};
inline const RobotType RobotType::Yam{"Yam"};
inline const RobotType RobotType::Rizon4S{"Rizon4S"};
inline const RobotType RobotType::ElRobot{"ElRobot"};

// The robot specific fields (type, model, dof, joint limits, home pose) have
// no robot specific defaults, set them per robot (in Python with
// rcs.ROBOTS[robot_type].apply(cfg)). check_robot_config() rejects a config
// where they are missing.
struct RobotConfig {
  RobotType robot_type;
  RobotPlatform robot_platform = RobotPlatform::SIMULATION;
  // the tool after the attachment site: TCP offset and payload
  EndEffectorConfig end_effector;
  std::string attachment_site;
  std::string kinematic_model_path;
  std::optional<VectorXd> q_home = std::nullopt;
  size_t dof = 0;
  // lower limits in row 0, upper limits in row 1, one column per joint
  Eigen::Matrix<double, 2, Eigen::Dynamic, Eigen::ColMajor> joint_limits =
      Eigen::Matrix<double, 2, Eigen::Dynamic, Eigen::ColMajor>(2, 0);
  // The controller to run, see ControllerConfig.h. None: the robot's native
  // control (MuJoCo actuators in sim, the default controllers on hardware).
  std::optional<ControllerConfig> controller = std::nullopt;
  // Limits on the torques of the controller (SafetyStage), from rcs.ROBOTS.
  // None: the torques go to the robot as the controller computes them.
  std::optional<SafetyConfig> safety = std::nullopt;
  virtual ~RobotConfig() {};
};

inline void check_robot_config(const RobotConfig& cfg) {
  if (cfg.robot_type.id.empty() || cfg.dof == 0 ||
      cfg.joint_limits.cols() != static_cast<Eigen::Index>(cfg.dof)) {
    throw std::invalid_argument(
        "robot_type, dof and joint_limits (2 x dof) must be set, e.g. with "
        "rcs.ROBOTS[robot_type].apply(cfg)");
  }
}
struct RobotState {
  virtual ~RobotState() {};
};

struct GripperType : public TypeBase<GripperType> {
  using TypeBase::TypeBase;

  static const GripperType FrankaHand;
  static const GripperType PandaHand;
  static const GripperType Robotiq2F85;
  static const GripperType Robotiq2F85Digit;
  static const GripperType Robotiq2F85UR;
  static const GripperType SO101;
  static const GripperType Yam;
  static const GripperType FlexivGrav;
  static const GripperType ElRobot;
};
inline const GripperType GripperType::FrankaHand{"FrankaHand"};
inline const GripperType GripperType::PandaHand{"PandaHand"};
inline const GripperType GripperType::Robotiq2F85{"Robotiq2F85"};
inline const GripperType GripperType::Robotiq2F85Digit{"Robotiq2F85Digit"};
// Robotiq 2F-85 on a UR arm, driven through the robot controller (Robotiq
// URCap)
inline const GripperType GripperType::Robotiq2F85UR{"Robotiq2F85UR"};
inline const GripperType GripperType::SO101{"SO101"};
inline const GripperType GripperType::Yam{"Yam"};
inline const GripperType GripperType::FlexivGrav{"FlexivGrav"};
inline const GripperType GripperType::ElRobot{"ElRobot"};

struct GripperConfig {
  GripperType gripper_type = GripperType::FrankaHand;
  virtual ~GripperConfig() {};
};
struct GripperState {
  virtual ~GripperState() {};
};

enum GraspType {
  POWER_GRASP = 0,
  PRECISION_GRASP,
  LATERAL_GRASP,
  TRIPOD_GRASP
};
struct HandType : public TypeBase<HandType> {
  using TypeBase::TypeBase;

  static const HandType TilburgHand;
};
inline const HandType HandType::TilburgHand{"TilburgHand"};

struct HandConfig {
  HandType hand_type = HandType::TilburgHand;
  virtual ~HandConfig() {};
};
struct HandState {
  virtual ~HandState() {};
};

class Robot {
 public:
  virtual ~Robot() {};

  // Also add an implementation specific set_config function that takes
  // a deduced config type
  // This function can also be used for signaling e.g. error recovery and the
  // like
  // bool set_config(const RConfig& cfg);

  virtual RobotConfig* get_config() = 0;

  virtual RobotState* get_state() = 0;

  virtual Pose get_cartesian_position() = 0;

  virtual Pose get_cartesian_flange_position() = 0;

  virtual void set_joint_position(const VectorXd& q) = 0;

  virtual VectorXd get_joint_position() = 0;

  virtual void move_home() = 0;

  virtual void reset() = 0;

  virtual void close() = 0;

  virtual void set_cartesian_position(const Pose& pose) = 0;

  virtual std::optional<std::shared_ptr<Kinematics>> get_ik() = 0;

  common::Pose to_pose_in_world_coordinates(
      const Pose& pose_in_robot_coordinates);

  common::Pose to_pose_in_robot_coordinates(
      const Pose& pose_in_world_coordinates);

  virtual common::Pose get_base_pose_in_world_coordinates() = 0;
};

class Gripper {
 public:
  virtual ~Gripper() {};

  // Also add an implementation specific set_config function that takes
  // a deduced config type
  // bool set_config(const GConfig& cfg);

  virtual GripperConfig* get_config() = 0;
  virtual GripperState* get_state() = 0;

  // set width of the gripper, 0 is closed, 1 is open
  virtual void set_normalized_width(double width, double force = 0) = 0;
  virtual double get_normalized_width() = 0;

  virtual bool is_grasped() = 0;

  // close gripper with force, return true if the object is grasped successfully
  virtual void grasp() = 0;

  // open gripper
  virtual void open() = 0;

  // close gripper without applying force
  virtual void shut() = 0;

  // puts the gripper to max position
  virtual void reset() = 0;

  // closes connection to gripper
  virtual void close() = 0;
};

class Hand {
 public:
  virtual ~Hand() {};
  // TODO: Add low-level control interface for the hand with internal state
  // updates Also add an implementation specific set_config function that takes
  // a deduced config type
  // bool set_config(const GConfig& cfg);

  virtual HandConfig* get_config() = 0;
  virtual HandState* get_state() = 0;

  // set width of the hand, 0 is closed, 1 is open
  virtual void set_normalized_joint_poses(const VectorXd& q) = 0;
  virtual VectorXd get_normalized_joint_poses() = 0;

  virtual bool is_grasped() = 0;

  // close hand with force, return true if the object is grasped successfully
  virtual void grasp() = 0;

  // open hand
  virtual void open() = 0;

  // close hand without applying force
  virtual void shut() = 0;

  // puts the hand to max position
  virtual void reset() = 0;

  // closes connection
  virtual void close() = 0;
};

}  // namespace common
}  // namespace rcs
#endif  // RCS_ROBOT_H
