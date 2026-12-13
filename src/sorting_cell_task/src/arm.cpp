#include "sorting_cell_task/arm.hpp"

#include <cmath>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vector>

namespace sorting_cell_task
{
namespace
{

constexpr char kBaseLink[] = "base_link";
constexpr char kTipLink[] = "suction_tip";
constexpr char kGripperLink[] = "suction_gripper";
constexpr char kHeldObject[] = "held_object";
constexpr char kReady[] = "ready";
constexpr char kPilz[] = "pilz_industrial_motion_planner";

geometry_msgs::msg::Pose cup_pose(double x, double y, double z)
{
  // Half a turn around a horizontal axis points the cup down. The cup is round,
  // so its rotation is free. Following the direction of the target keeps the
  // last wrist joint almost still.
  const double yaw = std::atan2(y, x);
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.x = std::cos(yaw / 2.0);
  pose.orientation.y = std::sin(yaw / 2.0);
  pose.orientation.z = 0.0;
  pose.orientation.w = 0.0;
  return pose;
}

}  // namespace

Arm::Arm(const rclcpp::Node::SharedPtr & node, double travel_speed, double approach_speed)
: logger_(node->get_logger().get_child("arm")),
  move_group_(node, "ur_manipulator"),
  travel_speed_(travel_speed),
  approach_speed_(approach_speed)
{
  move_group_.setPoseReferenceFrame(kBaseLink);
  move_group_.setEndEffectorLink(kTipLink);
  move_group_.setPlanningTime(5.0);
  // MoveIt keeps the object if a previous run stopped while holding it.
  detach_object();
}

bool Arm::move_to_ready()
{
  move_group_.setNamedTarget(kReady);
  return travel();
}

bool Arm::move_to(double x, double y, double z)
{
  // The arm can reach the same point with the elbow up or down. Left to choose,
  // MoveIt sometimes picks the one that hits the table, so solve it here from
  // the ready pose and accept only solutions of the same kind.
  auto state = move_group_.getCurrentState();
  if (!state) {
    return false;
  }
  const auto * group = state->getJointModelGroup(move_group_.getName());
  state->setToDefaultValues(group, kReady);
  const double yaw = std::atan2(y, x);
  state->setJointPositions("shoulder_pan_joint", &yaw);
  state->update();

  const auto elbow_is_up =
    [](moveit::core::RobotState * candidate, const moveit::core::JointModelGroup * joints,
       const double * values) {
      candidate->setJointGroupPositions(joints, values);
      const auto position = [candidate](const char * joint) {
        return candidate->getVariablePosition(joint);
      };
      return position("shoulder_lift_joint") < 0.0 && position("shoulder_lift_joint") > -M_PI &&
             position("elbow_joint") > 0.0 && position("wrist_2_joint") < 0.0 &&
             std::abs(position("shoulder_pan_joint")) < M_PI &&
             std::abs(position("wrist_3_joint")) < M_PI;
    };
  const Eigen::Isometry3d base = state->getGlobalLinkTransform(kBaseLink);
  Eigen::Isometry3d target;
  tf2::fromMsg(cup_pose(x, y, z), target);
  if (!state->setFromIK(group, base * target, kTipLink, 0.5, elbow_is_up)) {
    RCLCPP_ERROR(logger_, "Cannot reach (%.3f, %.3f, %.3f)", x, y, z);
    return false;
  }
  std::vector<double> joints;
  state->copyJointGroupPositions(group, joints);
  return move_group_.setJointValueTarget(joints) && travel();
}

bool Arm::move_straight_to(double x, double y, double z)
{
  move_group_.setPoseTarget(cup_pose(x, y, z), kTipLink);
  move_group_.setPlanningPipelineId(kPilz);
  move_group_.setPlannerId("LIN");
  move_group_.setMaxVelocityScalingFactor(approach_speed_);
  move_group_.setMaxAccelerationScalingFactor(approach_speed_);
  return static_cast<bool>(move_group_.move());
}

bool Arm::raise_to(double z)
{
  // MoveGroupInterface::getCurrentPose() is not used because it ignores the
  // reference frame and answers in the world frame.
  const auto state = move_group_.getCurrentState();
  if (!state) {
    return false;
  }
  const Eigen::Vector3d position =
    (state->getGlobalLinkTransform(kBaseLink).inverse() * state->getGlobalLinkTransform(kTipLink))
      .translation();
  if (position.z() >= z - 0.002) {
    return true;
  }
  return move_straight_to(position.x(), position.y(), z);
}

void Arm::attach_object(const geometry_msgs::msg::Vector3 & size)
{
  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {size.x, size.y, size.z};
  geometry_msgs::msg::Pose pose;
  pose.position.z = size.z / 2.0;  // The z axis of the cup goes into the object.

  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = kTipLink;
  attached.touch_links = {kTipLink, kGripperLink};
  attached.object.id = kHeldObject;
  attached.object.header.frame_id = kTipLink;
  attached.object.primitives.push_back(box);
  attached.object.primitive_poses.push_back(pose);
  attached.object.operation = moveit_msgs::msg::CollisionObject::ADD;
  if (!planning_scene_.applyAttachedCollisionObject(attached)) {
    RCLCPP_WARN(logger_, "MoveIt did not add the held object, its collisions are not checked");
  }
}

void Arm::detach_object()
{
  if (planning_scene_.getAttachedObjects({kHeldObject}).empty()) {
    return;
  }
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = kTipLink;
  attached.object.id = kHeldObject;
  attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planning_scene_.applyAttachedCollisionObject(attached);

  // MoveIt leaves a detached object in the scene as an obstacle.
  moveit_msgs::msg::CollisionObject object;
  object.id = kHeldObject;
  object.header.frame_id = kBaseLink;
  object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  planning_scene_.applyCollisionObject(object);
}

bool Arm::travel()
{
  move_group_.setMaxVelocityScalingFactor(travel_speed_);
  move_group_.setMaxAccelerationScalingFactor(travel_speed_);

  // Pilz always gives the same direct motion, but does not avoid obstacles. If
  // there is one on the way, OMPL looks for a path around it.
  move_group_.setPlanningPipelineId(kPilz);
  move_group_.setPlannerId("PTP");
  if (move_group_.move()) {
    return true;
  }
  RCLCPP_WARN(logger_, "Direct motion failed, trying OMPL");
  move_group_.setPlanningPipelineId("ompl");
  move_group_.setPlannerId("");
  return static_cast<bool>(move_group_.move());
}

}  // namespace sorting_cell_task
