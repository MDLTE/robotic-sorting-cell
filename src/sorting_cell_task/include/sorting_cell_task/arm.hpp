#pragma once

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace sorting_cell_task
{

// Moves the robot through MoveIt. Every motion blocks until it ends and returns
// whether it succeeded. Positions are those of the suction cup, which always
// points down, in the robot frame.
class Arm
{
public:
  Arm(const rclcpp::Node::SharedPtr & node, double travel_speed, double approach_speed);

  // Pose from which the arm does not cover the camera.
  bool move_to_ready();

  // Fast motion in joint space. The path of the cup is not a straight line.
  bool move_to(double x, double y, double z);

  // Slow motion in a straight line.
  bool move_straight_to(double x, double y, double z);

  // Straight up to the given height. Does nothing if the cup is already there.
  bool raise_to(double z);

  // Tell MoveIt to consider the held object when it checks for collisions.
  void attach_object(const geometry_msgs::msg::Vector3 & size);
  void detach_object();

private:
  bool travel();

  rclcpp::Logger logger_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_;
  double travel_speed_;
  double approach_speed_;
};

}  // namespace sorting_cell_task
