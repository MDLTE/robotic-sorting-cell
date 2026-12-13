#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <condition_variable>
#include <geometry_msgs/msg/point.hpp>
#include <map>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sorting_cell_interfaces/msg/detected_object_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <vector>

#include "sorting_cell_task/arm.hpp"

namespace sorting_cell_task
{

using sorting_cell_interfaces::msg::DetectedObject;
using sorting_cell_interfaces::msg::DetectedObjectArray;

// Everything the behavior tree nodes share: the arm, the suction gripper, the
// detections and the progress of the task. The waits need another thread to
// spin the node.
class Cell
{
public:
  explicit Cell(const rclcpp::Node::SharedPtr & node);

  // Replace the pending objects with the ones in the first camera frame captured
  // after this call, except those already skipped or of unknown color. Returns
  // false if no frame arrives in time.
  bool update_pending();

  void set_suction(bool enabled);
  bool is_holding();
  bool wait_until_holding(std::chrono::milliseconds timeout);

  // Center of the opening of a bin in the robot frame.
  std::optional<geometry_msgs::msg::Point> find_bin(const std::string & color);

  rclcpp::Logger logger;
  Arm arm;
  double travel_height;
  double release_height;

  // Objects seen in the last look at the table that are still to be sorted. They
  // let the arm go from a bin straight to the next object.
  std::vector<DetectedObject> pending;

  // Progress.
  std::map<std::string, int> sorted;  // Objects in each bin.
  std::vector<geometry_msgs::msg::Point> skipped;
  int failed_grasps = 0;
  bool table_is_clear = false;

private:
  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  std::condition_variable updated_;
  DetectedObjectArray detections_;
  bool holding_ = false;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr suction_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr holding_sub_;
  rclcpp::Subscription<DetectedObjectArray>::SharedPtr detections_sub_;
};

}  // namespace sorting_cell_task
