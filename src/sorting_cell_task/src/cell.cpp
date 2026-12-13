#include "sorting_cell_task/cell.hpp"

#include <algorithm>
#include <cmath>

namespace sorting_cell_task
{

using std::chrono::seconds;
using std_msgs::msg::Bool;

Cell::Cell(const rclcpp::Node::SharedPtr & node)
: logger(node->get_logger()),
  arm(
    node, node->declare_parameter("travel_speed", 0.5),
    node->declare_parameter("approach_speed", 0.25)),
  travel_height(node->declare_parameter("travel_height", 0.25)),
  release_height(node->declare_parameter("release_height", 0.15)),
  node_(node),
  tf_buffer_(node->get_clock()),
  tf_listener_(tf_buffer_)
{
  suction_pub_ = node->create_publisher<Bool>("/suction/enable", 10);
  holding_sub_ = node->create_subscription<Bool>(
    "/suction/attached", 10, [this](const Bool::ConstSharedPtr & msg) {
      const std::lock_guard lock(mutex_);
      holding_ = msg->data;
      updated_.notify_all();
    });
  detections_sub_ = node->create_subscription<DetectedObjectArray>(
    "/detected_objects", 10, [this](const DetectedObjectArray::ConstSharedPtr & msg) {
      const std::lock_guard lock(mutex_);
      detections_ = *msg;
      updated_.notify_all();
    });
}

bool Cell::update_pending()
{
  const rclcpp::Time start = node_->now();
  std::unique_lock lock(mutex_);
  const bool received = updated_.wait_for(lock, seconds(10), [&] {
    return rclcpp::Time(detections_.header.stamp, start.get_clock_type()) > start;
  });
  if (!received) {
    RCLCPP_ERROR(logger, "No detections received, is perception_node running?");
    return false;
  }

  const auto is_skipped = [this](const DetectedObject & object) {
    return std::any_of(skipped.begin(), skipped.end(), [&](const auto & position) {
      return std::hypot(
               position.x - object.pose.position.x, position.y - object.pose.position.y) < 0.02;
    });
  };
  pending.clear();
  for (const auto & object : detections_.objects) {
    if (object.color != DetectedObject::UNKNOWN && !is_skipped(object)) {
      pending.push_back(object);
    }
  }
  return true;
}

void Cell::set_suction(bool enabled)
{
  Bool msg;
  msg.data = enabled;
  suction_pub_->publish(msg);
}

bool Cell::is_holding()
{
  const std::lock_guard lock(mutex_);
  return holding_;
}

bool Cell::wait_until_holding(std::chrono::milliseconds timeout)
{
  std::unique_lock lock(mutex_);
  return updated_.wait_for(lock, timeout, [this] { return holding_; });
}

std::optional<geometry_msgs::msg::Point> Cell::find_bin(const std::string & color)
{
  try {
    const auto transform = tf_buffer_.lookupTransform(
      "base_link", "bin_" + color, tf2::TimePointZero, tf2::durationFromSec(2.0));
    geometry_msgs::msg::Point point;
    point.x = transform.transform.translation.x;
    point.y = transform.transform.translation.y;
    point.z = transform.transform.translation.z;
    return point;
  } catch (const tf2::TransformException & error) {
    RCLCPP_ERROR(logger, "No bin for %s objects: %s", color.c_str(), error.what());
    return std::nullopt;
  }
}

}  // namespace sorting_cell_task
