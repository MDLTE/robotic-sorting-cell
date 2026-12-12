#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sorting_cell_interfaces/msg/detected_object_array.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "sorting_cell_perception/object_detector.hpp"

namespace sorting_cell_perception
{

using sensor_msgs::msg::PointCloud2;
using sorting_cell_interfaces::msg::DetectedObject;
using sorting_cell_interfaces::msg::DetectedObjectArray;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode() : Node("perception_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    robot_frame_ = declare_parameter("robot_frame", "base_link");
    declare_vector("workspace_min", params_.workspace_min);
    declare_vector("workspace_max", params_.workspace_max);
    declare("plane_tolerance", params_.plane_tolerance);
    declare("min_table_points", params_.min_table_points);
    declare("min_height", params_.min_height);
    declare("cluster_tolerance", params_.cluster_tolerance);
    declare("min_cluster_points", params_.min_cluster_points);
    declare("min_size", params_.min_size);
    declare("max_size", params_.max_size);
    declare("top_thickness", params_.top_thickness);
    declare("cube_min_fill", params_.cube_min_fill);

    objects_pub_ = create_publisher<DetectedObjectArray>("detected_objects", 10);
    markers_pub_ = create_publisher<MarkerArray>("detected_objects/markers", 10);
    // Keep only the newest cloud, so a slow frame does not build up delay.
    cloud_sub_ = create_subscription<PointCloud2>(
      "/camera/points", rclcpp::SensorDataQoS().keep_last(1),
      [this](const PointCloud2::ConstSharedPtr & msg) { on_cloud(*msg); });
  }

private:
  template <typename T>
  void declare(const std::string & name, T & value)
  {
    value = declare_parameter(name, value);
  }

  void declare_vector(const std::string & name, Eigen::Vector3f & value)
  {
    const std::vector<double> defaults{value.x(), value.y(), value.z()};
    const auto values = declare_parameter(name, defaults);
    if (values.size() != 3) {
      throw std::invalid_argument(name + " must have 3 values");
    }
    value = Eigen::Vector3d(values[0], values[1], values[2]).cast<float>();
  }

  void on_cloud(const PointCloud2 & msg)
  {
    Eigen::Isometry3d robot_from_camera;
    try {
      robot_from_camera = tf2::transformToEigen(
        tf_buffer_.lookupTransform(robot_frame_, msg.header.frame_id, msg.header.stamp));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for the camera transform: %s", error.what());
      return;
    }

    const auto start = std::chrono::steady_clock::now();
    Cloud cloud;
    pcl::fromROSMsg(msg, cloud);
    const auto detections = detect_objects(cloud, robot_from_camera, params_);
    const std::chrono::duration<double, std::milli> elapsed =
      std::chrono::steady_clock::now() - start;
    RCLCPP_DEBUG(get_logger(), "%zu objects in %.1f ms", detections.size(), elapsed.count());

    publish(detections, msg.header.stamp);
  }

  void publish(const std::vector<Detection> & detections, const rclcpp::Time & stamp)
  {
    DetectedObjectArray objects;
    objects.header.frame_id = robot_frame_;
    objects.header.stamp = stamp;

    MarkerArray markers;
    Marker clear;
    clear.header = objects.header;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(clear);

    for (const auto & detection : detections) {
      DetectedObject object;
      object.color = detection.color;
      object.shape = detection.shape;
      object.pose.position = tf2::toMsg(detection.center);
      object.pose.orientation = tf2::toMsg(
        Eigen::Quaterniond(Eigen::AngleAxisd(detection.yaw, Eigen::Vector3d::UnitZ())));
      object.size.x = detection.size.x();
      object.size.y = detection.size.y();
      object.size.z = detection.size.z();
      objects.objects.push_back(object);
      add_markers(object, objects.header, markers);
    }
    objects_pub_->publish(objects);
    markers_pub_->publish(markers);
  }

  // A translucent shape around the object and a label above it.
  static void add_markers(
    const DetectedObject & object, const std_msgs::msg::Header & header, MarkerArray & markers)
  {
    Marker body;
    body.header = header;
    body.ns = "objects";
    body.id = static_cast<int>(markers.markers.size());
    body.type = object.shape == DetectedObject::CUBE ? Marker::CUBE : Marker::CYLINDER;
    body.pose = object.pose;
    // Slightly larger than the object, so it does not flicker against the cloud.
    body.scale.x = object.size.x + 0.006;
    body.scale.y = object.size.y + 0.006;
    body.scale.z = object.size.z + 0.006;
    body.color.r = object.color == DetectedObject::RED || object.color == DetectedObject::YELLOW;
    body.color.g = object.color == DetectedObject::GREEN || object.color == DetectedObject::YELLOW;
    body.color.b = object.color == DetectedObject::BLUE;
    body.color.a = 0.6f;
    markers.markers.push_back(body);

    Marker label;
    label.header = header;
    label.ns = "labels";
    label.id = static_cast<int>(markers.markers.size());
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose.position = object.pose.position;
    label.pose.position.z += 0.04;
    label.scale.z = 0.015;
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0f;
    // Two lines, because RViz draws spaces far too wide.
    label.text = object.color + "\n" + object.shape;
    markers.markers.push_back(label);
  }

  std::string robot_frame_;
  DetectorParams params_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<DetectedObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
};

}  // namespace sorting_cell_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sorting_cell_perception::PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
