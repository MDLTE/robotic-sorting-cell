#include "sorting_cell_perception/object_detector.hpp"

#include <pcl/common/point_tests.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <optional>

namespace sorting_cell_perception
{
namespace
{

// Move the points to the robot frame and keep the ones inside the workspace.
// Checks every point because Gazebo marks its clouds as dense even when they
// contain infinite values.
Cloud::Ptr crop_workspace(
  const Cloud & cloud, const Eigen::Isometry3d & robot_from_camera, const DetectorParams & params)
{
  const Eigen::Isometry3f transform = robot_from_camera.cast<float>();
  const Eigen::AlignedBox3f workspace(params.workspace_min, params.workspace_max);
  auto cropped = std::make_shared<Cloud>();
  for (const auto & point : cloud) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const Eigen::Vector3f position = transform * point.getVector3fMap();
    if (workspace.contains(position)) {
      auto moved = point;
      moved.getVector3fMap() = position;
      cropped->push_back(moved);
    }
  }
  return cropped;
}

// Plane (a, b, c, d) of the table with its normal pointing up.
std::optional<Eigen::Vector4f> find_table(const Cloud::Ptr & cloud, const DetectorParams & params)
{
  if (static_cast<int>(cloud->size()) < params.min_table_points) {
    return std::nullopt;
  }
  pcl::SACSegmentation<pcl::PointXYZRGB> segmentation;
  segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setAxis(Eigen::Vector3f::UnitZ());
  segmentation.setEpsAngle(5.0 * M_PI / 180.0);
  segmentation.setDistanceThreshold(params.plane_tolerance);
  segmentation.setOptimizeCoefficients(true);
  segmentation.setInputCloud(cloud);

  pcl::PointIndices inliers;
  pcl::ModelCoefficients coefficients;
  segmentation.segment(inliers, coefficients);
  if (static_cast<int>(inliers.indices.size()) < params.min_table_points) {
    return std::nullopt;
  }
  const Eigen::Vector4f plane = Eigen::Map<const Eigen::Vector4f>(coefficients.values.data());
  return plane.z() < 0.0f ? Eigen::Vector4f(-plane) : plane;
}

std::optional<Detection> measure_object(
  const Cloud & cloud, const std::vector<int> & indices, const Eigen::Vector4f & table,
  const DetectorParams & params)
{
  const auto height_of = [&](const pcl::PointXYZRGB & point) {
    return table.head<3>().dot(point.getVector3fMap()) + table.w();
  };
  float height = 0.0f;
  for (const int i : indices) {
    height = std::max(height, height_of(cloud[i]));
  }

  // Use only the top face. The camera also sees the sides that face it, and
  // they would shift the center.
  std::vector<cv::Point2f> top;
  double z = 0.0, r = 0.0, g = 0.0, b = 0.0;
  for (const int i : indices) {
    const auto & point = cloud[i];
    if (height_of(point) >= height - params.top_thickness) {
      top.emplace_back(point.x, point.y);
      z += point.z;
      r += point.r;
      g += point.g;
      b += point.b;
    }
  }
  if (top.size() < 10) {
    return std::nullopt;
  }
  const auto count = static_cast<double>(top.size());

  const cv::RotatedRect rectangle = cv::minAreaRect(top);
  const auto in_range = [&](double value) {
    return value >= params.min_size && value <= params.max_size;
  };
  if (!in_range(rectangle.size.width) || !in_range(rectangle.size.height) || !in_range(height)) {
    return std::nullopt;
  }
  std::vector<cv::Point2f> hull;
  cv::convexHull(top, hull);
  const double fill = cv::contourArea(hull) / rectangle.size.area();

  Detection detection;
  detection.color = classify_color(r / count, g / count, b / count);
  detection.shape = fill >= params.cube_min_fill ? "cube" : "cylinder";
  detection.center = {rectangle.center.x, rectangle.center.y, z / count - height / 2.0};
  detection.yaw = detection.shape == "cube" ? rectangle.angle * M_PI / 180.0 : 0.0;
  detection.size = {rectangle.size.width, rectangle.size.height, height};
  return detection;
}

}  // namespace

std::string classify_color(double r, double g, double b)
{
  const double max = std::max({r, g, b});
  const double delta = max - std::min({r, g, b});
  if (max < 30.0 || delta / max < 0.4) {
    return "unknown";
  }

  // Hue in degrees, which barely changes between light and shadow.
  double hue;
  if (max == r) {
    hue = 60.0 * (g - b) / delta;
  } else if (max == g) {
    hue = 60.0 * (b - r) / delta + 120.0;
  } else {
    hue = 60.0 * (r - g) / delta + 240.0;
  }

  if (std::abs(hue) <= 20.0) {
    return "red";
  }
  if (hue >= 35.0 && hue <= 70.0) {
    return "yellow";
  }
  if (hue >= 90.0 && hue <= 160.0) {
    return "green";
  }
  if (hue >= 200.0 && hue <= 260.0) {
    return "blue";
  }
  return "unknown";
}

std::vector<Detection> detect_objects(
  const Cloud & cloud, const Eigen::Isometry3d & robot_from_camera, const DetectorParams & params)
{
  const Cloud::Ptr workspace = crop_workspace(cloud, robot_from_camera, params);
  const auto table = find_table(workspace, params);
  if (!table) {
    return {};
  }

  auto above_table = std::make_shared<Cloud>();
  for (const auto & point : *workspace) {
    if (table->head<3>().dot(point.getVector3fMap()) + table->w() > params.min_height) {
      above_table->push_back(point);
    }
  }
  if (above_table->empty()) {
    return {};
  }

  // Group the points by their position on the table, ignoring height. The few
  // points seen on the side of an object can be far below its top face, but they
  // are still under its edge.
  auto flattened = std::make_shared<Cloud>(*above_table);
  for (auto & point : *flattened) {
    point.z = 0.0f;
  }
  std::vector<pcl::PointIndices> clusters;
  pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> extraction;
  extraction.setClusterTolerance(params.cluster_tolerance);
  extraction.setMinClusterSize(params.min_cluster_points);
  extraction.setInputCloud(flattened);
  extraction.extract(clusters);

  std::vector<Detection> detections;
  for (const auto & cluster : clusters) {
    if (auto detection = measure_object(*above_table, cluster.indices, *table, params)) {
      detections.push_back(std::move(*detection));
    }
  }
  return detections;
}

}  // namespace sorting_cell_perception
