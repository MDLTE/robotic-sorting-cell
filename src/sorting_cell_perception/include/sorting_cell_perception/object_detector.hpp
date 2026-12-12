#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace sorting_cell_perception
{

using Cloud = pcl::PointCloud<pcl::PointXYZRGB>;

// Distances in meters.
struct DetectorParams
{
  // Region to search, in the robot frame. It must hold the table surface and
  // leave the bins out.
  Eigen::Vector3f workspace_min{0.30f, -0.32f, -0.03f};
  Eigen::Vector3f workspace_max{0.74f, 0.32f, 0.12f};

  // Table plane (RANSAC).
  double plane_tolerance = 0.005;
  int min_table_points = 1000;

  // Points lower than this above the table are ignored.
  double min_height = 0.01;

  // Clusters.
  double cluster_tolerance = 0.01;
  int min_cluster_points = 50;

  // Limits for the sides and height of an object. Anything else, such as the
  // robot arm, is discarded.
  double min_size = 0.02;
  double max_size = 0.07;

  // Thickness of the slice taken as the top face.
  double top_thickness = 0.005;

  // Area of the top face over the area of its bounding rectangle. It is 1 for a
  // square and pi/4 (0.785) for a circle.
  double cube_min_fill = 0.89;
};

struct Detection
{
  std::string color;
  std::string shape;
  Eigen::Vector3d center;
  double yaw;
  Eigen::Vector3d size;
};

// Name of the color, or "unknown" for grays and hues in between. Inputs: 0-255.
std::string classify_color(double r, double g, double b);

// Find the objects standing on the table. The cloud is in the camera frame and
// the detections are in the robot frame, which must have z pointing up.
std::vector<Detection> detect_objects(
  const Cloud & cloud, const Eigen::Isometry3d & robot_from_camera, const DetectorParams & params);

}  // namespace sorting_cell_perception
