#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "sorting_cell_perception/object_detector.hpp"

using sorting_cell_perception::classify_color;
using sorting_cell_perception::Cloud;
using sorting_cell_perception::detect_objects;
using sorting_cell_perception::DetectorParams;

namespace
{

constexpr double kStep = 0.0015;  // Close to the camera resolution on the table.

struct Object
{
  double x, y, yaw;
  bool cube;
  double size, height;
  uint8_t r, g, b;
};

// Overhead view of a gray table at z = 0 with the objects on it.
Cloud make_scene(const std::vector<Object> & objects)
{
  Cloud cloud;
  for (double x = 0.25; x < 0.80; x += kStep) {
    for (double y = -0.35; y < 0.35; y += kStep) {
      pcl::PointXYZRGB point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = 0.0f;
      point.r = point.g = point.b = 190;
      for (const auto & object : objects) {
        const double dx = x - object.x, dy = y - object.y;
        const double u = std::cos(object.yaw) * dx + std::sin(object.yaw) * dy;
        const double v = -std::sin(object.yaw) * dx + std::cos(object.yaw) * dy;
        const double half = object.size / 2;
        if (object.cube ? std::max(std::abs(u), std::abs(v)) <= half : std::hypot(u, v) <= half) {
          point.z = static_cast<float>(object.height);
          point.r = object.r;
          point.g = object.g;
          point.b = object.b;
        }
      }
      cloud.push_back(point);
    }
  }
  return cloud;
}

// Smallest angle between two squares.
double square_angle(double a, double b)
{
  return std::abs(std::remainder(a - b, M_PI / 2));
}

}  // namespace

TEST(ClassifyColor, NamesTheObjectColorsInLightAndShadow)
{
  for (const double light : {1.0, 0.4}) {
    EXPECT_EQ(classify_color(204 * light, 13 * light, 13 * light), "red");
    EXPECT_EQ(classify_color(13 * light, 153 * light, 26 * light), "green");
    EXPECT_EQ(classify_color(13 * light, 38 * light, 204 * light), "blue");
    EXPECT_EQ(classify_color(230 * light, 204 * light, 13 * light), "yellow");
  }
}

TEST(ClassifyColor, RejectsGraysAndOtherHues)
{
  EXPECT_EQ(classify_color(190, 190, 190), "unknown");
  EXPECT_EQ(classify_color(0, 0, 0), "unknown");
  EXPECT_EQ(classify_color(200, 0, 200), "unknown");
}

TEST(DetectObjects, MeasuresCubeAndCylinder)
{
  const Object cube{0.45, -0.10, 0.5, true, 0.04, 0.04, 204, 13, 13};
  const Object cylinder{0.60, 0.15, 0.0, false, 0.04, 0.04, 13, 38, 204};
  const auto found =
    detect_objects(make_scene({cube, cylinder}), Eigen::Isometry3d::Identity(), DetectorParams{});
  ASSERT_EQ(found.size(), 2u);

  const auto & first = found[0].shape == "cube" ? found[0] : found[1];
  const auto & second = found[0].shape == "cube" ? found[1] : found[0];

  EXPECT_EQ(first.shape, "cube");
  EXPECT_EQ(first.color, "red");
  EXPECT_NEAR(first.center.x(), cube.x, 0.002);
  EXPECT_NEAR(first.center.y(), cube.y, 0.002);
  EXPECT_NEAR(first.center.z(), 0.02, 0.002);
  EXPECT_NEAR(first.size.z(), 0.04, 0.002);
  EXPECT_LT(square_angle(first.yaw, cube.yaw), 0.07);

  EXPECT_EQ(second.shape, "cylinder");
  EXPECT_EQ(second.color, "blue");
  EXPECT_NEAR(second.center.x(), cylinder.x, 0.002);
  EXPECT_NEAR(second.center.y(), cylinder.y, 0.002);
}

TEST(DetectObjects, AppliesTheCameraTransform)
{
  // Camera 1 m above the table, looking down.
  Eigen::Isometry3d robot_from_camera = Eigen::Isometry3d::Identity();
  robot_from_camera.translate(Eigen::Vector3d(0.5, 0.0, 1.0));
  robot_from_camera.rotate(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()));

  Cloud cloud = make_scene({{0.45, -0.10, 0.0, true, 0.04, 0.04, 13, 153, 26}});
  const Eigen::Isometry3f camera_from_robot = robot_from_camera.inverse().cast<float>();
  for (auto & point : cloud) {
    point.getVector3fMap() = camera_from_robot * point.getVector3fMap().eval();
  }
  const auto found = detect_objects(cloud, robot_from_camera, DetectorParams{});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].color, "green");
  EXPECT_NEAR(found[0].center.x(), 0.45, 0.002);
  EXPECT_NEAR(found[0].center.y(), -0.10, 0.002);
}

TEST(DetectObjects, IgnoresInvalidPoints)
{
  Cloud cloud = make_scene({{0.50, 0.0, 0.0, true, 0.04, 0.04, 204, 13, 13}});
  pcl::PointXYZRGB invalid;
  invalid.x = invalid.y = invalid.z = std::numeric_limits<float>::infinity();
  cloud.insert(cloud.end(), 500, invalid);
  cloud.is_dense = true;  // Gazebo sets this even with infinite points.
  EXPECT_EQ(detect_objects(cloud, Eigen::Isometry3d::Identity(), DetectorParams{}).size(), 1u);
}

TEST(DetectObjects, KeepsSidePointsWithTheirObject)
{
  // The camera sees points low on two sides of the cube, far from the top face.
  // On their own they are wide enough to pass for a second object.
  Cloud cloud = make_scene({{0.50, 0.0, 0.0, true, 0.04, 0.04, 204, 13, 13}});
  const auto add_point = [&cloud](double x, double y, double z) {
    pcl::PointXYZRGB point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.r = 204;
    point.g = point.b = 13;
    cloud.push_back(point);
  };
  for (double offset = -0.02; offset < 0.02; offset += kStep) {
    for (const double z : {0.016, 0.020, 0.024}) {
      add_point(0.48, offset, z);
      add_point(0.50 + offset, -0.02, z);
    }
  }
  const auto found = detect_objects(cloud, Eigen::Isometry3d::Identity(), DetectorParams{});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_NEAR(found[0].center.x(), 0.50, 0.002);
}

TEST(DetectObjects, FindsNothingOnEmptyTableOrCloud)
{
  const auto identity = Eigen::Isometry3d::Identity();
  EXPECT_TRUE(detect_objects(make_scene({}), identity, DetectorParams{}).empty());
  EXPECT_TRUE(detect_objects(Cloud{}, identity, DetectorParams{}).empty());
}

TEST(DetectObjects, DiscardsLargeObjects)
{
  const auto cloud = make_scene({{0.50, 0.0, 0.0, true, 0.12, 0.06, 204, 13, 13}});
  EXPECT_TRUE(detect_objects(cloud, Eigen::Isometry3d::Identity(), DetectorParams{}).empty());
}
