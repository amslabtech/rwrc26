#include "../src/floor_plane.h"
#include <gtest/gtest.h>

TEST(FloorPlane, RecoversMetricDepthWithNonzeroCameraOrigin) {
  const Eigen::Vector3d origin(.32, -.1, .6075);
  source_costmaps::Points points;
  for (int i = 0; i < 60; ++i) {
    for (int j = -20; j <= 20; ++j) {
      points.push_back({{float(origin.x()+1+i*.03), float(origin.y()+j*.02),
                         float(origin.z()-1.215)}});
    }
  }
  source_costmaps::FloorPlane plane;
  ASSERT_TRUE(source_costmaps::fitFloor(points, origin, .6075, plane));
  EXPECT_NEAR(plane.scale, .5, 1e-5);
  EXPECT_NEAR(plane.normal.z(), 1, 1e-5);
  EXPECT_NEAR(plane.scale * (plane.offset - .215), .5, 1e-5);
}

TEST(FloorPlane, RejectsVerticalWall) {
  source_costmaps::Points wall;
  for (int i = -20; i <= 20; ++i)
    for (int j = 10; j < 50; ++j)
      wall.push_back({{1.f, i*.02f, -j*.02f}});
  source_costmaps::FloorPlane plane;
  EXPECT_FALSE(source_costmaps::fitFloor(wall, Eigen::Vector3d::Zero(), .6075, plane));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
