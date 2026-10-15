#include <visualizer_suhyeon/cores/local_path.hpp>
#include <gtest/gtest.h>

TEST(SuhyeonLocalPath, RendersVehicleRelativeGeometryWithoutSpeedColors) {
  interfaces::Path input;
  input.points.resize(2);
  input.points[0].pose.pose.position.x = 2.0;
  input.points[0].pose.pose.position.y = -0.4;
  input.points[0].pose.pose.position.z = 1.0;
  input.points[1].pose.pose.position.x = 8.0;
  input.points[1].pose.pose.position.y = 1.5;
  const auto marker = visualizer_suhyeon::LocalPath().process(input);
  ASSERT_EQ(2u, marker.points.size());
  EXPECT_DOUBLE_EQ(2.0, marker.points[0].x);
  EXPECT_DOUBLE_EQ(-0.4, marker.points[0].y);
  EXPECT_DOUBLE_EQ(0.1, marker.points[0].z);
  EXPECT_DOUBLE_EQ(1.5, marker.points[1].y);
  EXPECT_TRUE(marker.frame_locked);
  EXPECT_TRUE(marker.header.frame_id.empty());
  EXPECT_TRUE(marker.colors.empty());
  EXPECT_FLOAT_EQ(1.0f, marker.color.a);
  EXPECT_EQ(visualization_msgs::Marker::LINE_STRIP, marker.type);
}
TEST(SuhyeonLocalPath, ClearsTheDisplayForAnEmptyPath) {
  const auto marker = visualizer_suhyeon::LocalPath().process(interfaces::Path{});
  EXPECT_EQ(visualization_msgs::Marker::DELETE, marker.action);
}
