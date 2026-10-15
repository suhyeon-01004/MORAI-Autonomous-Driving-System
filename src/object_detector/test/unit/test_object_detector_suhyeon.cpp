#include <object_detector/cores/object_detector_suhyeon.hpp>
#include <object_detector/parameters/object_detector_suhyeon.hpp>
#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <algorithm>
#include <cmath>

namespace od = object_detector;
namespace {
sensor_msgs::PointCloud2 roadCloud(double slope = 0) {
  od::Cloud points;
  for (int x = 0; x <= 40; ++x)
    for (int y = -6; y <= 6; ++y)
      points.push_back(pcl::PointXYZ(x * 0.5f + 4, y * 0.5f, -0.4f + slope * y * 0.5f));
  // Two returns on the same obstacle, separated vertically by a VLP16 ray gap.
  for (int i = 0; i < 12; ++i) {
    const float x = 14 + 0.08f * i;
    points.push_back(pcl::PointXYZ(x, 0.7f, -0.15f + 0.004f * i));
    points.push_back(pcl::PointXYZ(x, 0.7f, 0.84f + 0.004f * i));
  }
  sensor_msgs::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  cloud.header.frame_id = "base_link_level";
  cloud.header.stamp = ros::Time(10);
  return cloud;
}
}
TEST(ObjectDetectorSuhyeon, RemovesGroundAndKeepsLowerAndUpperObjectReturns) {
  od::ObjectDetectorSuhyeon core({});
  interfaces::CompetitionVehicleStatus status;
  status.velocity_x_mps = 4;
  tf2_msgs::TFMessage transforms;
  const auto output = core.process(roadCloud(), status, transforms);
  const auto& clusters = std::get<0>(output);
  ASSERT_EQ(1u, clusters.size());
  float minimum = 100, maximum = -100;
  for (const auto& point : clusters.front()) {
    EXPECT_GT(point.z, -0.3);
    minimum = std::min(minimum, point.z);
    maximum = std::max(maximum, point.z);
  }
  EXPECT_LT(minimum, 0.0);
  EXPECT_GT(maximum - minimum, 0.9);
  EXPECT_EQ(status, std::get<1>(output));
  EXPECT_EQ(transforms, std::get<2>(output));
}
TEST(ObjectDetectorSuhyeon, RemovesBankedGroundWithoutRemovingObstacle) {
  od::ObjectDetectorSuhyeon core({});
  const auto clusters = std::get<0>(core.process(roadCloud(0.03), {}, {}));
  ASSERT_EQ(1u, clusters.size());
  for (const auto& point : clusters.front()) EXPECT_GT(point.z, -0.3);
}
TEST(ObjectDetectorSuhyeon, DoesNotMergeSeparateObjectsAcrossLanes) {
  od::Cloud points;
  for (float y : {0.0f, 3.5f})
    for (int i = 0; i < 10; ++i) points.push_back(pcl::PointXYZ(10 + i * 0.1f, y, 0.5f + 0.1f * (i % 3)));
  sensor_msgs::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  od::ObjectDetectorSuhyeon core({});
  EXPECT_EQ(2u, std::get<0>(core.process(cloud, {}, {})).size());
}
TEST(ObjectDetectorSuhyeon, EmptyCloudProducesEmptyClusters) {
  od::Cloud points;
  sensor_msgs::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  od::ObjectDetectorSuhyeon core({});
  EXPECT_TRUE(std::get<0>(core.process(cloud, {}, {})).empty());
}
TEST(ObjectDetectorSuhyeon, LoadsDedicatedParameters) {
  const auto p = od::loadObjectDetectorSuhyeonParameters(node_pipeline::ParamReader::fromFile(
      std::string(NP_PACKAGE_DIR) + "/config/object_detector/parameters/object_detector_suhyeon.yaml", NP_PACKAGE_DIR));
  EXPECT_DOUBLE_EQ(0.08, p.ground_distance_m);
  EXPECT_EQ(12, p.ground_min_support);
}

TEST(ObjectDetectorSuhyeon, PreservesSparseElevatedSliceWithoutInventingHeight) {
  od::Cloud points;
  for (int i = 0; i < 20; ++i) points.push_back(pcl::PointXYZ(10 + i * 0.1f, 0, 0.8f));
  sensor_msgs::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  od::ObjectDetectorSuhyeon core({});
  EXPECT_EQ(1u,std::get<0>(core.process(cloud, {}, {})).size());
}

TEST(ObjectDetectorSuhyeon, KeepsThinReturnsAboveSupportedGroundAndRejectsLowFragments) {
  od::Cloud points;
  for(int x=0;x<40;++x) for(int y=-8;y<=8;++y)
    points.push_back(pcl::PointXYZ(4+x*.5f,y*.5f,-.4f));
  for(int i=0;i<12;++i) {
    points.push_back(pcl::PointXYZ(12+i*.08f,0,.8f));
    points.push_back(pcl::PointXYZ(18+i*.08f,0,-.25f));
  }
  sensor_msgs::PointCloud2 cloud;pcl::toROSMsg(points,cloud);
  od::ObjectDetectorSuhyeon core({});
  const auto clusters=std::get<0>(core.process(cloud,{},{}));
  ASSERT_EQ(1u,clusters.size());
  for(const auto& point:clusters.front()) EXPECT_GT(point.z,.7);
}
