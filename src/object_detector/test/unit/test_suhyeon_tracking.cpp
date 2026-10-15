#include <object_detector/cores/suhyeon_tracking.hpp>
#include <object_detector/parameters/suhyeon_tracking.hpp>
#include <gtest/gtest.h>
#include <cmath>

namespace od = object_detector;
namespace {
interfaces::Objects observation(double x, double y = 0) {
  interfaces::Objects result;
  interfaces::Object object;
  object.position.x = x;
  object.position.y = y;
  object.position.z = 1;
  object.bbox_pose.position = object.position;
  object.bbox_pose.orientation.w = 1;
  object.bbox_size.x = 2;
  object.bbox_size.y = 1;
  object.bbox_size.z = 1;
  object.label = "unknown";
  result.objects.push_back(object);
  return result;
}
ros::Time at(double seconds) { ros::Time value; value.fromSec(100 + seconds); return value; }
}
TEST(SuhyeonTracking, BriefMissingDetectionKeepsIdWithoutPublishingGhost) {
  od::SuhyeonTracking core;
  const auto first = core.process(observation(10), at(0));
  EXPECT_FALSE(first.objects.front().velocity_available);
  EXPECT_TRUE(core.process({}, at(0.1)).objects.empty());
  const auto again = core.process(observation(10), at(0.4));
  EXPECT_EQ(first.objects.front().id, again.objects.front().id);
  EXPECT_FALSE(again.objects.front().velocity_available);
  core.process({}, at(1.3));
  EXPECT_NE(first.objects.front().id, core.process(observation(10), at(1.4)).objects.front().id);
}
TEST(SuhyeonTracking, RobustSlopeRejectsSingleCenterJump) {
  od::SuhyeonTracking core;
  interfaces::Objects result;
  for (int i = 0; i < 20; ++i)
    result = core.process(observation(10 + (i == 10 ? 1.0 : 0)), at(0.1 * i));
  EXPECT_EQ(1u, result.objects.front().id);
  EXPECT_TRUE(result.objects.front().velocity_available);
  EXPECT_NEAR(0, result.objects.front().velocity.x, 1e-9);
  EXPECT_EQ(result.objects.front().position, result.objects.front().bbox_pose.position);
}
TEST(SuhyeonTracking, EstimatesAbsoluteThreeAxisVelocity) {
  od::SuhyeonTracking core;
  interfaces::Objects result;
  for (int i = 0; i < 15; ++i) {
    auto input = observation(10 + 0.2 * i, -0.1 * i);
    input.objects.front().position.z = 1 + 0.05 * i;
    input.objects.front().bbox_pose.position = input.objects.front().position;
    result = core.process(input, at(0.1 * i));
  }
  EXPECT_TRUE(result.objects.front().velocity_available);
  EXPECT_TRUE(result.objects.front().acceleration_available);
  EXPECT_NEAR(2, result.objects.front().velocity.x, 1e-6);
  EXPECT_NEAR(-1, result.objects.front().velocity.y, 1e-6);
  EXPECT_NEAR(0.5, result.objects.front().velocity.z, 1e-6);
  EXPECT_NEAR(0, result.objects.front().acceleration.x, 1e-6);
  EXPECT_TRUE(result.header.stamp.isZero());
}
TEST(SuhyeonTracking, OneToOneAssociationSurvivesInputOrderChange) {
  od::SuhyeonTracking core;
  auto first = observation(10);
  first.objects.push_back(observation(15).objects.front());
  const auto ids = core.process(first, at(0));
  std::swap(first.objects[0], first.objects[1]);
  const auto again = core.process(first, at(0.1));
  EXPECT_EQ(ids.objects[0].id, again.objects[1].id);
  EXPECT_EQ(ids.objects[1].id, again.objects[0].id);
}
TEST(SuhyeonTracking, LoadsDedicatedParameters) {
  const auto p = od::loadSuhyeonTrackingParameters(node_pipeline::ParamReader::fromFile(
      std::string(NP_PACKAGE_DIR) + "/config/object_detector/parameters/suhyeon_tracking.yaml", NP_PACKAGE_DIR));
  EXPECT_DOUBLE_EQ(0.8, p.max_age_sec);
  EXPECT_DOUBLE_EQ(1.0, p.minimum_velocity_span_sec);
}

TEST(SuhyeonTracking, DoesNotReportInitialPartialBoxDriftAsReliableMotion) {
  od::SuhyeonTracking core;
  interfaces::Objects result;
  for (int i = 0; i <= 10; ++i) {
    result = core.process(observation(10 + (i < 2 ? 0.5 * (2 - i) : 0)), at(i * 0.1));
    if (i < 10) EXPECT_FALSE(result.objects.front().velocity_available);
  }
  EXPECT_TRUE(result.objects.front().velocity_available);
  EXPECT_NEAR(0, result.objects.front().velocity.x, 1e-9);
}
