#include <path_planner/validators/suhyeon_inputs.hpp>
#include <gtest/gtest.h>
#include <limits>

TEST(SuhyeonInputs, SignedStandstillVelocityDoesNotInvalidatePlannerInput) {
  path_planner::SuhyeonInputs validator;
  node_pipeline::HealthLimits limits;
  interfaces::CompetitionVehicleStatus status;
  for(float speed:{-0.01f,-0.000001f,0.0f,0.000001f,0.01f}) {
    status.velocity_x_mps=speed;
    std::vector<node_pipeline::Kind> issues;
    validator(status,limits,issues);
    EXPECT_TRUE(issues.empty()) << speed;
  }
}

TEST(SuhyeonInputs, NonfiniteVehicleMotionRemainsRejected) {
  path_planner::SuhyeonInputs validator;
  node_pipeline::HealthLimits limits;
  interfaces::CompetitionVehicleStatus status;
  status.velocity_x_mps=std::numeric_limits<float>::quiet_NaN();
  std::vector<node_pipeline::Kind> issues;
  validator(status,limits,issues);
  ASSERT_FALSE(issues.empty());
  EXPECT_EQ(issues.front(),node_pipeline::Kind::NaN);
}
