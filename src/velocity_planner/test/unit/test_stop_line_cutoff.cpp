#include <velocity_planner/cores/stop_line_cutoff_straight.hpp>
#include <velocity_planner/cores/stop_line_cutoff_left.hpp>
#include <velocity_planner/validators/stop_line_inputs.hpp>
#include <velocity_planner/parameters/stop_line_state.hpp>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace {
interfaces::Path makePath(double length_m = 40.0) {
  interfaces::Path path;
  path.header.frame_id = "map";
  path.header.stamp.fromSec(10);
  for (double s = 0; s <= length_m; s += 5) {
    interfaces::PathPoint point;
    point.pose.header = path.header;
    point.pose.pose.position.x = s;
    point.pose.pose.orientation.w = 1;
    point.velocity = 10;
    point.acceleration = 0;
    path.points.push_back(point);
  }
  return path;
}

velocity_planner::StopLineStateParameters makeParameters() {
  velocity_planner::StopLineStateParameters parameters;
  parameters.x_m = 5;
  parameters.y_m = 10;
  parameters.z_mps2 = 3;
  parameters.n_frames = 3;
  parameters.stop_lines = {{2, {{{35, -1}}, {{35, 1}}}},
                           {1, {{{25, -1}}, {{25, 0}}, {{25, 1}}}}};
  return parameters;
}

interfaces::TrafficLight makeLight(std::uint8_t signal, double stamp_sec) {
  interfaces::TrafficLight light;
  light.header.frame_id = "camera_7_optical_frame";
  light.header.stamp.fromSec(stamp_sec);
  light.state = signal;
  return light;
}

interfaces::CompetitionVehicleStatus makeStatus(double speed_mps = 5) {
  interfaces::CompetitionVehicleStatus competition;
  competition.signed_velocity_mps = speed_mps;
  return competition;
}
}  // namespace

TEST(StopLineCutoff, FirstContactAndDistanceProfilePreserveGeometryAndTf) {
  auto path = makePath();
  path.points[2].velocity = 12;
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight core(state);
  tf2_msgs::TFMessage tf;
  tf.transforms.resize(1);
  tf.transforms[0].transform.translation.x = 123;
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), tf);
  ASSERT_EQ(path.points.size(), output.first.points.size());
  EXPECT_EQ(1, state.stop_line_id);
  EXPECT_DOUBLE_EQ(10, output.first.points[0].velocity);
  EXPECT_NEAR(std::sqrt(69.0)-3, output.first.points[2].velocity, 1e-12);
  EXPECT_NEAR(std::sqrt(39.0)-3, output.first.points[3].velocity, 1e-12);
  EXPECT_NEAR(-3*(std::sqrt(39.0)-3)/std::sqrt(39.0), output.first.points[3].acceleration, 1e-12);
  for (std::size_t i = 4; i < path.points.size(); ++i)
    EXPECT_DOUBLE_EQ(0, output.first.points[i].velocity);
  for (std::size_t i = 0; i < path.points.size(); ++i) {
    EXPECT_EQ(path.points[i].pose, output.first.points[i].pose);
    EXPECT_DOUBLE_EQ(10, path.points[0].velocity);
  }
  EXPECT_EQ(path.header, output.first.header);
  EXPECT_EQ(tf, output.second);
}

TEST(StopLineCutoff, ApproachInsideProfileRangeKeepsMovingUntilTheStopTarget) {
  auto parameters = makeParameters();
  parameters.y_m = 21;
  velocity_planner::StopLineState state(parameters);
  velocity_planner::StopLineCutoffStraight core(state);
  const auto output = core.process(makePath(), makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  EXPECT_GT(output.first.points.front().velocity, 0);
  EXPECT_NEAR(std::sqrt(129.0)-3, output.first.points.front().velocity, 1e-12);
  for (std::size_t i=4;i<output.first.points.size();++i) {
    EXPECT_DOUBLE_EQ(0, output.first.points[i].velocity);
    EXPECT_DOUBLE_EQ(0, output.first.points[i].acceleration);
  }
}

TEST(StopLineCutoff, YellowStopsOnlyWhenBrakingBeforeOffsetIsPossible) {
  for (const double speed : {5.0, 12.0}) {
    velocity_planner::StopLineState state(makeParameters());
    velocity_planner::StopLineCutoffStraight core(state);
    const auto output = core.process(makePath(), makeLight(interfaces::TrafficLight::YELLOW, 1), makeStatus(speed), {});
    EXPECT_EQ(speed == 5, state.stopping);
    EXPECT_DOUBLE_EQ(speed == 5 ? 0 : 10, output.first.points.back().velocity);
  }
}

TEST(StopLineCutoff, UnknownAndOffKeepStopAndResetGreenConfirmation) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight core(state);
  const auto path = makePath();
  core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  core.process(path, makeLight(interfaces::TrafficLight::GREEN, 2), makeStatus(), {});
  core.process(path, makeLight(interfaces::TrafficLight::GREEN, 3), makeStatus(), {});
  EXPECT_EQ(2, state.green_frames);
  for (const auto signal : {interfaces::TrafficLight::UNKNOWN, interfaces::TrafficLight::OFF}) {
    const auto output = core.process(path, makeLight(signal, 4 + signal), makeStatus(), {});
    EXPECT_TRUE(state.stopping);
    EXPECT_EQ(0, state.green_frames);
    EXPECT_DOUBLE_EQ(0, output.first.points.back().velocity);
  }
  for (int i = 0; i < 3; ++i) {
    const auto output = core.process(path, makeLight(interfaces::TrafficLight::GREEN, 6 + i), makeStatus(), {});
    EXPECT_EQ(i < 2, state.stopping);
    EXPECT_DOUBLE_EQ(i < 2 ? 0 : 10, output.first.points.back().velocity);
  }
}

TEST(StopLineCutoff, DuplicateAndOlderImageStampsDoNotReleaseStop) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight core(state);
  const auto path = makePath();
  core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  for (int i = 0; i < 10; ++i)
    core.process(path, makeLight(interfaces::TrafficLight::GREEN, 2), makeStatus(), {});
  core.process(path, makeLight(interfaces::TrafficLight::GREEN, 1.5), makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  EXPECT_EQ(1, state.green_frames);
}

TEST(StopLineCutoff, DirectionalMappingsAreExplicitForAllSignalEnums) {
  const bool straight_stops[] = {false, false, true, true, false, true, true, false, true,
                                false, true, false, false, true, false, false, false};
  const bool left_stops[] = {false, false, true, true, true, false, true, true, false,
                            true, false, false, true, false, false, false, false};
  for (std::uint8_t signal = 0; signal <= 16; ++signal) {
    velocity_planner::StopLineState straight_state(makeParameters()), left_state(makeParameters());
    velocity_planner::StopLineCutoffStraight straight(straight_state);
    velocity_planner::StopLineCutoffLeft left(left_state);
    const auto path = makePath();
    straight.process(path, makeLight(signal, 1), makeStatus(), {});
    left.process(path, makeLight(signal, 1), makeStatus(), {});
    EXPECT_EQ(straight_stops[signal], straight_state.stopping) << static_cast<int>(signal);
    EXPECT_EQ(left_stops[signal], left_state.stopping) << static_cast<int>(signal);
  }
}

TEST(StopLineCutoff, SharedStopSurvivesChangingDirectionalCore) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight straight(state);
  velocity_planner::StopLineCutoffLeft left(state);
  const auto path = makePath();
  straight.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  left.process(path, makeLight(interfaces::TrafficLight::UNKNOWN, 2), makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  for (int i = 0; i < 3; ++i)
    left.process(path, makeLight(interfaces::TrafficLight::RED_LEFT, 3 + i), makeStatus(), {});
  EXPECT_FALSE(state.stopping);
}

TEST(StopLineCutoff, CollinearContactAndLostStopLineDoNotReleaseStop) {
  auto parameters = makeParameters();
  parameters.stop_lines = {{1, {{{15, 0}}, {{20, 0}}}}};
  velocity_planner::StopLineState state(parameters);
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  for (auto& point : path.points) point.pose.pose.position.y = 2;
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::OFF, 2), makeStatus(), {});
  for (const auto& point : output.first.points) EXPECT_DOUBLE_EQ(0, point.velocity);
  EXPECT_TRUE(state.stopping);
  EXPECT_EQ(1, state.stop_line_id);
}

TEST(StopLineCutoff, LostStopLineKeepsLeftStopAndPreservesTf) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffLeft core(state);
  auto path = makePath();
  tf2_msgs::TFMessage tf;
  tf.transforms.resize(1);
  tf.transforms[0].transform.translation.x = 123;
  core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), tf);
  for (auto& point : path.points) point.pose.pose.position.y = 2;
  path.points[2].velocity = 12;
  path.points[2].acceleration = 1.25;
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::OFF, 2), makeStatus(), tf);
  ASSERT_EQ(path.points.size(), output.first.points.size());
  for (std::size_t i=0;i<path.points.size();++i) {
    EXPECT_EQ(path.points[i].pose,output.first.points[i].pose);
    EXPECT_DOUBLE_EQ(output.first.points[i].velocity,0);
  }
  EXPECT_EQ(tf, output.second);
  EXPECT_TRUE(state.stopping);
  EXPECT_EQ(1, state.stop_line_id);
}

TEST(StopLineCutoff, DirectionChangeDoesNotMixGreenConfirmationFrames) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight straight(state);
  velocity_planner::StopLineCutoffLeft left(state);
  const auto path = makePath();
  straight.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  straight.process(path, makeLight(interfaces::TrafficLight::GREEN, 2), makeStatus(), {});
  straight.process(path, makeLight(interfaces::TrafficLight::GREEN, 3), makeStatus(), {});
  left.process(path, makeLight(interfaces::TrafficLight::LEFT, 4), makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  EXPECT_EQ(1, state.green_frames);
  left.process(path, makeLight(interfaces::TrafficLight::LEFT, 5), makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  left.process(path, makeLight(interfaces::TrafficLight::LEFT, 6), makeStatus(), {});
  EXPECT_FALSE(state.stopping);
}

TEST(StopLineCutoff, MissingGeometricContactLeavesUnlatchedPathUnchanged) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  for (auto& point : path.points) point.pose.pose.position.y = 2;
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  EXPECT_EQ(path, output.first);
  EXPECT_FALSE(state.stopping);
}

TEST(StopLineCutoff, DistanceLimitDoesNotDependOnAnInterpolatedApproachSpeed) {
  auto parameters = makeParameters();
  parameters.y_m = 12;
  velocity_planner::StopLineState state(parameters);
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  path.points[2].velocity = 20;
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  EXPECT_DOUBLE_EQ(10, output.first.points[1].velocity);
  EXPECT_NEAR(std::sqrt(69.0)-3, output.first.points[2].velocity, 1e-12);
  EXPECT_NEAR(std::sqrt(39.0)-3, output.first.points[3].velocity, 1e-12);
}

TEST(StopLineCutoff, UsesPathArcLengthOnACurve) {
  auto parameters = makeParameters();
  parameters.y_m = 25;
  parameters.stop_lines = {{1, {{{25, 9}}, {{25, 11}}}}};
  velocity_planner::StopLineState state(parameters);
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath(20);
  const std::array<std::array<double, 2>, 5> positions{{
      {{0, 0}}, {{0, 10}}, {{10, 10}}, {{20, 10}}, {{30, 10}}}};
  for (std::size_t i = 0; i < path.points.size(); ++i) {
    path.points[i].pose.pose.position.x = positions[i][0];
    path.points[i].pose.pose.position.y = positions[i][1];
  }
  const auto output = core.process(path, makeLight(interfaces::TrafficLight::RED, 1), makeStatus(), {});
  EXPECT_DOUBLE_EQ(10, output.first.points[0].velocity);
  EXPECT_NEAR(std::sqrt(129.0)-3, output.first.points[1].velocity, 1e-12);
  EXPECT_NEAR(std::sqrt(69.0)-3, output.first.points[2].velocity, 1e-12);
  EXPECT_DOUBLE_EQ(0, output.first.points[3].velocity);
}

TEST(StopLineCutoff, ReleasesAtDefaultTimeoutWithoutRelatchingTheSameRedStopLine) {
  for (const bool left_turn : {false, true}) {
    velocity_planner::StopLineState state(makeParameters());
    velocity_planner::StopLineCutoffStraight straight(state);
    velocity_planner::StopLineCutoffLeft left(state);
    auto path = makePath();
    const auto red = makeLight(interfaces::TrafficLight::RED, 1);
    const auto process = [&]() {
      return left_turn ? left.process(path, red, makeStatus(), {})
                       : straight.process(path, red, makeStatus(), {});
    };
    process();
    path.header.stamp.fromSec(109.999);
    process();
    EXPECT_TRUE(state.stopping);
    path.header.stamp.fromSec(110);
    EXPECT_EQ(path, process().first);
    EXPECT_FALSE(state.stopping);
    path.header.stamp.fromSec(111);
    EXPECT_EQ(path, process().first);
    EXPECT_FALSE(state.stopping);
  }
}

TEST(StopLineCutoff, CustomTimeoutDoesNotExpireOnARewoundPathStamp) {
  auto parameters = makeParameters();
  parameters.stop_timeout_sec = 3;
  velocity_planner::StopLineState state(parameters);
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  const auto red = makeLight(interfaces::TrafficLight::RED, 1);
  core.process(path, red, makeStatus(), {});
  EXPECT_DOUBLE_EQ(10, state.stopping_started_sec);
  for (const double stamp_sec : {1.0, 12.999}) {
    path.header.stamp.fromSec(stamp_sec);
    core.process(path, red, makeStatus(), {});
    EXPECT_TRUE(state.stopping);
  }
  path.header.stamp.fromSec(13);
  EXPECT_EQ(path, core.process(path, red, makeStatus(), {}).first);
  EXPECT_FALSE(state.stopping);
  EXPECT_EQ(1, state.released_stop_line_id);
}

TEST(StopLineCutoff, ContactDisappearanceAllowsTheSameStopLineToStopAgain) {
  velocity_planner::StopLineState state(makeParameters());
  velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  const auto red = makeLight(interfaces::TrafficLight::RED, 1);
  core.process(path, red, makeStatus(), {});
  path.header.stamp.fromSec(110);
  core.process(path, red, makeStatus(), {});
  ASSERT_FALSE(state.stopping);
  auto no_contact = makePath(20);
  no_contact.header.stamp.fromSec(111);
  core.process(no_contact, red, makeStatus(), {});
  EXPECT_EQ(0, state.released_stop_line_id);
  path.header.stamp.fromSec(112);
  core.process(path, red, makeStatus(), {});
  EXPECT_TRUE(state.stopping);
  EXPECT_DOUBLE_EQ(112, state.stopping_started_sec);
}

TEST(StopLineInputs, DeclaresPathContentPrerequisites) {
  velocity_planner::StopLineInputs validator;
  node_pipeline::HealthLimits limits;
  limits.frame = "map";
  std::vector<node_pipeline::Kind> issues;
  const auto path = makePath();
  validator(path, limits, issues);
  EXPECT_TRUE(issues.empty());
  auto invalid = path;
  invalid.points.resize(1);
  validator(invalid, limits, issues);
  EXPECT_EQ(node_pipeline::Kind::Missing, issues.front());
  invalid = path;
  invalid.points.front().velocity = std::numeric_limits<double>::quiet_NaN();
  issues.clear();
  validator(invalid, limits, issues);
  EXPECT_EQ(node_pipeline::Kind::NaN, issues.front());
  invalid = path;
  invalid.points.front().pose.header.frame_id = "base_link";
  issues.clear();
  validator(invalid, limits, issues);
  EXPECT_EQ(node_pipeline::Kind::FrameMismatch, issues.front());
}

TEST(StopLineCutoff, AdjacentAvoidanceLaneStillDetectsTheApproachStopLine) {
  for (const bool turn_left : {false,true}) {
    auto p=makeParameters();p.stop_line_extension_m=4;p.y_m=100;
    velocity_planner::StopLineState state(p);
    velocity_planner::StopLineCutoffStraight straight(state);velocity_planner::StopLineCutoffLeft left(state);
    auto path=makePath();for(auto& point:path.points)point.pose.pose.position.y=3.5;
    const auto output=turn_left?left.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{}):
        straight.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{});
    EXPECT_TRUE(state.stopping);
    EXPECT_GT(output.first.points.front().velocity,0);
    EXPECT_DOUBLE_EQ(output.first.points.back().velocity,0);
    EXPECT_EQ(path.points.front().pose,output.first.points.front().pose);
  }
}
TEST(StopLineCutoff, SignalProfileNeverRaisesAnExistingObstacleSpeedOrZero) {
  for(const bool turn_left:{false,true}) {
    velocity_planner::StopLineState state(makeParameters());
    velocity_planner::StopLineCutoffStraight straight(state);velocity_planner::StopLineCutoffLeft left(state);
    auto path=makePath();path.points[3].velocity=0;path.points[3].acceleration=-.2;
    const auto output=turn_left?left.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{}):
        straight.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{});
    for(std::size_t i=0;i<path.points.size();++i) EXPECT_LE(output.first.points[i].velocity,path.points[i].velocity);
    EXPECT_DOUBLE_EQ(output.first.points[3].velocity,0);
    EXPECT_DOUBLE_EQ(output.first.points[3].acceleration,-.2);
  }
}
TEST(StopLineCutoff, ExtensionDoesNotCaptureAnUnrelatedDistantLane) {
  auto p=makeParameters();p.stop_line_extension_m=4;
  velocity_planner::StopLineState state(p);velocity_planner::StopLineCutoffStraight core(state);
  auto path=makePath();for(auto& point:path.points)point.pose.pose.position.y=7;
  EXPECT_EQ(path,core.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{}).first);
  EXPECT_FALSE(state.stopping);
}

TEST(StopLineCutoff, IntersectionApproachReachesFortyBeforeLineForBothDirections) {
  for (const bool turn_left : {false, true}) {
    auto p = makeParameters();
    p.intersection_speed_mps = 40.0 / 3.6;
    p.stop_lines = {{1, {{{55, -2}}, {{55, 2}}}}};
    velocity_planner::StopLineState state(p);
    velocity_planner::StopLineCutoffStraight straight(state);
    velocity_planner::StopLineCutoffLeft left(state);
    double previous = 60.0 / 3.6;
    for (const double origin : {0., 10., 20., 30., 40., 56., 94., 96.}) {
      auto path = makePath(55);
      for (auto& point : path.points) {
        point.pose.pose.position.x += origin;
        point.velocity = 60.0 / 3.6;
      }
      const auto light = makeLight(turn_left ? interfaces::TrafficLight::LEFT : interfaces::TrafficLight::GREEN, origin + 1);
      const auto result = turn_left ? left.process(path, light, makeStatus(), {}) : straight.process(path, light, makeStatus(), {});
      const double target = result.first.points.front().velocity;
      EXPECT_FALSE(state.stopping);
      EXPECT_EQ(path.header, result.first.header);
      EXPECT_EQ(path.points.front().pose, result.first.points.front().pose);
      if (origin <= 40) EXPECT_LE(target, previous);
      if (origin >= 30 && origin <= 94) EXPECT_NEAR(target, 40.0 / 3.6, 1e-9);
      if (origin == 20) EXPECT_NEAR(target * target, std::pow(40.0 / 3.6, 2) + 2 * 2.5 * 10, 1e-9);
      if (origin == 96) EXPECT_DOUBLE_EQ(target, 60.0 / 3.6);
      previous = target;
    }
  }
}

TEST(StopLineCutoff, IntersectionLimitPreservesLowerObstacleSpeedAndRedStop) {
  for (const bool turn_left : {false, true}) {
    auto p = makeParameters(); p.intersection_speed_mps = 40.0 / 3.6;
    velocity_planner::StopLineState state(p);
    velocity_planner::StopLineCutoffStraight straight(state); velocity_planner::StopLineCutoffLeft left(state);
    auto path = makePath();
    for (auto& point : path.points) point.velocity = 60.0 / 3.6;
    path.points[0].velocity = 0; path.points[0].acceleration = -.2;
    path.points[1].velocity = 6;
    auto go = makeLight(turn_left ? interfaces::TrafficLight::LEFT : interfaces::TrafficLight::GREEN, 1);
    auto result = turn_left ? left.process(path, go, makeStatus(), {}) : straight.process(path, go, makeStatus(), {});
    EXPECT_DOUBLE_EQ(0, result.first.points[0].velocity);
    EXPECT_DOUBLE_EQ(-.2, result.first.points[0].acceleration);
    EXPECT_DOUBLE_EQ(6, result.first.points[1].velocity);
    auto red = makeLight(interfaces::TrafficLight::RED, 2);
    result = turn_left ? left.process(path, red, makeStatus(), {}) : straight.process(path, red, makeStatus(), {});
    EXPECT_TRUE(state.stopping);
    EXPECT_DOUBLE_EQ(0, result.first.points.back().velocity);
    EXPECT_DOUBLE_EQ(0, result.first.points[0].velocity);
  }
}

TEST(StopLineCutoff, UnknownSignalAlsoSlowsOnlyForAContactingStopLine) {
  auto p = makeParameters(); p.intersection_speed_mps = 40.0 / 3.6;
  velocity_planner::StopLineState state(p); velocity_planner::StopLineCutoffStraight core(state);
  auto path = makePath();
  for (auto& point : path.points) {point.velocity = 60.0 / 3.6; point.pose.pose.position.y = 10;}
  EXPECT_EQ(path, core.process(path, makeLight(interfaces::TrafficLight::UNKNOWN, 1), makeStatus(), {}).first);
  for (auto& point : path.points) point.pose.pose.position.y = 0;
  EXPECT_NEAR(40.0 / 3.6, core.process(path, makeLight(interfaces::TrafficLight::UNKNOWN, 2), makeStatus(), {}).first.points.front().velocity, 1e-9);
  EXPECT_FALSE(state.stopping);
}

TEST(StopLineCutoff, EarlyRedMaintainsPositiveApproachSpeedAndHoldsAtTheTarget) {
 for(bool turn_left : {false,true}) {
  auto p=makeParameters();p.y_m=100;p.stop_lines={{1, {{{55,-2}},{{55,2}}}}};
  velocity_planner::StopLineState state(p);
  velocity_planner::StopLineCutoffStraight straight(state);velocity_planner::StopLineCutoffLeft left(state);
  double previous=60.0/3.6;
  for(double x : {0.,20.,40.,49.7,49.9}) {
   auto path=makePath(55);for(auto& point:path.points){point.pose.pose.position.x+=x;point.velocity=60.0/3.6;}
   const auto red=makeLight(interfaces::TrafficLight::RED,1+x);
   const auto output=turn_left?left.process(path,red,makeStatus(),{}).first:straight.process(path,red,makeStatus(),{}).first;
   EXPECT_TRUE(state.stopping);EXPECT_LE(output.points.front().velocity,previous);
   if(x<49.8)EXPECT_GT(output.points.front().velocity,0);else EXPECT_DOUBLE_EQ(output.points.front().velocity,0);
   EXPECT_DOUBLE_EQ(output.points.back().velocity,0);
   EXPECT_EQ(output.points.front().pose,path.points.front().pose);
   previous=output.points.front().velocity;
  }
 }
}

TEST(StopLineCutoff, EarlyRedVehicleResponseReachesTheStopLineOffsetBeforeRest) {
 for(bool turn_left : {false,true}) {
  auto p=makeParameters();p.y_m=100;p.intersection_speed_mps=40.0/3.6;
  p.stop_lines={{1, {{{55,-2}},{{55,2}}}}};
  velocity_planner::StopLineState state(p);
  velocity_planner::StopLineCutoffStraight straight(state);velocity_planner::StopLineCutoffLeft left(state);
  double x=0,speed=60.0/3.6;bool stopped=false;
  for(unsigned tick=0;tick<1200;++tick) {
   auto path=makePath(55);path.header.stamp.fromSec(1+tick*.05);
   for(auto& point:path.points){point.pose.pose.position.x+=x;point.velocity=60.0/3.6;}
   auto red=makeLight(interfaces::TrafficLight::RED,1+tick*.05);
   const auto output=turn_left?left.process(path,red,makeStatus(speed),{}).first:straight.process(path,red,makeStatus(speed),{}).first;
   const double target=output.points.front().velocity;
   // Bounded vehicle response with a 0.5-second speed response time; no instantaneous tracking.
   const double next=std::max(0.,speed+.05*std::max(-3.,std::min(2.,(target-speed)/.5)));
   x+=.05*(speed+next)/2;speed=next;
   if(target==0 && speed<.03){stopped=true;break;}
  }
  EXPECT_TRUE(stopped);EXPECT_GT(x,49);EXPECT_LT(x,50.3);
  EXPECT_GT(55-x-3.845008,.8); // Front bumper remains ahead of the rear-axle reference and behind the line.
 }
}

TEST(StopLineCutoff, OpposingMoraiExtensionCannotLatchBeforeTheApproachStopLine) {
 for(bool turn_left : {false,true}) {
  auto p=makeParameters();p.y_m=100;p.stop_line_extension_m=4;
  p.stop_lines={{1, {{{10,-1}},{{10,1}}},true}, {2, {{{30,5}},{{30,-5}}},true}};
  velocity_planner::StopLineState state(p);
  velocity_planner::StopLineCutoffStraight straight(state);velocity_planner::StopLineCutoffLeft left(state);
  auto path=makePath(55);for(auto& point:path.points)point.pose.pose.position.y=3.5;
  auto red=makeLight(interfaces::TrafficLight::RED,1);
  const auto result=turn_left?left.process(path,red,makeStatus(),{}).first:straight.process(path,red,makeStatus(),{}).first;
  EXPECT_EQ(2,state.stop_line_id);EXPECT_GT(result.points.front().velocity,0);
  EXPECT_EQ(path.points.front().pose,result.points.front().pose);
  // Move beyond only the opposing line; the intended line remains latched and approachable.
  for(auto& point:path.points)point.pose.pose.position.x+=15;
  const auto next=turn_left?left.process(path,red,makeStatus(),{}).first:straight.process(path,red,makeStatus(),{}).first;
  EXPECT_EQ(2,state.stop_line_id);EXPECT_GT(next.points.front().velocity,0);EXPECT_DOUBLE_EQ(next.points.back().velocity,0);
 }
}

TEST(StopLineCutoff, SameDirectionMoraiExtensionStillStopsAnAdjacentAvoidancePath) {
 auto p=makeParameters();p.y_m=100;p.stop_line_extension_m=4;
 p.stop_lines={{1, {{{25,1}},{{25,-1}}},true}};
 velocity_planner::StopLineState state(p);velocity_planner::StopLineCutoffStraight core(state);
 auto path=makePath();for(auto& point:path.points)point.pose.pose.position.y=3.5;
 const auto result=core.process(path,makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{}).first;
 EXPECT_EQ(1,state.stop_line_id);EXPECT_GT(result.points.front().velocity,0);EXPECT_DOUBLE_EQ(result.points.back().velocity,0);
}

TEST(StopLineCutoff, PhysicalMoraiStopLineIsKeptRegardlessOfItsNodeOrder) {
 auto p=makeParameters();p.y_m=100;p.stop_line_extension_m=4;
 p.stop_lines={{1, {{{25,-1}},{{25,1}}},true}};
 velocity_planner::StopLineState state(p);velocity_planner::StopLineCutoffStraight core(state);
 const auto result=core.process(makePath(),makeLight(interfaces::TrafficLight::RED,1),makeStatus(),{}).first;
 EXPECT_EQ(1,state.stop_line_id);EXPECT_GT(result.points.front().velocity,0);EXPECT_DOUBLE_EQ(result.points.back().velocity,0);
}

TEST(StopLineCutoff, RecordedFirstIntersectionApproachKeepsTheForwardStopLine) {
 const std::string root=NP_PACKAGE_DIR;
 auto p=velocity_planner::loadStopLineStateParameters(node_pipeline::ParamReader::fromFile(
     root+"/config/velocity_planner/parameters/stop_line_state.yaml",root));
 velocity_planner::StopLineState state(p);velocity_planner::StopLineCutoffStraight core(state);
 // Position and initial path tangent from the recorded stationary first-signal scene.
 const double x=-99.67079804911948,y=-266.0334835147222;
 const double dx=-98.63366436370984-x,dy=-264.1513579328873-y,n=std::hypot(dx,dy);
 auto reference=[&](double start) {
  interfaces::Path path;path.header.stamp.fromSec(10);path.header.frame_id="map";
  for(double s=start;s<=55;s+=.5) {
   interfaces::PathPoint point;point.pose.header=path.header;point.pose.pose.orientation.w=1;
   point.pose.pose.position.x=x+s*dx/n;point.pose.pose.position.y=y+s*dy/n;
   point.velocity=40.0/3.6;path.points.push_back(point);
  }
  return path;
 };
 const auto red=makeLight(interfaces::TrafficLight::RED,1);
 core.process(reference(-25),red,makeStatus(),{});
 EXPECT_EQ(7294,state.stop_line_id);
 const auto result=core.process(reference(0),red,makeStatus(),{}).first;
 EXPECT_EQ(7294,state.stop_line_id);EXPECT_GT(result.points.front().velocity,2);
 EXPECT_LT(result.points.front().velocity,6);EXPECT_DOUBLE_EQ(result.points.back().velocity,0);
}
