#include <lidar_leveler/cores/suhyeon_motion_leveler.hpp>
#include <lidar_leveler/cores/roll_pitch_leveler.hpp>
#include <lidar_leveler/validators/suhyeon_motion_inputs.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace {
ros::Time stamp(double t) {ros::Time result;result.fromSec(t);return result;}
interfaces::CompetitionVehicleStatus state(double t,double roll,double pitch,double yaw,double speed=0) {
  interfaces::CompetitionVehicleStatus result;result.header.stamp=stamp(t);
  result.roll_rad=roll;result.pitch_rad=pitch;result.yaw_rad=yaw;result.velocity_x_mps=speed;return result;
}
tf2_msgs::TFMessage mounts() {
  tf2_msgs::TFMessage result;result.transforms.resize(1);auto& m=result.transforms.front();
  m.header.frame_id="base_link";m.child_frame_id="velodyne";m.transform.translation.x=1.5;
  m.transform.translation.z=1.403;m.transform.rotation.w=1;return result;
}
sensor_msgs::PointCloud2 cloud(double t,const std::vector<tf2::Vector3>& points,const std::vector<float>& times) {
  sensor_msgs::PointCloud2 result;result.header.frame_id="velodyne";result.header.stamp=stamp(t);result.height=1;
  sensor_msgs::PointCloud2Modifier modify(result);modify.setPointCloud2Fields(5,
      "x",1,sensor_msgs::PointField::FLOAT32,"y",1,sensor_msgs::PointField::FLOAT32,
      "z",1,sensor_msgs::PointField::FLOAT32,"time",1,sensor_msgs::PointField::FLOAT32,
      "intensity",1,sensor_msgs::PointField::FLOAT32);modify.resize(points.size());
  for(std::size_t i=0;i<points.size();++i) {
    float p[]={static_cast<float>(points[i].x()),static_cast<float>(points[i].y()),static_cast<float>(points[i].z()),times[i],42};
    std::memcpy(result.data.data()+i*result.point_step,p,sizeof(p));
  }
  return result;
}
tf2::Quaternion orientation(const interfaces::CompetitionVehicleStatus& s) {
  tf2::Quaternion q;q.setRPY(s.roll_rad,s.pitch_rad,s.yaw_rad);q.normalize();return q;
}
std::array<float,3> xyz(const sensor_msgs::PointCloud2& c,std::size_t i) {
  std::array<float,3> value;std::memcpy(value.data(),c.data.data()+i*c.point_step,3*sizeof(float));return value;
}
}
TEST(SuhyeonMotionLeveler, WarmsUpToTheExistingRigidLevelingContract) {
  const auto s=state(100,.12,-.08,.7);const auto m=mounts();const auto input=cloud(100,{{10,2,-1},{-3,1,2}},{0,0});
  lidar_leveler::SuhyeonMotionLeveler motion;lidar_leveler::RollPitchLeveler rigid;
  const auto a=motion.process(input,s,m),b=rigid.process(input,s,m);
  ASSERT_EQ(a.data.size(),b.data.size());
  for(std::size_t i=0;i<2;++i) for(unsigned j=0;j<3;++j) EXPECT_NEAR(xyz(a,i)[j],xyz(b,i)[j],1e-5);
  EXPECT_EQ(a.header,input.header);
}
TEST(SuhyeonMotionLeveler, CorrectsRotationAndTranslationAtEachAcquisitionTime) {
  lidar_leveler::SuhyeonMotionLeveler core;const auto m=mounts();
  const auto a=state(100,.1,-.05,.4,10),b=state(100.1,.2,.05,.45,10);
  core.process(cloud(100,{{1,0,0}},{0}),a,m);
  const tf2::Vector3 displacement(.5*(10*std::cos(a.yaw_rad)+10*std::cos(b.yaw_rad))*.1,
                                 .5*(10*std::sin(a.yaw_rad)+10*std::sin(b.yaw_rad))*.1,0);
  const tf2::Vector3 world(20,5,-.37),mount(1.5,0,1.403);std::vector<tf2::Vector3> points;
  for(double ratio:{0.,.5,1.}) points.push_back(tf2::quatRotate(orientation(a).slerp(orientation(b),ratio).inverse(),world-displacement*ratio)-mount);
  const auto input=cloud(100.1,points,{-.1f,-.05f,0});const auto output=core.process(input,b,m);
  tf2::Quaternion yaw;yaw.setRPY(0,0,-b.yaw_rad);const auto expected=tf2::quatRotate(yaw,world-displacement);
  for(std::size_t i=0;i<3;++i) {
    const auto p=xyz(output,i);for(unsigned axis=0;axis<3;++axis) EXPECT_NEAR(p[axis],expected[axis],2e-5);
    EXPECT_EQ(0,std::memcmp(input.data.data()+i*input.point_step+12,output.data.data()+i*output.point_step+12,8));
  }
  const auto repeated=core.process(input,b,m);EXPECT_EQ(output.data,repeated.data);
}
TEST(SuhyeonMotionLeveler, RotationOnlyKeepsTheReferenceOrigin) {
  lidar_leveler::SuhyeonMotionLevelerParameters p;p.compensate_translation=false;
  lidar_leveler::SuhyeonMotionLeveler core(p);const auto m=mounts();
  const auto a=state(100,.1,0,0,10),b=state(100.1,.2,0,0,10);const tf2::Vector3 world(10,1,-.37),mount(1.5,0,1.403);
  core.process(cloud(100,{{1,0,0}},{0}),a,m);
  const auto input=cloud(100.1,{tf2::quatRotate(orientation(a).inverse(),world)-mount,
                               tf2::quatRotate(orientation(b).inverse(),world)-mount},{-.1f,0});
  const auto output=core.process(input,b,m);
  for(std::size_t i=0;i<2;++i) for(unsigned axis=0;axis<3;++axis) EXPECT_NEAR(xyz(output,i)[axis],world[axis],1e-5);
}
TEST(SuhyeonMotionLeveler, InterpolatesAcrossWrappedEulerAnglesWithoutLongRotation) {
  lidar_leveler::SuhyeonMotionLeveler core;const auto m=mounts();
  const double pi=std::acos(-1.);const auto a=state(100,359*pi/180,0,0),b=state(100.1,pi/180,0,0);
  core.process(cloud(100,{{1,0,0}},{0}),a,m);
  const tf2::Vector3 world(10,2,-.37),mount(1.5,0,1.403);
  const auto mid=orientation(a).slerp(orientation(b),.5);
  const auto output=core.process(cloud(100.1,{tf2::quatRotate(mid.inverse(),world)-mount},{-.05f}),b,m);
  for(unsigned axis=0;axis<3;++axis) EXPECT_NEAR(xyz(output,0)[axis],world[axis],1e-5);
}
TEST(SuhyeonMotionLeveler, RejectsMissingAndNonFinitePointTimeAtTheInputBoundary) {
  auto input=cloud(100,{{1,0,0}},{0});lidar_leveler::SuhyeonMotionInputs validator;
  std::vector<node_pipeline::Kind> issues;validator(input,{},issues);EXPECT_TRUE(issues.empty());
  input.fields.erase(input.fields.begin()+3);validator(input,{},issues);EXPECT_FALSE(issues.empty());
  input=cloud(100,{{1,0,0}},{std::numeric_limits<float>::quiet_NaN()});issues.clear();validator(input,{},issues);EXPECT_FALSE(issues.empty());
}
namespace {
sensor_msgs::PointCloud2 roadPatch(const interfaces::CompetitionVehicleStatus& a,
                                  const interfaces::CompetitionVehicleStatus& b,bool instantaneous) {
  std::vector<tf2::Vector3> points;std::vector<float> times;const tf2::Vector3 mount(1.5,0,1.403);
  for(int x=5;x<=20;++x) for(int y=-6;y<=6;++y) {
    const double ratio=((x+7*y+100)%7)/6.;
    const auto pose=instantaneous?orientation(b):orientation(a).slerp(orientation(b),ratio);
    points.push_back(tf2::quatRotate(pose.inverse(),tf2::Vector3(x,.5*y,-.37))-mount);
    times.push_back(-.1*(1-ratio));
  }
  return cloud(100.1,points,times);
}
}
TEST(SuhyeonMotionLeveler, SelectsPointTimeCompensationForAChangingRoadObservation) {
  lidar_leveler::SuhyeonMotionLeveler core;const auto m=mounts();
  const auto a=state(100,-.03,-.05,0),b=state(100.1,.12,.03,0);
  core.process(cloud(100,{{1,0,0}},{0}),a,m);
  const auto result=core.process(roadPatch(a,b,false),b,m);
  for(std::size_t i=0;i<result.width;++i) EXPECT_NEAR(xyz(result,i)[2],-.37,2e-5);
}
TEST(SuhyeonMotionLeveler, RetainsRigidGeometryWhenPointTimingWouldWarpAFlatPatch) {
  lidar_leveler::SuhyeonMotionLeveler core;const auto m=mounts();
  const auto a=state(100,-.03,-.05,0),b=state(100.1,.12,.03,0);
  core.process(cloud(100,{{1,0,0}},{0}),a,m);
  const auto result=core.process(roadPatch(a,b,true),b,m);
  for(std::size_t i=0;i<result.width;++i) EXPECT_NEAR(xyz(result,i)[2],-.37,2e-5);
}
