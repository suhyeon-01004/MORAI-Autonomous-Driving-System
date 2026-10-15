#include <speed_filter/cores/dynamic_zone_filter.hpp>
#include <gtest/gtest.h>
TEST(DynamicZoneFilter, PreservesFullBrakeBeyondRestartAssistTimeout) {
  speed_filter::SpeedFilterParameters p;p.stop_tolerance_sec=0.1;
  speed_filter::DynamicZoneFilter core(p);
  interfaces::CompetitionVehicleStatus status;morai_msgs::CtrlCmd command;
  command.longlCmdType=1;command.brake=1;command.steering=0.2;
  for(double time:{1.0,2.0,32.0,100.0}) {
    status.header.stamp.fromSec(time);const auto result=core.process(command,status);
    EXPECT_DOUBLE_EQ(result.brake,1);EXPECT_DOUBLE_EQ(result.accel,0);EXPECT_DOUBLE_EQ(result.steering,0.2);
  }
  status.header.stamp.fromSec(101);command.brake=0;command.accel=0.2;
  EXPECT_DOUBLE_EQ(core.process(command,status).accel,0.2);
}
