#pragma once
#include <node_pipeline/extension.hpp>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <interfaces/CompetitionVehicleStatus.h>
#include <cmath>
#include <vector>
namespace localization {
struct MoraiReferenceInputs {
  void operator()(const sensor_msgs::NavSatFix& msg, const node_pipeline::HealthLimits&,
                  std::vector<node_pipeline::Kind>& issues) const {
    if (msg.status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX ||
        (msg.latitude == 0 && msg.longitude == 0 && msg.altitude == 0))
      issues.push_back(node_pipeline::Kind::Missing);
    if (msg.latitude < -80 || msg.latitude > 84 || msg.longitude < -180 || msg.longitude > 180)
      issues.push_back(node_pipeline::Kind::OutRangePositive);
  }
  void operator()(const sensor_msgs::Imu& msg, const node_pipeline::HealthLimits&,
                  std::vector<node_pipeline::Kind>& issues) const {
    // node.yaml checks only linear acceleration; the new Core also requires quaternion and yaw rate.
    const auto& q = msg.orientation;
    for (double value : {q.x, q.y, q.z, q.w, msg.angular_velocity.z}) {
      if (std::isnan(value)) { issues.push_back(node_pipeline::Kind::NaN); return; }
      if (std::isinf(value)) { issues.push_back(node_pipeline::Kind::Inf); return; }
    }
    const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    // MORAI bridge uses covariance[0] = -1 for absent covariance, even with a supplied quaternion.
    if (!std::isfinite(norm) || norm < 1e-6)
      issues.push_back(node_pipeline::Kind::Missing);
  }
  void operator()(const interfaces::CompetitionVehicleStatus& msg, const node_pipeline::HealthLimits&,
                  std::vector<node_pipeline::Kind>& issues) const {
    if (std::abs(msg.velocity_x_mps) > 50.0) issues.push_back(node_pipeline::Kind::OutRangePositive);
  }
};
}  // namespace localization
