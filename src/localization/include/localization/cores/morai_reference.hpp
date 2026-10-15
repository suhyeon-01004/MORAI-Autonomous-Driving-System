#pragma once
#include <localization/libraries/projection.hpp>
#include <localization/banks/ekf_state.hpp>
#include <interfaces/CompetitionVehicleStatus.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <cmath>
#include <cstdint>

namespace localization {
struct MoraiReferenceParameters {
  double position_filter_time_constant_sec = 0.30;
  double yaw_offset_rad = -0.023512203018241612;
  double gps_height_m = 1.2;
};

// Adapted from Team-Stier/MOLIT2026-stier1 at d71cadc7f1bb040ae026f95d0a19292d16ca8978:
// morai_localization/estimation/position_estimator.hpp and localization_fusion_node.cpp.
// Source GPS-anchored trapezoidal motion prediction and exponential correction;
// ROS transport, source fallback and validity checks belong to this workspace's Pipeline.
class MoraiReference {
 public:
  MoraiReference(MoraiReferenceParameters parameters, EkfState& shared)
      : parameters_(parameters), shared_(shared) {}

  nav_msgs::Odometry process(const sensor_msgs::NavSatFix& gps,
                            const sensor_msgs::Imu& imu,
                            const interfaces::CompetitionVehicleStatus& status) {
    const auto& q = imu.orientation;
    const double squared_norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    const double yaw = std::atan2(2*(q.w*q.z + q.x*q.y),
                                 squared_norm - 2*(q.y*q.y + q.z*q.z)) + parameters_.yaw_offset_rad;
    const double speed = status.velocity_x_mps;
    const double vx = speed * std::cos(yaw);
    const double vy = speed * std::sin(yaw);
    const auto imu_stamp = imu.header.stamp.toNSec();
    const auto gps_stamp = gps.header.stamp.toNSec();
    // Another Core advanced the bank during the tunnel: re-anchor on return,
    // rather than reconnecting a pre-tunnel GPS prediction history.
    const bool resume = initialized_ && shared_.previous_imu_stamp != last_shared_imu_stamp_;
    if (!initialized_ || resume || gps_stamp != previous_gps_stamp_) {
      const auto xy = projectGps(gps.latitude, gps.longitude);
      const double dt = (static_cast<double>(gps_stamp) - static_cast<double>(previous_gps_stamp_)) * 1e-9;
      double x = xy[0], y = xy[1];
      if (initialized_ && !resume && parameters_.position_filter_time_constant_sec > 0 &&
          dt > 0 && dt <= 0.25 && std::abs(speed) >= 0.1) {
        const double predicted_x = gps_x_ + 0.5 * (previous_vx_ + vx) * dt;
        const double predicted_y = gps_y_ + 0.5 * (previous_vy_ + vy) * dt;
        const double residual_x = x - predicted_x;
        const double residual_y = y - predicted_y;
        // The reference estimator re-anchors after a teleport or motion-model discontinuity.
        if (std::hypot(residual_x, residual_y) <= 0.75) {
          const double alpha = -std::expm1(-dt / parameters_.position_filter_time_constant_sec);
          x = predicted_x + alpha * residual_x;
          y = predicted_y + alpha * residual_y;
        }
      }
      gps_x_ = x;
      gps_y_ = y;
      gps_z_ = gps.altitude - parameters_.gps_height_m;
      previous_vx_ = vx;
      previous_vy_ = vy;
      previous_gps_stamp_ = gps_stamp;
      initialized_ = true;
    }
    // Preserve the current IMU-time output contract without repeatedly filtering one GPS fix.
    const double age = (static_cast<double>(imu_stamp) - static_cast<double>(gps_stamp)) * 1e-9;
    shared_.state << gps_x_ + vx * age, gps_y_ + vy * age, gps_z_, vx, vy, 0.0;
    if (!shared_.initialized || resume) shared_.covariance.setIdentity();
    shared_.initialized = true;
    shared_.previous_imu_stamp = imu_stamp;
    shared_.previous_gps_stamp = gps_stamp;
    shared_.previous_status_stamp = status.header.stamp.toNSec();
    last_shared_imu_stamp_ = imu_stamp;

    nav_msgs::Odometry message;
    message.child_frame_id = "base_link";
    message.pose.pose.position.x = shared_.state[0];
    message.pose.pose.position.y = shared_.state[1];
    message.pose.pose.position.z = shared_.state[2];
    message.pose.pose.orientation.z = std::sin(yaw / 2);
    message.pose.pose.orientation.w = std::cos(yaw / 2);
    message.twist.twist.linear.x = speed;
    message.twist.twist.angular.z = imu.angular_velocity.z;
    return message;
  }
 private:
  MoraiReferenceParameters parameters_;
  EkfState& shared_;
  bool initialized_ = false;
  double gps_x_ = 0, gps_y_ = 0, gps_z_ = 0;
  double previous_vx_ = 0, previous_vy_ = 0;
  std::uint64_t previous_gps_stamp_ = 0, last_shared_imu_stamp_ = 0;
};
}  // namespace localization
