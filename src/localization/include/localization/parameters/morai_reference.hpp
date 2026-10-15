#pragma once
#include <localization/cores/morai_reference.hpp>
#include <node_pipeline/extension.hpp>
#include <cmath>
#include <stdexcept>
namespace localization {
inline MoraiReferenceParameters loadMoraiReferenceParameters(const node_pipeline::ParamReader& params) {
  MoraiReferenceParameters result;
  result.position_filter_time_constant_sec = params.number("position_filter_time_constant_sec");
  result.yaw_offset_rad = params.number("yaw_offset_rad");
  result.gps_height_m = params.number("gps_height_m");
  if (!std::isfinite(result.position_filter_time_constant_sec) ||
      result.position_filter_time_constant_sec < 0 || result.position_filter_time_constant_sec > 1 ||
      !std::isfinite(result.yaw_offset_rad) || !std::isfinite(result.gps_height_m) || result.gps_height_m < 0)
    throw std::invalid_argument("invalid MORAI reference localization parameters");
  return result;
}
}  // namespace localization
