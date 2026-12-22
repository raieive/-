#pragma once

#include "sensor_monitor.h"

namespace cleaner {
class ImuZero {
 public:
  static constexpr unsigned sample_count = 48;

  bool add(const ImuSample& sample) {
    const auto& g = sample.acceleration_g;
    const double norm = std::hypot(g[0], g[1], g[2]);
    if (failed_ || count_ == sample_count || !std::isfinite(norm) ||
        norm < 0.85 || norm > 1.15) {
      failed_ = true;
      return false;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
      const float rate = sample.angular_velocity_dps[axis];
      if (!std::isfinite(rate) || std::abs(rate) > 5.0f ||
          (count_ && (std::abs(rate - first_.angular_velocity_dps[axis]) > 1.5f ||
                      std::abs(g[axis] - first_.acceleration_g[axis]) > 0.08f))) {
        failed_ = true;
        return false;
      }
    }
    if (!count_) first_ = sample;
    for (unsigned axis = 0; axis < 3; ++axis)
      total_[axis] += sample.angular_velocity_dps[axis];
    ++count_;
    return true;
  }

  bool ready() const { return !failed_ && count_ == sample_count; }

  ImuSample correct(ImuSample sample) const {
    if (ready()) {
      for (unsigned axis = 0; axis < 3; ++axis)
        sample.angular_velocity_dps[axis] -= total_[axis] / sample_count;
    }
    return sample;
  }

 private:
  ImuSample first_{};
  std::array<float, 3> total_{};
  unsigned count_ = 0;
  bool failed_ = false;
};

// 模組座標系的重力角，動態加速度大時不輸出傾角。
inline bool gravity_angles(const ImuSample& sample, double& roll, double& pitch) {
  const auto& g = sample.acceleration_g;
  const double norm = std::hypot(g[0], g[1], g[2]);
  const double horizontal = std::hypot(g[1], g[2]);
  if (!std::isfinite(norm) || norm < 0.85 || norm > 1.15 || horizontal < 0.05)
    return false;
  constexpr double degrees_per_radian = 57.29577951308232;
  roll = std::atan2(g[1], g[2]) * degrees_per_radian;
  pitch = std::atan2(-g[0], horizontal) * degrees_per_radian;
  return true;
}
}  // namespace cleaner
