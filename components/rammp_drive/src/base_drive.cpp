#include "rammp_drive/base_drive.hpp"

#include <algorithm>
#include <cmath>

namespace rammp::drive {

BaseDrive::BaseDrive(const Config &config)
    : kinematics_(config.platform.kinematics)
    , profile_(config.profile)
    , planning_period_s_(config.planning_period_s > 0.0f ? config.planning_period_s : 0.02f)
    , planner_(to_planner_config(config.profile)) {}

void BaseDrive::set_target(float linear, float angular) {
  if (!std::isfinite(linear) || !std::isfinite(angular)) {
    planner_.stop();
    return;
  }
  planner_.set_target(linear, angular);
}

void BaseDrive::set_velocity(float linear_mps, float angular_radps) {
  if (!std::isfinite(linear_mps) || !std::isfinite(angular_radps)) {
    planner_.stop();
    return;
  }
  DriveProfile p = profile();
  const float max_linear = linear_mps < 0.0f && p.max_reverse_linear_velocity_mps > 0.0f
                               ? p.max_reverse_linear_velocity_mps
                               : p.max_linear_velocity_mps;
  const float linear = max_linear > 0.0f ? linear_mps / max_linear : 0.0f;
  const float angular =
      p.max_angular_velocity_radps > 0.0f ? angular_radps / p.max_angular_velocity_radps : 0.0f;
  const float scale = std::max({1.0f, std::abs(linear), std::abs(angular)});
  planner_.set_target(linear / scale, angular / scale);
}

void BaseDrive::stop() { planner_.stop(); }

void BaseDrive::halt() {
  planner_.stop();
  planner_.reset();
}

bool BaseDrive::set_profile(const DriveProfile &profile) {
  if (!planner_.set_config(to_planner_config(profile), false)) {
    return false;
  }
  std::lock_guard<std::mutex> lk(mutex_);
  profile_ = profile;
  return true;
}

DriveProfile BaseDrive::profile() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return profile_;
}

BaseDrive::Output BaseDrive::step(float dt) {
  if (std::isfinite(dt) && dt > 0.0f) {
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / planning_period_s_ - 1e-4f)));
    const float h = dt / static_cast<float>(steps);
    for (int i = 0; i < steps; i++) {
      planner_.update(h);
    }
  }
  const auto cmd = planner_.output();
  const auto target = planner_.get_target();
  Output out;
  out.planned = espp::Twist2d{cmd.linear_velocity, 0.0f, cmd.angular_velocity};
  out.motors = kinematics_.motor_speeds(out.planned);
  out.at_rest = target.first == 0.0f && target.second == 0.0f && cmd.linear_velocity == 0.0f &&
                cmd.angular_velocity == 0.0f;
  return out;
}

float BaseDrive::max_motor_acceleration() const {
  const DriveProfile p = profile();
  const auto &k = kinematics_.config();
  if (!kinematics_.is_valid()) {
    return 0.0f;
  }
  const float linear = std::max(p.max_linear_acceleration_mps2, p.stopping_linear_acceleration_mps2);
  const float angular =
      std::max(p.max_angular_acceleration_radps2, p.stopping_angular_acceleration_radps2);
  return (linear + angular * k.track_width / 2.0f) / k.wheel_radius * k.gear_ratio;
}

} // namespace rammp::drive
