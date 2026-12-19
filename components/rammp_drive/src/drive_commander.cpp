#include "rammp_drive/drive_commander.hpp"

#include <algorithm>
#include <cmath>

namespace rammp::drive {

DriveCommander::DriveCommander()
    : DriveCommander(Config{}) {}

bool DriveCommander::update_rest_mode(bool drive, bool at_rest, const Wheel &left,
                                      const Wheel &right) {
  if (!drive || !config_.coast_at_rest || !at_rest) {
    rest_mode_ = RestMode::DRIVING;
    rest_ticks_ = 0;
    return false;
  }
  if (rest_mode_ == RestMode::DRIVING) {
    // still slowing under power, but not long enough for the boards' hold to start rocking
    const float fastest = std::max(std::abs(left.velocity), std::abs(right.velocity));
    if (fastest < config_.coast_enter_radps || ++rest_ticks_ >= config_.coast_enter_ticks) {
      rest_mode_ = RestMode::COASTING;
      coast_start_ = {left.position, right.position};
    }
  } else if (rest_mode_ == RestMode::COASTING) {
    // distance, not speed: the chair springs back up to ~0.5 rad/s right after a stop
    const float travel = std::max(std::abs(left.position - coast_start_[0]),
                                  std::abs(right.position - coast_start_[1]));
    if (travel > config_.roll_guard_travel_rad) {
      rest_mode_ = RestMode::HOLDING;
    }
  }
  return rest_mode_ == RestMode::COASTING;
}

DriveCommander::Commands DriveCommander::command(bool drive, const BaseDrive::Output &out,
                                                 float max_motor_acceleration, const Wheel &left,
                                                 const Wheel &right) {
  Commands c;
  const uint8_t seq = ++seq_;
  const float accel_limit =
      config_.accel_limit_margin > 0.0f ? config_.accel_limit_margin * max_motor_acceleration
                                        : 0.0f;
  const float l = std::abs(out.motors.left);
  const float r = std::abs(out.motors.right);
  const auto inside = [&](float self, float other) {
    return config_.inside_wheel_torque_limit_nm > 0.0f &&
           other >= config_.inside_wheel_min_outer_radps &&
           self < config_.inside_wheel_speed_ratio * other;
  };
  c.left_capped = drive && inside(l, r);
  c.right_capped = drive && inside(r, l);
  const bool coast = update_rest_mode(drive, out.at_rest, left, right);
  c.rest_mode = rest_mode_;

  auto build = [&](float velocity, bool capped, uint8_t clear_fault) {
    rammp::MotorCommand m{};
    m.seq = seq;
    m.mode = rammp::ControlMode::VELOCITY;
    m.requested_state = rammp::RequestedState::DISARMED;
    m.clear_fault_req_id = clear_fault;
    if (!drive) {
      return m;
    }
    m.requested_state = rammp::RequestedState::ARMED;
    m.velocity = std::isfinite(velocity) ? velocity : 0.0f;
    m.accel_limit = accel_limit;
    if (capped) {
      m.torque_limit = config_.inside_wheel_torque_limit_nm;
    }
    if (coast) {
      m.mode = rammp::ControlMode::COAST;
      m.velocity = 0.0f;
    }
    return m;
  };
  c.left = build(out.motors.left, c.left_capped, clear_fault_req_[0]);
  c.right = build(out.motors.right, c.right_capped, clear_fault_req_[1]);
  return c;
}

DriveCommander::Commands DriveCommander::safe_stop() {
  Commands c;
  const uint8_t seq = ++seq_;
  rest_mode_ = RestMode::DRIVING;
  rest_ticks_ = 0;
  auto build = [&](uint8_t clear_fault) {
    rammp::MotorCommand m{};
    m.seq = seq;
    m.requested_state = rammp::RequestedState::SAFE_STOP;
    m.mode = rammp::ControlMode::VELOCITY;
    m.clear_fault_req_id = clear_fault;
    return m;
  };
  c.left = build(clear_fault_req_[0]);
  c.right = build(clear_fault_req_[1]);
  return c;
}

} // namespace rammp::drive
