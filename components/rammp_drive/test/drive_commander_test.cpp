#include <doctest/doctest.h>

#include "rammp_drive/drive_commander.hpp"

using namespace rammp::drive;
using rammp::ControlMode;
using rammp::RequestedState;
using RestMode = DriveCommander::RestMode;

namespace {
BaseDrive::Output moving(float left, float right) {
  return {.planned = {}, .motors = {left, right}, .at_rest = false};
}
const BaseDrive::Output kRest{};
const DriveCommander::Wheel kStill{};
} // namespace

TEST_CASE("not driving: both boards DISARMED, one seq per tick") {
  DriveCommander c;
  auto a = c.command(false, moving(2, -2), 5.0f, kStill, kStill);
  CHECK(a.left.requested_state == RequestedState::DISARMED);
  CHECK(a.right.requested_state == RequestedState::DISARMED);
  CHECK(a.left.velocity == 0.0f);
  CHECK(a.left.seq == a.right.seq);
  auto b = c.command(false, kRest, 5.0f, kStill, kStill);
  CHECK(b.left.seq == static_cast<uint8_t>(a.left.seq + 1));
}

TEST_CASE("driving: ARMED in VELOCITY at the wheel speeds, ramped a margin over the profile") {
  DriveCommander c;
  auto t = c.command(true, moving(2, -2), 4.0f, kStill, kStill);
  CHECK(t.left.requested_state == RequestedState::ARMED);
  CHECK(t.left.mode == ControlMode::VELOCITY);
  CHECK(t.left.velocity == 2.0f);
  CHECK(t.right.velocity == -2.0f);
  CHECK(t.left.accel_limit == doctest::Approx(5.0f));
  CHECK(t.left.torque_limit == 0.0f);
  CHECK(t.rest_mode == RestMode::DRIVING);
}

TEST_CASE("the inside wheel of a tight turn is torque-capped, a spin in place is not") {
  DriveCommander c;
  auto t = c.command(true, moving(0.1f, -2.0f), 4.0f, kStill, kStill);
  CHECK(t.left_capped);
  CHECK_FALSE(t.right_capped);
  CHECK(t.left.torque_limit == doctest::Approx(23.4f));
  CHECK(t.right.torque_limit == 0.0f);
  t = c.command(true, moving(-1.7f, -1.7f), 4.0f, kStill, kStill);
  CHECK_FALSE(t.left_capped);
  CHECK_FALSE(t.right_capped);
  t = c.command(true, moving(0.1f, 0.4f), 4.0f, kStill, kStill); // the other too slow
  CHECK_FALSE(t.left_capped);
}

TEST_CASE("at rest the boards coast once the wheels are slow") {
  DriveCommander c;
  c.command(true, moving(1, -1), 4.0f, kStill, kStill);
  auto t = c.command(true, kRest, 4.0f, {0.1f, 3.0f}, {-0.1f, -2.0f});
  CHECK(t.rest_mode == RestMode::COASTING);
  CHECK(t.left.requested_state == RequestedState::ARMED);
  CHECK(t.left.mode == ControlMode::COAST);
  CHECK(t.right.mode == ControlMode::COAST);
  CHECK(t.left.velocity == 0.0f);
}

TEST_CASE("at rest the boards coast after eight ticks even if the wheels still turn") {
  DriveCommander c;
  const DriveCommander::Wheel fast{1.0f, 0.0f};
  for (int i = 1; i < 8; i++) {
    auto t = c.command(true, kRest, 4.0f, fast, fast);
    CHECK(t.rest_mode == RestMode::DRIVING);
    CHECK(t.left.mode == ControlMode::VELOCITY);
  }
  CHECK(c.command(true, kRest, 4.0f, fast, fast).rest_mode == RestMode::COASTING);
}

TEST_CASE("the roll guard holds a base that rolls while coasting, until the stick moves") {
  DriveCommander c;
  c.command(true, kRest, 4.0f, {0.0f, 10.0f}, {0.0f, -5.0f}); // coast from here
  REQUIRE(c.rest_mode() == RestMode::COASTING);
  auto t = c.command(true, kRest, 4.0f, {0.3f, 10.9f}, {0.0f, -5.0f});
  CHECK(t.rest_mode == RestMode::COASTING);
  t = c.command(true, kRest, 4.0f, {0.3f, 11.2f}, {0.0f, -5.0f}); // 1.2 rad
  CHECK(t.rest_mode == RestMode::HOLDING);
  CHECK(t.left.mode == ControlMode::VELOCITY);
  CHECK(t.left.velocity == 0.0f);
  CHECK(t.left.requested_state == RequestedState::ARMED);
  t = c.command(true, kRest, 4.0f, {0.0f, 10.0f}, {0.0f, -5.0f}); // rolled back: still holding
  CHECK(t.rest_mode == RestMode::HOLDING);
  t = c.command(true, moving(1, -1), 4.0f, kStill, kStill);
  CHECK(t.rest_mode == RestMode::DRIVING);
}

TEST_CASE("coast at rest off: a powered zero-speed command") {
  DriveCommander c({.coast_at_rest = false});
  for (int i = 0; i < 20; i++) {
    auto t = c.command(true, kRest, 4.0f, kStill, kStill);
    CHECK(t.left.mode == ControlMode::VELOCITY);
    CHECK(t.rest_mode == RestMode::DRIVING);
  }
}

TEST_CASE("fault clears and the exit's safe stop") {
  DriveCommander c;
  CHECK(c.command(false, kRest, 4.0f, kStill, kStill).left.clear_fault_req_id == 0);
  c.clear_faults();
  auto t = c.command(false, kRest, 4.0f, kStill, kStill);
  CHECK(t.left.clear_fault_req_id == 1);
  CHECK(t.right.clear_fault_req_id == 1);
  auto s = c.safe_stop();
  CHECK(s.left.requested_state == RequestedState::SAFE_STOP);
  CHECK(s.right.requested_state == RequestedState::SAFE_STOP);
  CHECK(s.left.seq == static_cast<uint8_t>(t.left.seq + 1));
  CHECK(s.left.clear_fault_req_id == 1);
}
