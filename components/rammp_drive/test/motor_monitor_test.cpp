#include <doctest/doctest.h>

#include "rammp_drive/motor_monitor.hpp"

using namespace rammp::drive;
using rammp::AxisId;

namespace {
rammp::MotorState state(AxisId id, uint32_t uptime_ms,
                        rammp::BoardState s = rammp::BoardState::DISARMED) {
  rammp::MotorState m{};
  m.api_version = RAMMP_MOTOR_API_VERSION;
  m.axis_id = id;
  m.state = s;
  m.uptime_ms = uptime_ms;
  return m;
}
} // namespace

TEST_CASE("a board never heard from is not ready") {
  MotorMonitor m;
  CHECK_FALSE(m.axis(AxisId::DRIVE_LEFT));
  CHECK_FALSE(m.ready(AxisId::DRIVE_LEFT, 0.0));
  CHECK_FALSE(m.fresh(AxisId::DRIVE_LEFT, 0.0));
}

TEST_CASE("a board is ready while fresh, on this API and not faulted") {
  MotorMonitor m;
  CHECK(m.update(state(AxisId::DRIVE_LEFT, 1000), 10.0));
  CHECK(m.ready(AxisId::DRIVE_LEFT, 10.4));
  CHECK_FALSE(m.ready(AxisId::DRIVE_LEFT, 10.6)); // stale after 0.5 s
  CHECK_FALSE(m.ready(AxisId::DRIVE_RIGHT, 10.0));

  auto faulted = state(AxisId::DRIVE_LEFT, 1050, rammp::BoardState::FAULT);
  faulted.fault_code = rammp::FaultCode::WATCHDOG;
  m.update(faulted, 11.0);
  CHECK_FALSE(m.ready(AxisId::DRIVE_LEFT, 11.0));
  REQUIRE(m.fault(AxisId::DRIVE_LEFT));
  CHECK(*m.fault(AxisId::DRIVE_LEFT) == rammp::FaultCode::WATCHDOG);

  auto old = state(AxisId::DRIVE_LEFT, 1100);
  old.api_version = RAMMP_MOTOR_API_VERSION - 1;
  m.update(old, 12.0);
  CHECK_FALSE(m.ready(AxisId::DRIVE_LEFT, 12.0));
  CHECK(m.axis(AxisId::DRIVE_LEFT)->version_mismatch);
}

TEST_CASE("a board whose uptime goes back restarted") {
  MotorMonitor m;
  m.update(state(AxisId::DRIVE_RIGHT, 5000), 1.0);
  m.update(state(AxisId::DRIVE_RIGHT, 5050), 1.05);
  CHECK_FALSE(m.take_restarted(AxisId::DRIVE_RIGHT));
  m.update(state(AxisId::DRIVE_RIGHT, 20), 3.0);
  CHECK(m.take_restarted(AxisId::DRIVE_RIGHT));
  CHECK_FALSE(m.take_restarted(AxisId::DRIVE_RIGHT));
  CHECK(m.axis(AxisId::DRIVE_RIGHT)->restarts == 1);
}

TEST_CASE("states from axes not in the table are ignored") {
  MotorMonitor m;
  CHECK_FALSE(m.update(state(AxisId::UNASSIGNED, 0), 0.0));
  CHECK_FALSE(m.update(state(static_cast<AxisId>(9), 0), 0.0));
}
