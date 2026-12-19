#include <doctest/doctest.h>

#include "pace_racer_sim/board_emulator.hpp"

using namespace rammp::sim;
using rammp::BoardState;
using rammp::ControlMode;
using rammp::FaultCode;
using rammp::RequestedState;
using Kind = BoardEmulator::Drive::Kind;

namespace {
constexpr float kTick = 0.01f; // the board's 10 ms tick

rammp::MotorCommand cmd(RequestedState r, ControlMode m = ControlMode::VELOCITY, float v = 0.0f,
                        float accel = 0.0f, uint8_t clear = 0) {
  rammp::MotorCommand c{};
  c.requested_state = r;
  c.mode = m;
  c.velocity = v;
  c.accel_limit = accel;
  c.clear_fault_req_id = clear;
  return c;
}

/// A board and its wheel on a shared clock; commands sent every 50 ms while `sending`.
struct Bench {
  BoardEmulator board{BoardEmulator::Config{}};
  SimpleWheel wheel{};
  double now{0.0};
  BoardEmulator::Drive drive{};
  std::optional<rammp::MotorCommand> stream;
  int ticks{0};

  void run(float seconds) {
    for (int i = 0; i < static_cast<int>(seconds / kTick + 0.5f); i++) {
      now += kTick;
      if (stream && ticks++ % 5 == 0) {
        board.on_command(*stream, now);
      }
      drive = board.update(now, kTick, wheel.position, wheel.velocity);
      wheel.step(drive, kTick);
    }
  }
  rammp::MotorState report() { return board.state(now, wheel.position, wheel.velocity, 0.0f); }
};
} // namespace

TEST_CASE("a board boots DISARMED with nothing received") {
  Bench b;
  b.run(0.5f);
  const auto s = b.report();
  CHECK(s.state == BoardState::DISARMED);
  CHECK(s.mode == ControlMode::COAST);
  CHECK(s.cmd_age_ms == 65535);
  CHECK(s.api_version == RAMMP_MOTOR_API_VERSION);
  CHECK(s.uptime_ms == doctest::Approx(500).epsilon(0.05));
  CHECK(b.drive.kind == Kind::HI_Z);
}

TEST_CASE("ARMED + VELOCITY: the setpoint ramps at accel_limit, the wheel follows") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 5.0f, 10.0f);
  b.run(0.25f);
  CHECK(b.report().state == BoardState::ARMED);
  CHECK(b.report().mode == ControlMode::VELOCITY);
  CHECK(b.drive.velocity < 2.6f); // 10 rad/s^2 for under 0.25 s
  b.run(1.0f);
  CHECK(b.drive.velocity == doctest::Approx(5.0f));
  CHECK(b.wheel.velocity == doctest::Approx(5.0f).epsilon(0.02));
  CHECK(b.report().accel_limit_eff == doctest::Approx(10.0f));
  CHECK(b.report().cmd_age_ms < 60);
}

TEST_CASE("limits are clamped to the profile's ceilings, 0 is the ceiling") {
  Bench b;
  auto c = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 40.0f);
  c.torque_limit = 50.0f;
  b.stream = c;
  b.run(0.2f);
  CHECK(b.drive.velocity == doctest::Approx(18.8f));
  CHECK(b.drive.torque_limit == doctest::Approx(34.0f));
  const auto s = b.report();
  CHECK(s.vel_limit_eff == doctest::Approx(18.8f));
  CHECK(s.torque_limit_eff == doctest::Approx(34.0f));
  CHECK(s.accel_limit_eff == 0.0f); // hub20: no accel ceiling, the reference steps
}

TEST_CASE("200 ms without a command: safe stop, then held under FAULT(WATCHDOG)") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 4.0f);
  b.run(1.0f);
  b.stream.reset(); // the MIB goes quiet
  b.run(0.15f);
  CHECK(b.report().state == BoardState::ARMED);
  b.run(0.1f);
  CHECK(b.report().state == BoardState::SAFE_STOPPING);
  b.run(1.0f); // 4 rad/s at 200 rpm/s: about 0.2 s, then the wheel settles
  const auto s = b.report();
  CHECK(s.state == BoardState::FAULT);
  CHECK(s.fault_code == FaultCode::WATCHDOG);
  CHECK(b.drive.kind == Kind::HOLD);
  CHECK(b.wheel.velocity == doctest::Approx(0.0f).epsilon(0.01));
  CHECK(s.cmd_age_ms > 1000);
}

TEST_CASE("a new clear counter clears the fault into DISARMED; then ARMED drives again") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 2.0f);
  b.run(0.5f);
  b.stream.reset();
  b.run(1.0f);
  REQUIRE(b.report().state == BoardState::FAULT);
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 2.0f); // same counter: no clear
  b.run(0.3f);
  CHECK(b.report().state == BoardState::FAULT);
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 2.0f, 0.0f, 1);
  b.run(0.05f);
  CHECK(b.report().clear_fault_ack == 1);
  b.run(0.5f);
  CHECK(b.report().state == BoardState::ARMED);
  CHECK(b.wheel.velocity == doctest::Approx(2.0f).epsilon(0.05));
}

TEST_CASE("SAFE_STOP holds; ARMED from HOLDING resumes") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.5f);
  b.stream = cmd(RequestedState::SAFE_STOP, ControlMode::VELOCITY, 3.0f, 6.0f);
  b.run(0.2f);
  CHECK(b.report().state == BoardState::SAFE_STOPPING);
  b.run(1.0f);
  CHECK(b.report().state == BoardState::HOLDING);
  CHECK(b.drive.kind == Kind::HOLD);
  CHECK(b.drive.torque_limit == doctest::Approx(17.0f)); // the reduced cap
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, -1.0f);
  b.run(0.5f);
  CHECK(b.report().state == BoardState::ARMED);
  CHECK(b.wheel.velocity == doctest::Approx(-1.0f).epsilon(0.05));
}

TEST_CASE("ESTOP: Hi-Z at once and while requested; only DISARMED releases it") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.5f);
  b.stream = cmd(RequestedState::ESTOP);
  b.run(0.02f);
  CHECK(b.drive.kind == Kind::HI_Z);
  CHECK(b.report().state == BoardState::DISARMED);
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.3f);
  CHECK(b.drive.kind == Kind::HI_Z);
  b.stream = cmd(RequestedState::DISARMED);
  b.run(0.1f);
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.5f);
  CHECK(b.report().state == BoardState::ARMED);
  CHECK(b.drive.kind == Kind::VELOCITY);
}

TEST_CASE("COAST while ARMED frees the wheel; an injected fault coasts and latches") {
  Bench b;
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.5f);
  b.stream = cmd(RequestedState::ARMED, ControlMode::COAST);
  b.run(0.1f);
  CHECK(b.drive.kind == Kind::HI_Z);
  CHECK(b.report().mode == ControlMode::COAST);
  CHECK(b.report().state == BoardState::ARMED);
  b.board.inject_fault(FaultCode::OVERCURRENT);
  b.stream = cmd(RequestedState::ARMED, ControlMode::VELOCITY, 3.0f);
  b.run(0.3f);
  CHECK(b.report().state == BoardState::FAULT);
  CHECK(b.report().fault_code == FaultCode::OVERCURRENT);
  CHECK(b.drive.kind == Kind::HI_Z);
}

TEST_CASE("a reboot starts the uptime again") {
  Bench b;
  b.run(1.0f);
  const auto before = b.report().uptime_ms;
  b.board.reboot();
  b.run(0.1f);
  CHECK(b.report().uptime_ms < before);
}
