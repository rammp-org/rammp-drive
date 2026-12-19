#include <algorithm>
#include <cmath>

#include <doctest/doctest.h>

#include "rammp_drive/drive_session.hpp"

using namespace rammp::drive;
using rammp::AxisId;
using rammp::BoardState;
using rammp::ControlMode;
using rammp::RequestedState;

namespace {
constexpr float kDt = 0.05f;

/// A PACE RACER board, simply: it arms when asked, follows a VELOCITY command at
/// its accel_limit, coasts down when Hi-Z, and reports its state.
struct Board {
  AxisId id;
  BoardState state{BoardState::DISARMED};
  rammp::FaultCode fault{rammp::FaultCode::NONE};
  float velocity{0.0f};
  float position{0.0f};
  uint32_t uptime_ms{0};
  uint8_t seq{0};

  void apply(const rammp::MotorCommand &c, float dt) {
    uptime_ms += static_cast<uint32_t>(dt * 1000.0f);
    if (state == BoardState::FAULT) {
      velocity = 0.0f;
    } else if (c.requested_state == RequestedState::ARMED && c.mode == ControlMode::VELOCITY) {
      state = BoardState::ARMED;
      const float step = c.accel_limit > 0.0f ? c.accel_limit * dt : 1e9f;
      velocity += std::clamp(c.velocity - velocity, -step, step);
    } else {
      state = c.requested_state == RequestedState::ARMED ? BoardState::ARMED : BoardState::DISARMED;
      velocity *= 0.8f; // rolling resistance, Hi-Z
    }
    position += velocity * dt;
  }
  rammp::MotorState report() {
    rammp::MotorState s{};
    s.api_version = RAMMP_MOTOR_API_VERSION;
    s.axis_id = id;
    s.seq = ++seq;
    s.state = state;
    s.fault_code = fault;
    s.uptime_ms = uptime_ms;
    s.velocity = velocity;
    s.position = position;
    return s;
  }
};

struct Rig {
  DriveSession session{DriveSession::Config{}};
  Board left{AxisId::DRIVE_LEFT};
  Board right{AxisId::DRIVE_RIGHT};
  double now{0.0};
  bool boards_on{true};
  DriveSession::Tick last{};

  DriveSession::Tick tick(std::optional<Demand> demand) {
    now += kDt;
    if (boards_on) {
      session.monitor().update(left.report(), now);
      session.monitor().update(right.report(), now);
    }
    last = session.tick(now, kDt, demand);
    left.apply(last.commands.left, kDt);
    right.apply(last.commands.right, kDt);
    return last;
  }
  void run(float seconds, std::optional<Demand> demand) {
    for (int i = 0; i < static_cast<int>(seconds / kDt); i++) {
      tick(demand);
    }
  }
  espp::Twist2d chassis() const {
    return session.base().kinematics().twist({left.velocity, right.velocity});
  }
};
} // namespace

TEST_CASE("idle: the boards are DISARMED and the stick does nothing") {
  Rig r;
  r.run(1.0f, Demand{1, 0});
  CHECK_FALSE(r.last.enabled);
  CHECK(r.last.commands.left.requested_state == RequestedState::DISARMED);
  CHECK(r.chassis().vx == 0.0f);
}

TEST_CASE("enabled: the stick drives the base to the profile's speed") {
  Rig r;
  r.session.enable(true);
  r.run(6.0f, Demand{1, 0});
  CHECK(r.last.enabled);
  CHECK(r.last.boards_ready);
  CHECK(r.last.commands.left.requested_state == RequestedState::ARMED);
  CHECK(r.chassis().vx == doctest::Approx(0.75f).epsilon(0.01));
  CHECK(r.left.velocity > 0.0f);
  CHECK(r.right.velocity < 0.0f); // mirrored
  r.run(3.0f, Demand{0, 1});      // stick left: spin counter-clockwise
  CHECK(r.chassis().vx == doctest::Approx(0.0f).epsilon(0.01));
  CHECK(r.chassis().wz == doctest::Approx(1.0f).epsilon(0.01));
}

TEST_CASE("released: the base stops, then the boards coast") {
  Rig r;
  r.session.enable(true);
  r.run(6.0f, Demand{1, 0});
  r.run(2.0f, Demand{});
  CHECK(r.chassis().vx == doctest::Approx(0.0f).epsilon(0.01));
  CHECK(r.last.motion.at_rest);
  CHECK(r.last.commands.left.mode == ControlMode::COAST);
  CHECK(r.last.commands.left.requested_state == RequestedState::ARMED);
}

TEST_CASE("without both boards the drive stays still, enabled") {
  Rig r;
  r.boards_on = false;
  r.session.enable(true);
  r.run(2.0f, Demand{1, 0});
  CHECK(r.last.enabled);
  CHECK_FALSE(r.last.boards_ready);
  CHECK(r.last.motion.planned.vx == 0.0f);
  CHECK(r.last.commands.left.velocity == 0.0f);
}

TEST_CASE("a board faulting while driving stops the base") {
  Rig r;
  r.session.enable(true);
  r.run(6.0f, Demand{1, 0});
  r.right.state = BoardState::FAULT;
  r.right.fault = rammp::FaultCode::OVERCURRENT;
  r.run(3.0f, Demand{1, 0});
  CHECK_FALSE(r.last.boards_ready);
  CHECK(r.last.motion.planned.vx == 0.0f);
  CHECK(r.left.velocity == doctest::Approx(0.0f).epsilon(0.01));
  r.session.clear_faults();
  CHECK(r.tick(Demand{}).commands.right.clear_fault_req_id == 1);
}

TEST_CASE("a stick that stops arriving ends the drive") {
  Rig r;
  r.session.enable(true);
  r.run(3.0f, Demand{1, 0});
  auto t = r.tick(std::nullopt);
  CHECK(t.input_lost);
  CHECK_FALSE(t.enabled);
  CHECK(t.commands.left.requested_state == RequestedState::DISARMED);
  t = r.tick(Demand{1, 0}); // the stick back: still IDLE until enabled again
  CHECK_FALSE(t.enabled);
  CHECK_FALSE(t.input_lost);
}

TEST_CASE("the LOW profile caps the speed; the exit's safe stop") {
  Rig r;
  CHECK(r.session.set_profile(rammp::DriveProfile::LOW));
  CHECK(r.session.profile() == rammp::DriveProfile::LOW);
  r.session.enable(true);
  r.run(4.0f, Demand{1, 0});
  CHECK(r.chassis().vx == doctest::Approx(0.35f).epsilon(0.01));
  const auto s = r.session.safe_stop();
  CHECK(s.left.requested_state == RequestedState::SAFE_STOP);
  CHECK_FALSE(r.session.enabled());
}
