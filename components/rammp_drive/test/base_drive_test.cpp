#include <cmath>

#include <doctest/doctest.h>

#include "rammp_drive/base_drive.hpp"

using namespace rammp::drive;

namespace {
constexpr float kDt = 0.05f; // the 20 Hz command tick

BaseDrive::Output run(BaseDrive &d, float seconds) {
  BaseDrive::Output out;
  for (int i = 0; i < static_cast<int>(seconds / kDt); i++) {
    out = d.step(kDt);
  }
  return out;
}
} // namespace

TEST_CASE("at rest until asked") {
  BaseDrive d({});
  const auto out = d.step(kDt);
  CHECK(out.at_rest);
  CHECK(out.motors.left == 0.0f);
  CHECK(out.motors.right == 0.0f);
}

TEST_CASE("full stick forward: the profile's top speed, the right wheel mirrored") {
  BaseDrive d({.platform = Platforms::rammp_gen1(), .profile = ChairProfiles::normal()});
  d.set_target(1.0f, 0.0f);
  const auto early = d.step(kDt);
  CHECK_FALSE(early.at_rest);
  CHECK(early.planned.vx > 0.0f);
  CHECK(early.planned.vx < 0.05f); // jerk- and acceleration-limited
  const auto out = run(d, 6.0f);
  CHECK(out.planned.vx == doctest::Approx(0.75f));
  CHECK(out.planned.wz == doctest::Approx(0.0f));
  const float wheel = 0.75f / (0.355f / 2.0f);
  CHECK(out.motors.left == doctest::Approx(wheel));
  CHECK(out.motors.right == doctest::Approx(-wheel)); // invert_right
}

TEST_CASE("a left turn speeds the right wheel; reverse is capped by the profile") {
  BaseDrive d({});
  d.set_target(0.0f, 1.0f);
  auto out = run(d, 4.0f);
  CHECK(out.planned.wz == doctest::Approx(1.0f));
  const float wheel = 1.0f * 0.6096f / 2.0f / (0.355f / 2.0f);
  CHECK(out.motors.left == doctest::Approx(-wheel));
  CHECK(out.motors.right == doctest::Approx(-wheel)); // forward on the mirrored right wheel
  d.set_target(-1.0f, 0.0f);
  out = run(d, 8.0f);
  CHECK(out.planned.vx == doctest::Approx(-0.4f));
}

TEST_CASE("released, the base stops at the stopping acceleration and comes to rest") {
  BaseDrive d({});
  d.set_target(1.0f, 0.0f);
  run(d, 6.0f);
  d.stop();
  float last = 0.75f;
  int ticks = 0;
  BaseDrive::Output out;
  do {
    out = d.step(kDt);
    CHECK(last - out.planned.vx <= 0.6f * kDt + 1e-4f);
    last = out.planned.vx;
    ticks++;
  } while (!out.at_rest && ticks < 200);
  CHECK(out.at_rest);
  CHECK(static_cast<float>(ticks) * kDt == doctest::Approx(0.75f / 0.6f).epsilon(0.1));
}

TEST_CASE("halt drops the motion at once") {
  BaseDrive d({});
  d.set_target(1.0f, 0.0f);
  run(d, 2.0f);
  d.halt();
  const auto out = d.step(kDt);
  CHECK(out.at_rest);
  CHECK(out.planned.vx == 0.0f);
}

TEST_CASE("a velocity setpoint over the limits keeps its turn radius") {
  BaseDrive d({});
  d.set_velocity(1.5f, 1.0f); // radius 1.5 m, twice the top speed
  const auto out = run(d, 8.0f);
  CHECK(out.planned.vx == doctest::Approx(0.75f));
  CHECK(out.planned.wz == doctest::Approx(0.5f));
  d.set_velocity(0.3f, 0.0f);
  CHECK(run(d, 8.0f).planned.vx == doctest::Approx(0.3f));
  d.set_velocity(NAN, 0.0f);
  CHECK(run(d, 4.0f).at_rest);
}

TEST_CASE("the largest wheel acceleration the profile asks for") {
  BaseDrive d({});
  // NORMAL: stopping 0.6 m/s^2 and 1.5 rad/s^2 over a 0.1775 m wheel, 0.3048 m half-track
  CHECK(d.max_motor_acceleration() == doctest::Approx((0.6f + 1.5f * 0.3048f) / 0.1775f));
  CHECK(d.set_profile(ChairProfiles::high()));
  CHECK(d.max_motor_acceleration() == doctest::Approx((2.0f + 4.0f * 0.3048f) / 0.1775f));
}
