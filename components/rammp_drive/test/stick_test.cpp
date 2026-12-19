#include <cmath>
#include <limits>

#include <doctest/doctest.h>

#include "rammp_drive/stick.hpp"

using namespace rammp::drive;
using A = espp::GamepadState::Axis;

namespace {
rammp::XYTwist stick(float x, float y) { return {x, y, 0.0f, rammp::Buttons::NONE}; }
espp::GamepadState pad(float x, float y) {
  espp::GamepadState s{};
  s.set(A::LeftX, static_cast<int32_t>(x * espp::GamepadState::AXIS_MAX));
  s.set(A::LeftY, static_cast<int32_t>(y * espp::GamepadState::AXIS_MAX));
  return s;
}
} // namespace

TEST_CASE("the HMI's stick: forward is forward, right is a clockwise (negative) turn") {
  CHECK(from_xy_twist(stick(0, 1)) == Demand{1, 0});
  CHECK(from_xy_twist(stick(0, -0.5f)) == Demand{-0.5f, 0});
  const auto right = from_xy_twist(stick(1, 0));
  CHECK(right.linear == 0.0f);
  CHECK(right.angular == -1.0f);
  CHECK(from_xy_twist(stick(-0.25f, 0)).angular == 0.25f);
}

TEST_CASE("the HMI's stick: out of range is clamped, not finite is centred") {
  CHECK(from_xy_twist(stick(-3, 2)) == Demand{1, 1});
  const float nan = std::numeric_limits<float>::quiet_NaN();
  CHECK(from_xy_twist(stick(nan, 1)) == Demand{});
  CHECK(from_xy_twist(stick(0, std::numeric_limits<float>::infinity())) == Demand{});
}

TEST_CASE("a gamepad: up is forward, inside the dead zone is centred") {
  const StickShaping linear{.dead_zone = 0.1f, .exponent = 1.0f};
  CHECK(from_gamepad(pad(0, 0), linear) == Demand{});
  CHECK(from_gamepad(pad(0.05f, -0.05f), linear) == Demand{});
  const auto up = from_gamepad(pad(0, -1), linear); // Y grows downwards
  CHECK(up.linear == doctest::Approx(1.0f).epsilon(1e-3));
  CHECK(up.angular == doctest::Approx(0.0f));
  const auto right = from_gamepad(pad(1, 0), linear);
  CHECK(right.angular == doctest::Approx(-1.0f).epsilon(1e-3));
  // the dead zone's edge maps to 0, half way past it to 0.5
  const auto half = from_gamepad(pad(0, -0.55f), linear);
  CHECK(half.linear == doctest::Approx(0.5f).epsilon(1e-3));
}

TEST_CASE("a gamepad: a diagonal is no faster than straight, the curve softens small pushes") {
  const auto diag = from_gamepad(pad(1, -1), {.dead_zone = 0.1f, .exponent = 1.0f});
  CHECK(std::hypot(diag.linear, diag.angular) == doctest::Approx(1.0f).epsilon(1e-3));
  CHECK(diag.linear == doctest::Approx(-diag.angular).epsilon(1e-3));
  const auto soft = from_gamepad(pad(0, -0.55f), {.dead_zone = 0.1f, .exponent = 2.0f});
  CHECK(soft.linear == doctest::Approx(0.25f).epsilon(1e-3));
}
