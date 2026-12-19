#pragma once

#include <algorithm>
#include <cmath>

#include "gamepad_state.hpp"

#include "messages/joystick_message.hpp"

namespace rammp::drive {

/// @brief A normalized drive demand in the base's frame (BaseDrive::set_target()).
struct Demand {
  float linear{0.0f};  ///< -1..1, forward positive
  float angular{0.0f}; ///< -1..1, counter-clockwise (left turn) positive
  bool operator==(const Demand &) const = default;
};

/**
 * @brief The HMI's stick as a drive demand, as the MIB maps it.
 *
 * XYTwist is calibrated on the joystick (dead zones applied, within the unit
 * circle): y forward, x positive to the right. REP-103 turns are
 * counter-clockwise positive, so x is negated: this is the one place the stick
 * frame becomes the base frame (RAMMP-mib-fw MibSystem::apply_stick, #59).
 * twist is not used for driving.
 * @param s The stick.
 * @return The demand; zero for a non-finite stick.
 */
inline Demand from_xy_twist(const rammp::XYTwist &s) {
  if (!std::isfinite(s.x) || !std::isfinite(s.y)) {
    return {};
  }
  return {std::clamp(s.y, -1.0f, 1.0f), std::clamp(-s.x, -1.0f, 1.0f)};
}

/**
 * @brief Shaping for a stick that is not calibrated on the device (a PC's gamepad).
 */
struct StickShaping {
  /// Below this deflection (0..1) the stick reads as centred; the rest is
  /// rescaled so the output still starts at 0 and reaches 1.
  float dead_zone{0.12f};
  /// Response curve: 1 is linear; above 1 softens small deflections (output =
  /// magnitude^exponent), for fine control at low speed.
  float exponent{1.5f};
};

/**
 * @brief A gamepad's left stick as a drive demand, shaped like the HMI's stick.
 *
 * The stick is read as a circle (a radial dead zone and the response curve on
 * the deflection's magnitude, then clamped to the unit circle), so pushing
 * diagonally is never faster than pushing straight.
 * @param pad The gamepad (GamepadState: Y grows downwards).
 * @param shaping Dead zone and curve.
 * @return The demand.
 */
inline Demand from_gamepad(const espp::GamepadState &pad, const StickShaping &shaping = {}) {
  using A = espp::GamepadState::Axis;
  const float max = espp::GamepadState::AXIS_MAX;
  const float x = pad.axis(A::LeftX) / max;  // right
  const float y = -pad.axis(A::LeftY) / max; // forward (Y grows downwards)
  const float magnitude = std::sqrt(x * x + y * y);
  const float dz = std::clamp(shaping.dead_zone, 0.0f, 0.95f);
  if (magnitude <= dz || magnitude == 0.0f) {
    return {};
  }
  float shaped = std::min(1.0f, (magnitude - dz) / (1.0f - dz));
  if (shaping.exponent > 0.0f && shaping.exponent != 1.0f) {
    shaped = std::pow(shaped, shaping.exponent);
  }
  const float scale = shaped / magnitude;
  // the same frame change as the HMI's stick: x right becomes a clockwise (negative) turn
  return from_xy_twist(rammp::XYTwist{x * scale, y * scale, 0.0f, rammp::Buttons::NONE});
}

} // namespace rammp::drive
