#pragma once

#include "trajectory_planner.hpp"

#include "messages/mib_message.hpp"

namespace rammp::drive {

/**
 * @brief How a base responds to the stick: its speed limits, accelerations and jerks.
 *
 * The values are the chassis', in SI units (REP-103: forward, counter-clockwise).
 * A profile becomes an espp::TrajectoryPlanner::Config (to_planner_config()),
 * which shapes every command the base drives.
 */
struct DriveProfile {
  float max_linear_velocity_mps{0.0f};         ///< full forward stick
  float max_angular_velocity_radps{0.0f};      ///< full turn stick
  float max_linear_acceleration_mps2{0.0f};    ///< driving
  float max_angular_acceleration_radps2{0.0f}; ///< driving
  float max_linear_jerk_mps3{0.0f};            ///< driving; 0 = trapezoidal
  float max_angular_jerk_radps3{0.0f};         ///< driving; 0 = trapezoidal
  /// Stick released: the decelerations toward a stop. 0 = the driving accelerations.
  float stopping_linear_acceleration_mps2{0.0f};
  float stopping_angular_acceleration_radps2{0.0f};
  /// |v * w| ceiling: over it the planner scales v and w down together.
  float max_centripetal_acceleration_mps2{0.1f};
  /// Full reverse stick. 0 = the same as max_linear_velocity_mps.
  float max_reverse_linear_velocity_mps{0.0f};
};

/**
 * @brief The planner configuration for a profile, for a planner the caller steps
 *        itself (auto_start off, no callback).
 * @param profile The profile.
 * @return The configuration. Stopping is trapezoidal (no jerk), as espp recommends,
 *         so a stop cannot overshoot past zero.
 */
inline espp::TrajectoryPlanner::Config to_planner_config(const DriveProfile &profile) {
  espp::TrajectoryPlanner::Config c{};
  c.max_linear_velocity = profile.max_linear_velocity_mps;
  c.max_angular_velocity = profile.max_angular_velocity_radps;
  c.max_reverse_linear_velocity = profile.max_reverse_linear_velocity_mps;
  c.max_centripetal_acceleration = profile.max_centripetal_acceleration_mps2;
  c.driving_profile.max_linear_acceleration = profile.max_linear_acceleration_mps2;
  c.driving_profile.max_angular_acceleration = profile.max_angular_acceleration_radps2;
  c.driving_profile.max_linear_jerk = profile.max_linear_jerk_mps3;
  c.driving_profile.max_angular_jerk = profile.max_angular_jerk_radps3;
  c.stopping_profile = c.driving_profile;
  c.stopping_profile.max_linear_jerk = 0.0f;
  c.stopping_profile.max_angular_jerk = 0.0f;
  if (profile.stopping_linear_acceleration_mps2 > 0.0f) {
    c.stopping_profile.max_linear_acceleration = profile.stopping_linear_acceleration_mps2;
  }
  if (profile.stopping_angular_acceleration_radps2 > 0.0f) {
    c.stopping_profile.max_angular_acceleration = profile.stopping_angular_acceleration_radps2;
  }
  c.auto_start = false;
  c.output_callback = nullptr;
  return c;
}

/**
 * @brief The RAMMP chairs' profiles, as the MIB firmware drives them
 *        (RAMMP-mib-fw, MIBconfig.hpp: drive_profile_low / normal / high).
 *
 * NORMAL is the one tuned on the chair (2026-11-01): turn rate and turn
 * accelerations from the drive boards' current trips and the driver's comfort,
 * reverse capped where a full-speed reverse arc tripped a board, and the
 * centripetal cap a backstop that the HMI's circular stick does not reach.
 */
struct ChairProfiles {
  static constexpr DriveProfile low() {
    return {.max_linear_velocity_mps = 0.35f,
            .max_angular_velocity_radps = 1.0f,
            .max_linear_acceleration_mps2 = 0.5f,
            .max_angular_acceleration_radps2 = 1.0f};
  }
  static constexpr DriveProfile normal() {
    return {.max_linear_velocity_mps = 0.75f,
            .max_angular_velocity_radps = 1.0f,
            .max_linear_acceleration_mps2 = 0.3f,
            .max_angular_acceleration_radps2 = 1.0f,
            .max_linear_jerk_mps3 = 1.5f,
            .max_angular_jerk_radps3 = 5.0f,
            .stopping_linear_acceleration_mps2 = 0.6f,
            .stopping_angular_acceleration_radps2 = 1.5f,
            .max_centripetal_acceleration_mps2 = 0.5f,
            .max_reverse_linear_velocity_mps = 0.4f};
  }
  static constexpr DriveProfile high() {
    return {.max_linear_velocity_mps = 1.0f,
            .max_angular_velocity_radps = 3.14159f,
            .max_linear_acceleration_mps2 = 2.0f,
            .max_angular_acceleration_radps2 = 4.0f};
  }
  /// The profile for the MIB's DriveProfile value (NORMAL for an unknown one).
  static constexpr DriveProfile of(rammp::DriveProfile p) {
    switch (p) {
    case rammp::DriveProfile::LOW:
      return low();
    case rammp::DriveProfile::HIGH:
      return high();
    case rammp::DriveProfile::NORMAL:
    default:
      return normal();
    }
  }
};

} // namespace rammp::drive
