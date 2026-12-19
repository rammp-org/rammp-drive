#pragma once

#include <numbers>
#include <string_view>

#include "diff_drive_kinematics.hpp"

namespace rammp::drive {

/**
 * @brief A differential-drive base: its geometry and its drive motors.
 *
 * The drive motors are PACE RACER boards on the RAMMP axes DRIVE_LEFT and
 * DRIVE_RIGHT (rammp-rtps motor_message.hpp); motor speeds are rad/s at their
 * output shafts, as the boards take and report them.
 */
struct DiffDrivePlatform {
  std::string_view name;                       ///< for logs
  espp::DiffDriveKinematics::Config kinematics; ///< wheel radius, track width, mounting
  int hall_steps_per_rev{0};                   ///< a board's position step: 6 x pole pairs
};

/**
 * @brief The RAMMP differential-drive bases, as the MIB firmware knows them
 *        (RAMMP-mib-fw, MIBconfig.hpp: differential_drive).
 */
struct Platforms {
  /// RAMMP Gen1 (the MEBot-based chair): hub20 motors, direct drive, the right one mirrored.
  static constexpr DiffDrivePlatform rammp_gen1() {
    return {.name = "rammp_gen1",
            .kinematics = {.wheel_radius = 0.355f / 2.0f,
                           .track_width = 0.6096f,
                           .gear_ratio = 1.0f,
                           .invert_left = false,
                           .invert_right = true},
            .hall_steps_per_rev = 120}; // 20 pole pairs: 3 degrees, 9.3 mm at the rim
  }
  /// flatbot (the Gen 1.5 development base): NineBot S motors, the right one mirrored.
  static constexpr DiffDrivePlatform flatbot() {
    return {.name = "flatbot",
            .kinematics = {.wheel_radius = 0.2286f / 2.0f,
                           .track_width = 0.7112f,
                           .gear_ratio = 1.0f,
                           .invert_left = false,
                           .invert_right = true},
            .hall_steps_per_rev = 90}; // 15 pole pairs
  }
};

} // namespace rammp::drive
