#pragma once

#include <mutex>

#include "diff_drive_kinematics.hpp"
#include "drive_kinematics_types.hpp"
#include "trajectory_planner.hpp"

#include "rammp_drive/drive_profile.hpp"
#include "rammp_drive/platform.hpp"

namespace rammp::drive {

/**
 * @brief A differential-drive base's motion: what the stick (or a setpoint)
 *        asks for, shaped by the drive profile, turned into motor speeds.
 *
 *   target (normalized stick, or a velocity) -> espp::TrajectoryPlanner
 *   (speed, acceleration, jerk and centripetal limits) -> espp::DiffDriveKinematics
 *   -> the two drive motors' speeds
 *
 * The caller steps it (step()) at its command rate: the planner runs on that
 * clock, so a run is deterministic and works the same against a simulator, on
 * a PC and on the MIB. Thread-safe: targets may be set from another thread
 * (an RTPS callback) than the one stepping.
 *
 * It is the MIB firmware's DriveController, with the kinematics from espp.
 */
class BaseDrive {
public:
  /// @brief Configuration.
  struct Config {
    DiffDrivePlatform platform{Platforms::rammp_gen1()}; ///< the base
    DriveProfile profile{ChairProfiles::normal()};       ///< its response
    /// The planner's own step: step(dt) runs it in steps no longer than this, so
    /// its output does not depend on the command rate. 20 ms is espp's default
    /// planning period, the one the MIB's planner task runs at.
    float planning_period_s{0.02f};
  };

  /// @brief What one step produced.
  struct Output {
    espp::Twist2d planned{};                          ///< the planner's chassis command
    espp::DiffDriveKinematics::MotorSpeeds motors{};  ///< the motors' speeds for it, rad/s
    bool at_rest{true}; ///< no target and the planner has stopped
  };

  /// @brief A base at rest.
  explicit BaseDrive(const Config &config);

  /**
   * @brief Ask for a normalized motion: the stick, in the base's frame.
   * @param linear -1..1: full reverse to full forward (the profile's reverse and
   *        forward speeds).
   * @param angular -1..1: counter-clockwise positive (REP-103), so a stick pushed
   *        right asks for a negative turn.
   * @note Values outside [-1, 1] are clamped by the planner.
   */
  void set_target(float linear, float angular);

  /**
   * @brief Ask for a velocity (a setpoint from another node), capped by the profile.
   * @param linear_mps Forward speed.
   * @param angular_radps Turn rate, counter-clockwise positive.
   * @note Both are scaled down together when either is over the profile's limit,
   *       so the turn radius holds.
   */
  void set_velocity(float linear_mps, float angular_radps);

  /// @brief Ask for a stop: the planner slows down at the profile's stopping limits.
  void stop();

  /// @brief Drop all motion now (after an e-stop): the next step outputs zero.
  void halt();

  /**
   * @brief Change the profile.
   * @param profile The new profile.
   * @return True if the planner took it (it keeps its current motion).
   */
  bool set_profile(const DriveProfile &profile);

  /// @brief The profile in force.
  DriveProfile profile() const;

  /**
   * @brief Advance the planner by dt, in steps of at most the planning period.
   * @param dt Seconds since the last step (the command period).
   * @return The planned motion and the motor speeds for it.
   */
  Output step(float dt);

  /// @brief The kinematics.
  const espp::DiffDriveKinematics &kinematics() const { return kinematics_; }

  /**
   * @brief The largest acceleration the profile can ask of one wheel, driving or
   *        stopping: its linear and angular limits added, as on the inside wheel of a turn.
   * @return rad/s^2 at the motor.
   */
  float max_motor_acceleration() const;

protected:
  mutable std::mutex mutex_;
  espp::DiffDriveKinematics kinematics_;
  DriveProfile profile_;
  float planning_period_s_;
  espp::TrajectoryPlanner planner_;
};

} // namespace rammp::drive
