#pragma once

#include <optional>

#include "rammp_drive/base_drive.hpp"
#include "rammp_drive/drive_commander.hpp"
#include "rammp_drive/motor_monitor.hpp"
#include "rammp_drive/stick.hpp"

#include "messages/mib_message.hpp"

namespace rammp::drive {

/**
 * @brief Driving a RAMMP base from a stick: the drive side of the MIB, without
 *        its I/O.
 *
 * Each command tick (20 Hz), give it the stick and the time; it returns the two
 * drive boards' MotorCommands to publish. Feed monitor() every MotorState the
 * boards send. It follows the MIB:
 * - IDLE until enabled; enabled, the boards are ARMED and follow the planner;
 *   IDLE again, they are DISARMED and the planner is cleared;
 * - enabled, it drives on the stick only while both drive boards are ready
 *   (fresh, on this API version, not faulted); otherwise the planner stops;
 * - a stick that stops arriving (std::nullopt) ends the drive: the base stops
 *   and the session goes back to IDLE, to be enabled again.
 *
 * Its I/O is the caller's: RTPS on a PC (apps/drive_node) or on the MIB, or a
 * test calling tick() with a simulated clock.
 */
class DriveSession {
public:
  /// @brief Configuration.
  struct Config {
    BaseDrive::Config base{};
    DriveCommander::Config commander{};
    MotorMonitor::Config monitor{};
  };

  /// @brief What one tick decided.
  struct Tick {
    DriveCommander::Commands commands{}; ///< publish these, left and right
    BaseDrive::Output motion{};          ///< the planner's output and the motor speeds
    bool enabled{false};                 ///< drive enabled (the boards ARMED)
    bool boards_ready{false};            ///< both drive boards ready
    bool input_lost{false};              ///< the stick timed out this tick (enabled -> IDLE)
  };

  explicit DriveSession(const Config &config)
      : base_(config.base)
      , commander_(config.commander)
      , monitor_(config.monitor) {}

  /// @brief Where the boards' MotorStates go.
  MotorMonitor &monitor() { return monitor_; }
  const MotorMonitor &monitor() const { return monitor_; }

  /// @brief The base (its kinematics and profile).
  const BaseDrive &base() const { return base_; }

  /// @brief Enable or disable the drive (DriveCommand ENABLE / DISABLE).
  void enable(bool on) { enabled_ = on; }

  /// @brief Whether the drive is enabled.
  bool enabled() const { return enabled_; }

  /**
   * @brief Drive with one of the chair's profiles (DriveCommand::profile).
   * @return True if the planner took it.
   */
  bool set_profile(rammp::DriveProfile profile) {
    if (!base_.set_profile(ChairProfiles::of(profile))) {
      return false;
    }
    profile_ = profile;
    return true;
  }

  /// @brief The chair profile in force.
  rammp::DriveProfile profile() const { return profile_; }

  /// @brief Ask both drive boards to clear a latched fault.
  void clear_faults() { commander_.clear_faults(); }

  /**
   * @brief One command tick.
   * @param now_s Now, on the clock the MotorStates were stamped with.
   * @param dt Seconds since the last tick.
   * @param demand The stick, normalized; std::nullopt when it has timed out.
   * @return The commands to publish and what went into them.
   */
  Tick tick(double now_s, float dt, std::optional<Demand> demand) {
    Tick t;
    if (!demand && enabled_) {
      enabled_ = false;
      t.input_lost = true;
    }
    t.enabled = enabled_;
    t.boards_ready = monitor_.ready(rammp::AxisId::DRIVE_LEFT, now_s) &&
                     monitor_.ready(rammp::AxisId::DRIVE_RIGHT, now_s);
    if (!enabled_) {
      base_.halt();
    } else if (t.boards_ready && demand) {
      base_.set_target(demand->linear, demand->angular);
    } else {
      base_.stop();
    }
    t.motion = base_.step(dt);
    t.commands = commander_.command(enabled_, t.motion, base_.max_motor_acceleration(),
                                    wheel(rammp::AxisId::DRIVE_LEFT),
                                    wheel(rammp::AxisId::DRIVE_RIGHT));
    return t;
  }

  /// @brief Commands that bring both boards to a held stop (on exit); disables the drive.
  DriveCommander::Commands safe_stop() {
    enabled_ = false;
    base_.halt();
    return commander_.safe_stop();
  }

protected:
  DriveCommander::Wheel wheel(rammp::AxisId id) const {
    auto a = monitor_.axis(id);
    if (!a) {
      return {};
    }
    return {a->state.velocity, a->state.position};
  }

  BaseDrive base_;
  DriveCommander commander_;
  MotorMonitor monitor_;
  bool enabled_{false};
  rammp::DriveProfile profile_{rammp::DriveProfile::NORMAL};
};

} // namespace rammp::drive
