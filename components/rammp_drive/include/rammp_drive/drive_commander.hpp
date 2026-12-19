#pragma once

#include <array>
#include <cstdint>

#include "rammp_drive/base_drive.hpp"

#include "messages/motor_message.hpp"

namespace rammp::drive {

/**
 * @brief The two drive boards' MotorCommands, each command tick: the MIB
 *        firmware's drive-board logic, from MibSystem's command loop.
 *
 * While driving, each board is ARMED in VELOCITY mode at its wheel's speed, with
 * - an acceleration limit (MotorCommand::accel_limit) a margin over the
 *   profile's largest wheel acceleration, so the board ramps between the
 *   20 Hz commands instead of stepping, and only smooths them;
 * - a torque cap on the inside wheel of a tight turn, where scrub holds it
 *   still and its speed loop would wind up to the board's ceiling: the wheel
 *   stalls and the chair pivots round it;
 * - coast at rest: once the stick is centred and the planner has stopped, the
 *   boards go Hi-Z (COAST) when the wheels are slow or after a short wait,
 *   since the boards' position hold at rest rocked the chair. A roll guard
 *   switches to a zero-speed hold if a wheel rolls too far while coasting (a
 *   slope, a push), until the stick moves again.
 *
 * Not driving, both boards are told DISARMED. Every command carries the same
 * seq (one tick), and the boards' fault-clear counters.
 *
 * Plain logic, no I/O: the caller publishes the commands, at 10..50 Hz idle or
 * not (a board that hears nothing for 200 ms safe-stops: WATCHDOG).
 */
class DriveCommander {
public:
  /// @brief Tuning; the defaults are the chair's (RAMMP-mib-fw MIBconfig.hpp, TEST 2026-11-01).
  struct Config {
    float accel_limit_margin{1.25f}; ///< accel_limit = this x the profile's worst wheel accel; 0 = none
    bool coast_at_rest{true};
    float coast_enter_radps{0.2f};     ///< coast once both wheels are slower than this...
    int coast_enter_ticks{8};          ///< ...or after this many ticks at rest anyway
    float roll_guard_travel_rad{1.0f}; ///< a wheel rolling this far while coasting -> hold
    float inside_wheel_torque_limit_nm{23.4f}; ///< 0 = no cap
    float inside_wheel_speed_ratio{0.33f};     ///< inside: under this x the other wheel's speed...
    float inside_wheel_min_outer_radps{0.5f};  ///< ...with the other at least this fast
  };

  /// @brief What the drive does at rest.
  enum class RestMode : uint8_t {
    DRIVING,  ///< powered: moving, or slowing down
    COASTING, ///< at rest, boards Hi-Z
    HOLDING,  ///< at rest, a wheel rolled while coasting: zero-speed hold until the stick moves
  };

  /// @brief A drive wheel's feedback (its board's MotorState).
  struct Wheel {
    float velocity{0.0f}; ///< rad/s
    float position{0.0f}; ///< rad, multiturn
  };

  /// @brief What one tick decided.
  struct Commands {
    rammp::MotorCommand left{};
    rammp::MotorCommand right{};
    RestMode rest_mode{RestMode::DRIVING};
    bool left_capped{false};  ///< inside-wheel torque cap on the left wheel
    bool right_capped{false}; ///< on the right wheel
  };

  /// @brief With the chair's tuning.
  DriveCommander();

  /// @brief With other tuning.
  explicit DriveCommander(const Config &config)
      : config_(config) {}

  /**
   * @brief The commands for this tick.
   * @param drive Whether the base is driving (enabled, boards ready); false disarms both.
   * @param out This tick's BaseDrive::step() output.
   * @param max_motor_acceleration BaseDrive::max_motor_acceleration().
   * @param left The left drive board's feedback.
   * @param right The right drive board's feedback.
   * @return The two commands, with the rest mode and caps that went into them.
   */
  Commands command(bool drive, const BaseDrive::Output &out, float max_motor_acceleration,
                   const Wheel &left, const Wheel &right);

  /**
   * @brief Both boards told to SAFE_STOP (ramp to zero, then hold): what to send
   *        for a few ticks before going quiet, so a node that exits leaves the base
   *        held rather than coasting until the boards' watchdog.
   */
  Commands safe_stop();

  /// @brief Ask both boards to clear a latched fault (into DISARMED), from the next tick.
  void clear_faults() {
    clear_fault_req_[0]++;
    clear_fault_req_[1]++;
  }

  /// @brief The rest mode after the last tick.
  RestMode rest_mode() const { return rest_mode_; }

  /// @brief The configuration.
  const Config &config() const { return config_; }

protected:
  bool update_rest_mode(bool drive, bool at_rest, const Wheel &left, const Wheel &right);

  Config config_;
  uint8_t seq_{0};
  std::array<uint8_t, 2> clear_fault_req_{0, 0};
  RestMode rest_mode_{RestMode::DRIVING};
  int rest_ticks_{0};
  std::array<float, 2> coast_start_{0.0f, 0.0f};
};

} // namespace rammp::drive
