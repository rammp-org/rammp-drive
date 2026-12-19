#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>

#include "messages/motor_message.hpp"

namespace rammp::drive {

/**
 * @brief What the MIB knows of each PACE RACER board: its last MotorState, how
 *        old that is, and whether the board restarted.
 *
 * Feed it every MotorState received (update(), from any thread); ask it before
 * driving. Times are the caller's clock in seconds (a steady clock, or a
 * simulation's), so tests and replays are deterministic.
 */
class MotorMonitor {
public:
  /// @brief Configuration.
  struct Config {
    /// A board not heard from for this long is stale: not ready to drive. The
    /// boards publish at 20 Hz, so 0.5 s is ten missed states (the MIB's
    /// motor_state_timeout).
    double stale_after_s{0.5};
  };

  /// @brief One board's view.
  struct Axis {
    rammp::MotorState state{};  ///< the last state received
    double received_s{-1.0};    ///< when (the caller's clock); < 0 before the first
    uint32_t restarts{0};       ///< times its uptime went backwards (a reboot)
    bool restarted{false};      ///< set at a restart; take_restarted() clears it
    bool version_mismatch{false}; ///< it reports another RAMMP_MOTOR_API_VERSION
  };

  /// @brief With the MIB's timeout.
  MotorMonitor();

  /// @brief With another timeout.
  explicit MotorMonitor(const Config &config)
      : config_(config) {}

  /**
   * @brief Take a state a board published.
   * @param s The state.
   * @param now_s When it arrived (the caller's clock, seconds).
   * @return False for a state from an axis not in the table (ignored).
   */
  bool update(const rammp::MotorState &s, double now_s) {
    const size_t i = static_cast<size_t>(s.axis_id);
    if (i >= rammp::kAxisCount) {
      return false;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    Axis &a = axes_[i];
    if (a.received_s >= 0.0 && s.uptime_ms < a.state.uptime_ms) {
      a.restarts++;
      a.restarted = true;
    }
    a.state = s;
    a.received_s = now_s;
    a.version_mismatch = s.api_version != RAMMP_MOTOR_API_VERSION;
    return true;
  }

  /// @brief A board's view (a copy), or nothing if it has never been heard from.
  std::optional<Axis> axis(rammp::AxisId id) const {
    const size_t i = static_cast<size_t>(id);
    if (i >= rammp::kAxisCount) {
      return std::nullopt;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    if (axes_[i].received_s < 0.0) {
      return std::nullopt;
    }
    return axes_[i];
  }

  /// @brief Whether a board was heard from within stale_after_s of now.
  bool fresh(rammp::AxisId id, double now_s) const {
    auto a = axis(id);
    return a && now_s - a->received_s <= config_.stale_after_s;
  }

  /**
   * @brief Whether a board can drive: fresh, on this API version, and not faulted.
   * @param id The axis.
   * @param now_s Now (the caller's clock).
   */
  bool ready(rammp::AxisId id, double now_s) const {
    auto a = axis(id);
    return a && now_s - a->received_s <= config_.stale_after_s && !a->version_mismatch &&
           a->state.state != rammp::BoardState::FAULT;
  }

  /// @brief Whether a board is latched in FAULT (and which fault).
  std::optional<rammp::FaultCode> fault(rammp::AxisId id) const {
    auto a = axis(id);
    if (a && a->state.state == rammp::BoardState::FAULT) {
      return a->state.fault_code;
    }
    return std::nullopt;
  }

  /**
   * @brief Whether a board restarted since the last call (its position origin
   *        moved: odometry must resync), clearing the flag.
   */
  bool take_restarted(rammp::AxisId id) {
    const size_t i = static_cast<size_t>(id);
    if (i >= rammp::kAxisCount) {
      return false;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    const bool r = axes_[i].restarted;
    axes_[i].restarted = false;
    return r;
  }

protected:
  Config config_;
  mutable std::mutex mutex_;
  std::array<Axis, rammp::kAxisCount> axes_{};
};

inline MotorMonitor::MotorMonitor()
    : MotorMonitor(Config{}) {}

} // namespace rammp::drive
